#include "CameraSystem.h"
#include "CameraDiscoveryDiagnostics.h"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <thread>

#if defined(__APPLE__) || defined(__linux__)
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#endif

namespace {

/** @brief Reads the pylon version, loaded transport layers and local IPv4 interfaces for the empty-list diagnostic. */
class PylonDiscoveryEnvironment final : public CameraDiscoveryDiagnostics::Environment {
public:
    explicit PylonDiscoveryEnvironment(CTlFactory& factory) : _factory(factory) {}

    std::string pylonVersion() const override
    {
        const char* version = Pylon::GetPylonVersionString();
        return version ? version : "unknown";
    }

    CameraDiscoveryDiagnostics::TransportLayerSnapshot transportLayers() const override
    {
        CameraDiscoveryDiagnostics::TransportLayerSnapshot snapshot;
        try {
            TlInfoList_t infos;
            _factory.EnumerateTls(infos);
            for (const auto& info : infos) {
                snapshot.layers.push_back({std::string(info.GetFriendlyName().c_str()),
                    std::string(info.GetVersion().c_str())});
            }
        } catch (const GenericException&) {
            snapshot.available = false;
        }
        return snapshot;
    }

    CameraDiscoveryDiagnostics::InterfaceSnapshot localInterfaces() const override
    {
        CameraDiscoveryDiagnostics::InterfaceSnapshot snapshot;
#if defined(__APPLE__) || defined(__linux__)
        ifaddrs* addresses = nullptr;
        if (getifaddrs(&addresses) != 0) {
            snapshot.available = false;
            return snapshot;
        }
        struct IfaddrsGuard {
            ifaddrs* list;
            ~IfaddrsGuard() { freeifaddrs(list); }
        } guard{addresses};
        for (ifaddrs* current = guard.list; current != nullptr; current = current->ifa_next) {
            if (!current->ifa_addr || current->ifa_addr->sa_family != AF_INET) continue;
            char address[INET_ADDRSTRLEN];
            const auto* ipv4 = reinterpret_cast<const sockaddr_in*>(current->ifa_addr);
            if (!inet_ntop(AF_INET, &ipv4->sin_addr, address, sizeof(address))) continue;
            snapshot.interfaces.push_back({current->ifa_name, address});
        }
#endif
        return snapshot;
    }

private:
    CTlFactory& _factory;
};

void reportEmptyDiscovery(CTlFactory& factory)
{
    PylonDiscoveryEnvironment environment(factory);
    CameraSystem::syslog(CameraDiscoveryDiagnostics::emptyDiscoveryMessage(environment), true);
}

} // namespace

std::string CameraSystem::emptyDiscoveryMessage()
{
    PylonDiscoveryEnvironment environment(CTlFactory::GetInstance());
    return CameraDiscoveryDiagnostics::emptyDiscoveryMessage(environment);
}

CameraSystem::CameraSystem() : CameraSystem(DeviceEnumerator{}) {}

CameraSystem::CameraSystem(DeviceEnumerator deviceEnumerator)
    : _deviceEnumerator(std::move(deviceEnumerator)){
    PylonInitialize();
    _tlFactory = &CTlFactory::GetInstance();
}

CameraSystem::~CameraSystem(){
    while(true){
        Camera* camera = nullptr;
        {
            std::lock_guard<std::mutex> lock(_mutex);
            if(_cameraList.empty()) break;
            camera = _cameraList.back();
            _cameraList.pop_back();
        }
        delete camera;
    }
    // Device-info strings are SDK-owned objects; release them while pylon is alive.
    _devices.clear();
    _tlFactory = nullptr;
    try{
        PylonTerminate();
    }catch(const GenericException &e){
        syslog(e.GetDescription(), true);
    }catch(const std::exception &e){
        syslog(e.what(), true);
    }catch(...){
        syslog("Unknown exception while terminating pylon", true);
    }
}

void CameraSystem::updateCameraListImpl(bool report)
{
    DeviceInfoList_t updated;
    std::size_t count = 0;
    std::vector<std::string> friendlyNames;
    std::unique_lock<std::mutex> enumerationLock(_enumerationMutex);
    try {
        if (_deviceEnumerator) {
            _deviceEnumerator(updated);
            count = updated.size();
        } else {
            count = _tlFactory->EnumerateDevices(updated);
        }
    } catch (...) {
        {
            std::lock_guard<std::mutex> lock(_mutex);
            _devices.clear();
        }
        throw;
    }
    if (report) {
        friendlyNames.reserve(updated.size());
        for (const auto& device : updated) {
            friendlyNames.emplace_back(device.GetFriendlyName().c_str());
        }
    }
    {
        std::lock_guard<std::mutex> lock(_mutex);
        _devices.clear();
        for (const auto& device : updated) _devices.push_back(device);
    }
    if (report) {
        syslog("Updated the camera list: " + to_string(count) + " Camera(s) found.");
        if (count == 0 && !_deviceEnumerator && _tlFactory) reportEmptyDiscovery(*_tlFactory);
        for (const auto& name : friendlyNames) syslog("-- " + name);
    }
    enumerationLock.unlock();
}

void CameraSystem::updateCameraList(){
    try{
        updateCameraListImpl();
    }catch(const GenericException &e){
        syslog(e.what(), true);
    }catch(const std::exception &e){
        syslog(e.what(), true);
    }catch(...){
        syslog("Unknown exception in updateCameraList", true);
    }
}

std::vector<string> CameraSystem::getCameraList() {
    std::vector<std::string> list;
    try{
        updateCameraList();
        std::lock_guard<std::mutex> lock(_mutex);
        for(auto &cur : _devices)
            list.emplace_back(cur.GetFriendlyName().c_str());
    }catch(const GenericException &e) {
        syslog(e.what(), true);
    }catch(const std::exception &e){
        syslog(e.what(), true);
    }catch(...){
        syslog("Unknown exception in getCameraList", true);
    }
    return list;
}

std::vector<string> CameraSystem::getCachedCameraList() const {
    std::vector<std::string> list;
    try{
        std::lock_guard<std::mutex> lock(_mutex);
        for(const auto &cur : _devices)
            list.emplace_back(cur.GetFriendlyName().c_str());
    }catch(const GenericException &e) {
        syslog(e.what(), true);
    }catch(const std::exception &e){
        syslog(e.what(), true);
    }catch(...){
        syslog("Unknown exception in getCachedCameraList", true);
    }
    return list;
}

std::vector<CameraDeviceDescriptor> CameraSystem::deviceCatalog(bool refresh) {
    if (refresh) updateCameraListImpl();
    std::lock_guard<std::mutex> lock(_mutex);
    return deviceCatalogLocked();
}

std::vector<CameraDeviceDescriptor> CameraSystem::deviceCatalogLocked() const {
    std::vector<CameraDeviceDescriptor> result;
    for (const auto& device : _devices) {
        result.push_back({device.GetFullName().c_str(), device.GetFriendlyName().c_str(),
            device.GetSerialNumber().c_str()});
    }
    return result;
}

bool CameraSystem::isAccessible(const string &camera){
    try{
        updateCameraListImpl();
        std::lock_guard<std::mutex> lock(_mutex);
        for(const auto& device : _devices){
            if(camera == device.GetFriendlyName().c_str()){
                return _tlFactory->IsDeviceAccessible(device);
            }
        }
    }catch(const GenericException &e){
        syslog(e.what(), true);
    }catch(const std::exception &e){
        syslog(e.what(), true);
    }catch(...){
        syslog("Unknown exception in isAccessible", true);
    }
    return false;
}

CDeviceInfo CameraSystem::getCameraInfo(const string &cameraName) {
    try{
        updateCameraListImpl();
        std::lock_guard<std::mutex> lock(_mutex);
        syslog("Searching for the device information of " + cameraName + "...");
        for(auto &cur:_devices){
            if(cameraName == cur.GetFriendlyName().c_str()){
                syslog("Matched information found.");
                return cur;
            }
        }
    }catch(const GenericException &e){
        syslog(e.what(), true);
    }catch(const std::exception &e){
        syslog(e.what(), true);
    }catch(...){
        syslog("Unknown exception in getCameraInfo", true);
    }
    syslog("No matched information found. ", true);
    return {};
}

Camera *CameraSystem::addCamera()
{
    std::lock_guard<std::mutex> lock(_mutex);
    auto camera = new Camera(this, static_cast<int>(_nextCameraNumber++));
    _cameraList.push_back(camera);

    syslog("New camera instance created.");
    return camera;
}

void CameraSystem::removeCamera(Camera *camera)
{
    if (!camera) return;
    bool removed = false;
    {
        std::lock_guard<std::mutex> lock(_mutex);
        auto it = std::remove(_cameraList.begin(), _cameraList.end(), camera);
        if (it != _cameraList.end()) {
            _cameraList.erase(it, _cameraList.end());
            removed = true;
        }
    }
    if (!removed) return;

    delete camera;
    syslog("This camera instance was removed.");
}

Camera *CameraSystem::getCamera(const int allottedNumber) const {
    std::lock_guard<std::mutex> lock(_mutex);
    const auto iter = std::find_if(_cameraList.begin(), _cameraList.end(), [allottedNumber](const Camera* camera){
        return camera && camera->_allottedNumber == allottedNumber;
    });
    return iter == _cameraList.end() ? nullptr : *iter;
}

IPylonDevice* CameraSystem::createDevice(const string &cameraName, bool exactIdentity)
{
    std::lock_guard<std::mutex> lock(_mutex);

    if(cameraName.empty()){
        for(const auto& device : _devices){
            if(_tlFactory->IsDeviceAccessible(device)){
                return _tlFactory->CreateDevice(device);
            }
        }
        throw std::runtime_error("No cached accessible camera device found. Refresh the camera list first.");
    }

    for(const auto& device : _devices){
        if(cameraName == device.GetFullName().c_str()){
            if(!_tlFactory->IsDeviceAccessible(device)) throw std::runtime_error("Camera device is not accessible: " + cameraName);
            return _tlFactory->CreateDevice(device);
        }
    }
    if (exactIdentity) throw std::runtime_error("Exact camera identity is no longer in the cached catalog: " + cameraName);
    for(const auto& device : _devices){
        if(cameraName == device.GetFriendlyName().c_str()){
            if(!_tlFactory->IsDeviceAccessible(device)){
                throw std::runtime_error("Camera device is not accessible: " + cameraName);
            }
            return _tlFactory->CreateDevice(device);
        }
    }

    throw std::runtime_error("Camera device not found in cached list: " + cameraName);
}

IPylonDevice* CameraSystem::createDevice(const CDeviceInfo &deviceInfo)
{
    if (!_tlFactory) throw std::runtime_error("Pylon is not initialized.");
    return _tlFactory->CreateDevice(deviceInfo);
}

void CameraSystem::syslog(const string &message, const bool warning)
{
    if(!warning) cout << "[Camera System] " << message << endl;
    else cerr << "[Camera System] " << message << endl;
}
