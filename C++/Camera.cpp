#include "Camera.h"
#include "FixedBufferFactory.h"
#include "CameraSystem.h"
#include "CameraGrabDiagnostics.h"

#include <pylon/ConfigurationHelper.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <exception>
#include <initializer_list>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

std::optional<std::int64_t> readChunkInteger(GenApi::INodeMap& nodeMap, const char* name) noexcept
{
    try{
        auto* node = nodeMap.GetNode(name);
        if(!node || !GenApi::IsReadable(node)) return std::nullopt;
        Pylon::CIntegerParameter parameter(nodeMap, name);
        if(!parameter.IsValid()) return std::nullopt;
        return parameter.GetValue();
    }catch(...){
        return std::nullopt;
    }
}

std::optional<double> readChunkFloat(GenApi::INodeMap& nodeMap, const char* name) noexcept
{
    try{
        Pylon::CFloatParameter parameter(nodeMap, name);
        if(!parameter.IsReadable()) return std::nullopt;
        return parameter.GetValue();
    }catch(...){
        return std::nullopt;
    }
}

/** What arrived of the image of a failed 2D result. Nothing if there is no image to show. */
std::optional<CameraIncompleteImage> incompleteImageOf(const CGrabResultPtr& grabResult) noexcept
{
    try{
        const auto payloadType = grabResult->GetPayloadType();
        if(grabResult->GrabSucceeded()
            || (payloadType != PayloadType_Image && payloadType != PayloadType_ChunkData)
            || !grabResult->GetBuffer() || !grabResult->GetWidth() || !grabResult->GetHeight()) return std::nullopt;
        const auto received = (std::min)(grabResult->GetPayloadSize(), grabResult->GetBufferSize());
        const auto whole = grabResult->GetImageSize();
        if(!received || !whole || whole > grabResult->GetBufferSize()) return std::nullopt;
        CameraIncompleteImage incomplete;
        incomplete.receivedBytes = received;
        // Chunk data follows the image, and pylon does not tell how much of it was to come.
        if(payloadType == PayloadType_Image) incomplete.expectedBytes = whole;
        return incomplete;
    }catch(...){
        return std::nullopt;
    }
}

/** Lets @p image refer to the buffer of a result. pylon itself refuses to do this for a failed one. */
void attachImage(CPylonImage& image, const CGrabResultPtr& grabResult, const bool incomplete)
{
    if(!incomplete){
        image.AttachGrabResultBuffer(grabResult);
        return;
    }
    image.AttachUserBuffer(grabResult->GetBuffer(), grabResult->GetBufferSize(), grabResult->GetPixelType(),
        grabResult->GetWidth(), grabResult->GetHeight(), grabResult->GetPaddingX(),
        static_cast<const IImage&>(grabResult).GetOrientation());
}

CameraCaptureFacts captureFactsFromGrabResult(const CGrabResultPtr& grabResult) noexcept
{
    try{
        if(!grabResult.IsValid()){
            return {};
        }
        std::optional<std::int64_t> frameId;
        std::optional<std::int64_t> timestampTicks;
        std::optional<double> exposureTimeUs;
        // The chunks are the end of the buffer, which an incomplete result may not have received.
        if(grabResult->GrabSucceeded() && grabResult->IsChunkDataAvailable()){
            auto& chunkNodeMap = grabResult->GetChunkDataNodeMap();
            frameId = readChunkInteger(chunkNodeMap, "ChunkFrameID");
            // Newer cameras expose the recommended Timestamp Value chunk; older cameras expose ChunkTimestamp.
            timestampTicks = readChunkInteger(chunkNodeMap, "BslChunkTimestampValue");
            if(!timestampTicks || *timestampTicks < 0){
                timestampTicks = readChunkInteger(chunkNodeMap, "ChunkTimestamp");
            }
            exposureTimeUs = readChunkFloat(chunkNodeMap, "ChunkExposureTime");
        }
        // Without the chunk, the grab result carries the time itself; zero means no timestamp.
        if((!timestampTicks || *timestampTicks < 0) && grabResult->GetTimeStamp() != 0){
            timestampTicks = static_cast<std::int64_t>(grabResult->GetTimeStamp());
        }
        return CameraCaptureFacts::fromChunkValues(frameId, timestampTicks, exposureTimeUs);
    }catch(...){
        return {};
    }
}

template<typename Callback>
using CallbackRegistry = std::unordered_map<size_t, Callback>;

template<typename Callback>
size_t registerCallback(std::mutex& mutex, CallbackRegistry<Callback>& registry, std::atomic<size_t>& nextId, Callback cb)
{
    if(!cb) return 0;

    std::lock_guard<std::mutex> lock(mutex);
    const size_t id = nextId++;
    registry.emplace(id, std::move(cb));
    return id;
}

template<typename Callback>
bool deregisterCallback(std::mutex& mutex, CallbackRegistry<Callback>& registry, size_t id)
{
    std::lock_guard<std::mutex> lock(mutex);
    return registry.erase(id) > 0;
}

template<typename Callback>
void clearCallbacks(std::mutex& mutex, CallbackRegistry<Callback>& registry)
{
    std::lock_guard<std::mutex> lock(mutex);
    registry.clear();
}

template<typename Callback, typename... Args>
void dispatchCallbacks(std::mutex& mutex, CallbackRegistry<Callback>& registry, Args&&... args)
{
    std::vector<Callback> callbacks;
    {
        std::lock_guard<std::mutex> lock(mutex);
        callbacks.reserve(registry.size());
        for(auto& kv : registry){
            callbacks.push_back(kv.second);
        }
    }

    for(auto& cb : callbacks){
        if(cb) cb(std::forward<Args>(args)...);
    }
}

string toLowerCopy(string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch){
        return static_cast<char>(std::tolower(ch));
    });
    return value;
}

std::string enableComponent(GenApi::INodeMap& nodeMap,
                            const char* componentName,
                            const std::initializer_list<const char*> pixelFormats = {},
                            const char* sourceName = nullptr)
{
    auto* componentSelectorNode = nodeMap.GetNode("ComponentSelector");
    auto* componentEnableNode = nodeMap.GetNode("ComponentEnable");
    if(!componentSelectorNode || !componentEnableNode) return {};
    if(!GenApi::IsWritable(componentSelectorNode) || !GenApi::IsWritable(componentEnableNode)) return {};

    if(sourceName){
        auto* sourceSelectorNode = nodeMap.GetNode("SourceSelector");
        if(sourceSelectorNode && GenApi::IsWritable(sourceSelectorNode)){
            Pylon::CEnumParameter(nodeMap, "SourceSelector").TrySetValue(sourceName);
        }
    }

    auto componentSelector = Pylon::CEnumParameter(nodeMap, "ComponentSelector");
    auto componentEnable = Pylon::CBooleanParameter(nodeMap, "ComponentEnable");
    if(!componentSelector.TrySetValue(componentName)) return {};
    componentEnable.SetValue(true);

    auto* pixelFormatNode = nodeMap.GetNode("PixelFormat");
    if(pixelFormatNode && GenApi::IsReadable(pixelFormatNode)){
        auto pixelFormatParam = Pylon::CEnumParameter(nodeMap, "PixelFormat");
        if(GenApi::IsWritable(pixelFormatNode)){
            for(const char* pixelFormat : pixelFormats){
                if(pixelFormatParam.TrySetValue(pixelFormat)) break;
            }
        }
        return pixelFormatParam.GetValue().c_str();
    }

    return {};
}

std::optional<double> readFloatParameter(GenApi::INodeMap& nodeMap, const char* name)
{
    auto* node = nodeMap.GetNode(name);
    if(!node || !GenApi::IsReadable(node)) return std::nullopt;
    return Pylon::CFloatParameter(nodeMap, name).GetValue();
}

/** Reads a value that nothing can stand in for. Throws when the camera does not tell it. */
double readRequiredFloatParameter(GenApi::INodeMap& nodeMap, const char* name)
{
    if(const auto value = readFloatParameter(nodeMap, name)) return *value;
    throw std::runtime_error(std::string(name) + " cannot be read");
}

/** Reads a value that has a fixed meaning on a camera without the feature, but not on one that has it. */
double readFloatParameterUnlessAbsent(GenApi::INodeMap& nodeMap, const char* name, const double absent)
{
    auto* node = nodeMap.GetNode(name);
    return node && GenApi::IsImplemented(node) ? readRequiredFloatParameter(nodeMap, name) : absent;
}

bool trySelectEnumValue(GenApi::INodeMap& nodeMap, const char* parameterName, const char* value)
{
    auto* node = nodeMap.GetNode(parameterName);
    return node && GenApi::IsWritable(node)
        && Pylon::CEnumParameter(nodeMap, parameterName).TrySetValue(value);
}

/**
 * Runs an access to the camera that a capture can do without. IsReadable() does not promise that the
 * read itself succeeds. When the camera refuses, the reason is in the log.
 */
template<typename Access>
void tryCameraAccess(const char* action, const char* what, Access&& access) noexcept
{
    std::string reason;
    try{
        try{
            access();
            return;
        }catch(const GenICam::GenericException& e){
            reason = e.GetDescription();
        }catch(const std::exception& e){
            reason = e.what();
        }
        CameraSystem::syslog(std::string(action) + " " + what + " failed: " + reason, true);
    }catch(...){
    }
}

class ScopedEnumValueRestore
{
public:
    ScopedEnumValueRestore(GenApi::INodeMap& nodeMap, const char* parameterName)
        : _nodeMap(nodeMap)
        , _parameterName(parameterName)
    {
        auto* node = _nodeMap.GetNode(_parameterName);
        if(node && GenApi::IsReadable(node) && GenApi::IsWritable(node)){
            _originalValue = Pylon::CEnumParameter(_nodeMap, _parameterName).GetValue().c_str();
        }
    }

    ~ScopedEnumValueRestore()
    {
        if(!_originalValue) return;

        tryCameraAccess("Restoring", _parameterName, [this]{
            trySelectEnumValue(_nodeMap, _parameterName, _originalValue->c_str());
        });
    }

    ScopedEnumValueRestore(const ScopedEnumValueRestore&) = delete;
    ScopedEnumValueRestore& operator=(const ScopedEnumValueRestore&) = delete;

private:
    GenApi::INodeMap& _nodeMap;
    const char* _parameterName = nullptr;
    std::optional<std::string> _originalValue;
};

bool hasStereoMiniShape(GenApi::INodeMap& nodeMap)
{
    ScopedEnumValueRestore sourceRestore(nodeMap, "SourceSelector");
    ScopedEnumValueRestore componentRestore(nodeMap, "ComponentSelector");
    return trySelectEnumValue(nodeMap, "SourceSelector", "Source3")
        && trySelectEnumValue(nodeMap, "ComponentSelector", "Intensity")
        && trySelectEnumValue(nodeMap, "SourceSelector", "Source1")
        && trySelectEnumValue(nodeMap, "ComponentSelector", "Range");
}

bool hasStereoAceShape(GenApi::INodeMap& nodeMap)
{
    ScopedEnumValueRestore componentRestore(nodeMap, "ComponentSelector");
    return trySelectEnumValue(nodeMap, "ComponentSelector", "Disparity");
}

bool hasBlazeShape(GenApi::INodeMap& nodeMap)
{
    ScopedEnumValueRestore componentRestore(nodeMap, "ComponentSelector");
    return trySelectEnumValue(nodeMap, "ComponentSelector", "Confidence")
        && nodeMap.GetNode("Scan3dInvalidDataValue")
        && nodeMap.GetNode("Scan3dCoordinateSelector");
}

PylonScene3DProfile::DeviceFamily detect3DDeviceFamily(
    GenApi::INodeMap& nodeMap,
    const std::string& deviceClass)
{
    const auto lowerDeviceClass = toLowerCopy(deviceClass);
    if(lowerDeviceClass.find("stereo_mini") != std::string::npos){
        return PylonScene3DProfile::DeviceFamily::StereoMini;
    }
    if(lowerDeviceClass.find("basler_xw") != std::string::npos){
        return PylonScene3DProfile::DeviceFamily::StereoAce;
    }
    if(lowerDeviceClass.find("blaze") != std::string::npos){
        return PylonScene3DProfile::DeviceFamily::Blaze;
    }

    if(hasStereoMiniShape(nodeMap)){
        return PylonScene3DProfile::DeviceFamily::StereoMini;
    }
    if(hasStereoAceShape(nodeMap)){
        return PylonScene3DProfile::DeviceFamily::StereoAce;
    }
    if(hasBlazeShape(nodeMap)){
        return PylonScene3DProfile::DeviceFamily::Blaze;
    }

    return PylonScene3DProfile::DeviceFamily::Image2D;
}

const char* deviceFamilyName(PylonScene3DProfile::DeviceFamily family)
{
    switch(family){
    case PylonScene3DProfile::DeviceFamily::Blaze:
        return "blaze";
    case PylonScene3DProfile::DeviceFamily::StereoAce:
        return "stereo-ace";
    case PylonScene3DProfile::DeviceFamily::StereoMini:
        return "stereo-mini";
    case PylonScene3DProfile::DeviceFamily::Image2D:
        break;
    }
    return "2d";
}

std::string safeCameraName(Pylon::CInstantCamera& camera, const std::string& fallback)
{
    if(!fallback.empty()) return fallback;

    try{
        return camera.GetDeviceInfo().GetFriendlyName().c_str();
    }catch(const Pylon::GenericException&){
        return {};
    }
}

void applyGenDcContainerDefaults(GenApi::INodeMap& nodeMap, GenApi::INodeMap& instantCameraNodeMap)
{
    auto* genDCStreamingModeNode = nodeMap.GetNode("GenDCStreamingMode");
    if(genDCStreamingModeNode && GenApi::IsWritable(genDCStreamingModeNode)){
        Pylon::CEnumParameter(nodeMap, "GenDCStreamingMode").TrySetValue("On");
    }

    auto* useExtendedIdNode = instantCameraNodeMap.GetNode("UseExtendedIdIfAvailable");
    if(useExtendedIdNode && GenApi::IsWritable(useExtendedIdNode)){
        Pylon::CBooleanParameter(instantCameraNodeMap, "UseExtendedIdIfAvailable").TrySetValue(true);
    }
}

}

CameraCaptureFacts CameraCaptureFacts::fromChunkValues(
    const std::optional<std::int64_t> rawFrameId,
    const std::optional<std::int64_t> rawTimestampTicks,
    const std::optional<double> rawExposureTimeUs) noexcept
{
    CameraCaptureFacts facts;
    if(rawFrameId && *rawFrameId >= 0){
        facts.frameId = static_cast<std::uint64_t>(*rawFrameId);
    }
    if(rawTimestampTicks && *rawTimestampTicks >= 0){
        facts.timestampTicks = static_cast<std::uint64_t>(*rawTimestampTicks);
    }
    if(rawExposureTimeUs && std::isfinite(*rawExposureTimeUs) && *rawExposureTimeUs > 0.0){
        facts.exposureTimeUs = *rawExposureTimeUs;
    }
    return facts;
}

std::uint64_t CameraCaptureFacts::timestampTickFrequency(
    const std::optional<std::int64_t> gevTimestampTickFrequency,
    const std::string& deviceClass) noexcept
{
    if(gevTimestampTickFrequency && *gevTimestampTickFrequency > 0){
        return static_cast<std::uint64_t>(*gevTimestampTickFrequency);
    }
    return deviceClass == Pylon::BaslerUsbDeviceClass ? 1'000'000'000ULL : 0ULL;
}

CameraCaptureSettings CameraCaptureSettings::read(
    GenApi::INodeMap& nodeMap,
    const std::string& deviceClass,
    PylonScene3DProfile profile)
{
    CameraCaptureSettings settings;
    std::optional<std::int64_t> gevFrequency;
    tryCameraAccess("Reading", "GevTimestampTickFrequency", [&]{
        GenApi::CIntegerPtr frequency(nodeMap.GetNode("GevTimestampTickFrequency"));
        if(frequency.IsValid() && GenApi::IsReadable(frequency)) gevFrequency = frequency->GetValue();
    });
    settings.ticksPerSecond = CameraCaptureFacts::timestampTickFrequency(gevFrequency, deviceClass);

    const bool ace = profile.family == PylonScene3DProfile::DeviceFamily::StereoAce;
    settings.profile = profile;
    if(profile.family == PylonScene3DProfile::DeviceFamily::Blaze){
        settings.profile.blazeInvalidTuple.reset();
        tryCameraAccess("Reading", "the blaze invalid coordinate marker", [&]{
            // Do not change selectors whose previous selection cannot be read and restored.
            if(!Pylon::CEnumParameter(nodeMap, "ComponentSelector").IsReadable()
                || !Pylon::CEnumParameter(nodeMap, "Scan3dCoordinateSelector").IsReadable()) return;
            ScopedEnumValueRestore componentRestore(nodeMap, "ComponentSelector");
            ScopedEnumValueRestore coordinateRestore(nodeMap, "Scan3dCoordinateSelector");
            if(!trySelectEnumValue(nodeMap, "ComponentSelector", "Range")) return;
            std::array<double, 3> marker{};
            const std::array<const char*, 3> axes{"CoordinateA", "CoordinateB", "CoordinateC"};
            for(std::size_t i = 0; i < axes.size(); ++i){
                // Selector failure must not read a different axis's value.
                if(!trySelectEnumValue(nodeMap, "Scan3dCoordinateSelector", axes[i])) return;
                Pylon::CBooleanParameter enabled(nodeMap, "Scan3dInvalidDataFlag");
                if(!enabled.IsReadable() || !enabled.GetValue()) return;
                const auto value = readFloatParameter(nodeMap, "Scan3dInvalidDataValue");
                if(!value) return;
                marker[i] = *value;
            }
            settings.profile.blazeInvalidTuple = marker;
        });
        return settings;
    }
    if(!ace && profile.family != PylonScene3DProfile::DeviceFamily::StereoMini) return settings;

    // Unknown until everything is read.
    PylonScene3DProfile unknown;
    unknown.family = profile.family;
    unknown.geometry = profile.geometry;
    settings.profile = unknown;
    tryCameraAccess("Reading", "the stereo calibration", [&]{
        // The calibration follows the region, binning and depth resolution, and belongs to the
        // selected component and coordinate. The selections of the user are put back.
        ScopedEnumValueRestore sourceRestore(nodeMap, "SourceSelector");
        ScopedEnumValueRestore componentRestore(nodeMap, "ComponentSelector");
        ScopedEnumValueRestore coordinateRestore(nodeMap, "Scan3dCoordinateSelector");
        if(!ace) trySelectEnumValue(nodeMap, "SourceSelector", "Source1");
        trySelectEnumValue(nodeMap, "ComponentSelector", ace ? "Disparity" : "Range");
        trySelectEnumValue(nodeMap, "Scan3dCoordinateSelector", "CoordinateC");

        PylonScene3DProfile calibrated = unknown;
        // Only Stereo ace measures a disparity, which has no meaning without its scale and baseline.
        if(ace){
            calibrated.coordinateScale = readRequiredFloatParameter(nodeMap, "Scan3dCoordinateScale");
            calibrated.baseline = readRequiredFloatParameter(nodeMap, "Scan3dBaseline");
        }else{
            calibrated.coordinateScale = readFloatParameterUnlessAbsent(nodeMap, "Scan3dCoordinateScale", 1.0);
        }
        calibrated.coordinateOffset = readFloatParameterUnlessAbsent(nodeMap, "Scan3dCoordinateOffset", 0.0);
        calibrated.focalLength = readRequiredFloatParameter(nodeMap, "Scan3dFocalLength");
        calibrated.principalPointU = readRequiredFloatParameter(nodeMap, "Scan3dPrincipalPointU");
        calibrated.principalPointV = readRequiredFloatParameter(nodeMap, "Scan3dPrincipalPointV");
        settings.profile = calibrated;
    });
    return settings;
}

Camera::Camera(CameraSystem *parent, const int allottedNumber) : _system(parent), _allottedNumber(allottedNumber)
{
    _currentCamera.RegisterConfiguration(this, RegistrationMode_ReplaceAll, Pylon::Cleanup_None);
}

Camera::~Camera()
{
    try{
        close();
        _currentCamera.DeregisterConfiguration(this);
    }catch(const GenericException &e){
        CameraSystem::syslog(e.GetDescription(), true);
    }catch(const std::exception &e){
        CameraSystem::syslog(e.what(), true);
    }catch(...){
        CameraSystem::syslog("Unknown exception while destroying camera", true);
    }
}

Camera::CallbackId Camera::registerStatusCallback(StatusCallback cb)
{
    return registerCallback(_statusMutex, _statusObservers, _nextStatusObserverId, std::move(cb));
}

bool Camera::deregisterStatusCallback(CallbackId id)
{
    return deregisterCallback(_statusMutex, _statusObservers, id);
}

void Camera::clearStatusCallbacks()
{
    clearCallbacks(_statusMutex, _statusObservers);
}

bool Camera::open(const string& cameraName, std::string* errorOut){
    if (errorOut) errorOut->clear();
    std::lock_guard<std::mutex> featureLifecycle(_featureLifecycleMutex);
    return openLocked(cameraName, false, errorOut);
}

bool Camera::open(const Pylon::CDeviceInfo& deviceInfo, std::string* errorOut)
{
    if (errorOut) errorOut->clear();
    std::lock_guard<std::mutex> featureLifecycle(_featureLifecycleMutex);
    Pylon::IPylonDevice* device = nullptr;
    try{
        device = _system->createDevice(deviceInfo);
    }catch(const GenericException &e){
        if (errorOut) *errorOut = e.GetDescription();
        CameraSystem::syslog(e.GetDescription(), true);
        return false;
    }catch(const std::exception &e){
        if (errorOut) *errorOut = e.what();
        CameraSystem::syslog(e.what(), true);
        return false;
    }
    return openAttached(device, errorOut);
}

bool Camera::openLocked(const string& cameraName, bool exactIdentity, std::string* errorOut){
    Pylon::IPylonDevice* device = nullptr;
    try{
        device = _system->createDevice(cameraName, exactIdentity);
    }catch(const GenericException &e){
        if (errorOut) *errorOut = e.GetDescription();
        CameraSystem::syslog(e.GetDescription(), true);
        return false;
    }catch(const std::exception &e){
        if (errorOut) *errorOut = e.what();
        CameraSystem::syslog(e.what(), true);
        return false;
    }
    return openAttached(device, errorOut);
}

bool Camera::openAttached(Pylon::IPylonDevice* device, std::string* errorOut){
    bool attached = false;
    const auto cleanupFailedOpen = [this, &attached, &device]{
        try{
            requestStop();
            _deviceAvailable.store(false, std::memory_order_release);
            _streamKind.store(StreamKind::Image2D, std::memory_order_release);
            resetAcquisitionCapabilities("Camera is disconnected.");
            {
                std::lock_guard<std::mutex> lock(_scene3DProfileMutex);
                _scene3DProfile = {};
            }
            clearNodeEventHandlers();
            if(_currentCamera.IsOpen()){
                _currentCamera.Close();
            }
            if(_currentCamera.IsPylonDeviceAttached()){
                _currentCamera.DestroyDevice();
            } else if (!attached && device) {
                // Attach never took ownership of the created device.
                Pylon::CTlFactory::GetInstance().DestroyDevice(device);
                device = nullptr;
            }
        }catch(const GenericException &e){
            CameraSystem::syslog(e.GetDescription(), true);
        }catch(const std::exception &e){
            CameraSystem::syslog(e.what(), true);
        }
    };

    try{
        _deviceAvailable.store(false, std::memory_order_release);
        clearNodeEventHandlers();
        _currentCamera.Attach(device, Cleanup_Delete);
        attached = true;
        _currentCamera.Open();
        if(_currentCamera.IsOpen()){
            markOpened(_currentCamera);
        }
        const auto& info = _currentCamera.GetDeviceInfo();
        _identity = {info.GetVendorName().c_str(), info.GetModelName().c_str(),
            info.GetSerialNumber().c_str()};
        configureStreamForConnectedCamera();
        try{
            setAcquisitionCapabilities(observeAcquisitionCapabilities(_currentCamera.GetNodeMap()));
        }catch(const GenericException &e){
            resetAcquisitionCapabilities(std::string("AcquisitionMode could not be observed: ") + e.GetDescription());
        }catch(const std::exception &e){
            resetAcquisitionCapabilities(std::string("AcquisitionMode could not be observed: ") + e.what());
        }
        registerNodeEventHandlers();
        return true;
    }catch(const GenericException &e){
        if (errorOut) *errorOut = e.GetDescription();
        CameraSystem::syslog(e.GetDescription(), true);
    }catch(const std::exception &e){
        if (errorOut) *errorOut = e.what();
        CameraSystem::syslog(e.what(), true);
    }catch(...){
        if (errorOut) *errorOut = "Unknown exception while opening camera.";
        CameraSystem::syslog("Unknown exception while opening camera.", true);
    }
    cleanupFailedOpen();
    return false;
}

bool Camera::isOpened() const {
    try{
        return _deviceAvailable.load(std::memory_order_acquire) && _currentCamera.IsOpen();
    }catch(const GenericException &e){ CameraSystem::syslog(e.GetDescription(),true); }
    return false;
}

void Camera::close(){
    std::lock_guard<std::mutex> featureLifecycle(_featureLifecycleMutex);
    closeLocked();
}

bool Camera::closeLocked(std::string* errorOut){
    try{
        stopLocked();
        _deviceAvailable.store(false, std::memory_order_release);
        _streamKind.store(StreamKind::Image2D, std::memory_order_release);
        resetAcquisitionCapabilities("Camera is disconnected.");
        {
            std::lock_guard<std::mutex> lock(_scene3DProfileMutex);
            _scene3DProfile = {};
        }
        if(_currentCamera.IsOpen()){
            _currentCamera.Close();
        }
        clearNodeEventHandlers();
        if(_currentCamera.IsPylonDeviceAttached()){
            _currentCamera.DestroyDevice();
        }
        return true;
    }catch(const GenericException &e){
        if (errorOut) *errorOut = e.GetDescription();
        CameraSystem::syslog(e.GetDescription(),true);
    }
    catch(const std::exception &e){
        if (errorOut) *errorOut = e.what();
        CameraSystem::syslog(e.what(),true);
    }
    catch(...){
        if (errorOut) *errorOut = "Unknown exception while closing camera.";
        CameraSystem::syslog("Unknown exception while closing camera", true);
    }
    return false;
}

std::vector<CameraDeviceDescriptor> Camera::deviceCatalog(bool refresh) const { return _system->deviceCatalog(refresh); }

std::string Camera::getConnectedCameraName() const
{
    std::lock_guard<std::mutex> lock(_connectionStateMutex);
    return _connectedCameraName;
}

Camera::CallbackId Camera::registerGrabCallback(GrabCallback cb)
{
    return registerCallback(_grabCallbackMutex, _grabCallbacks, _nextGrabCallbackId, std::move(cb));
}

bool Camera::deregisterGrabCallback(const CallbackId id)
{
    return deregisterCallback(_grabCallbackMutex, _grabCallbacks, id);
}

void Camera::clearGrabCallbacks()
{
    clearCallbacks(_grabCallbackMutex, _grabCallbacks);
}

Camera::CallbackId Camera::registerGrab3DCallback(Grab3DCallback cb)
{
    return registerCallback(_grab3DCallbackMutex, _grab3DCallbacks, _nextGrab3DCallbackId, std::move(cb));
}

bool Camera::deregisterGrab3DCallback(const CallbackId id)
{
    return deregisterCallback(_grab3DCallbackMutex, _grab3DCallbacks, id);
}

void Camera::clearGrab3DCallbacks()
{
    clearCallbacks(_grab3DCallbackMutex, _grab3DCallbacks);
}

void Camera::setFixedBufferHooks(CameraFixedBufferHooks hooks)
{
    std::lock_guard<std::mutex> lock(_fixedBufferHooksMutex);
    _fixedBufferHooks = std::move(hooks);
}

void Camera::configureStreamForConnectedCamera()
{
    _streamKind.store(StreamKind::Image2D, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(_scene3DProfileMutex);
        _scene3DProfile = {};
    }

    auto& nodeMap = _currentCamera.GetNodeMap();
    auto& instantCameraNodeMap = _currentCamera.GetInstantCameraNodeMap();

    const auto deviceClass = _currentCamera.GetDeviceInfo().GetDeviceClass().c_str();
    const auto family = detect3DDeviceFamily(nodeMap, deviceClass);
    if(family != PylonScene3DProfile::DeviceFamily::StereoMini){
        applyGenDcContainerDefaults(nodeMap, instantCameraNodeMap);
    }
    if(family == PylonScene3DProfile::DeviceFamily::StereoAce){
        configureStereoAceStream(nodeMap);
    }else if(family == PylonScene3DProfile::DeviceFamily::StereoMini){
        configureStereoMiniStream(nodeMap);
    }else if(family == PylonScene3DProfile::DeviceFamily::Blaze){
        configureBlazeStream(nodeMap);
    }

    if(family != PylonScene3DProfile::DeviceFamily::Image2D){
        CameraSystem::syslog(std::string(_currentCamera.GetDeviceInfo().GetModelName().c_str())
            + " opened as a " + deviceFamilyName(family) + " 3D camera.");
    }
}

void Camera::configureBlazeStream(GenApi::INodeMap& nodeMap)
{
    _streamKind.store(StreamKind::MultiPart3D, std::memory_order_release);

    auto* triggerModeNode = nodeMap.GetNode("TriggerMode");
    bool isHardwareTrigger = false;
    if(triggerModeNode && GenApi::IsReadable(triggerModeNode)){
        isHardwareTrigger = (Pylon::CEnumParameter(nodeMap, "TriggerMode").GetValue() == "On");
    }

    if(!isHardwareTrigger){
        Pylon::CConfigurationHelper::DisableAllTriggers(nodeMap);
    }

    enableComponent(nodeMap, "Range", {"Coord3D_ABC32f"});
    enableComponent(nodeMap, "Intensity", {"Mono16"});
    enableComponent(nodeMap, "Confidence", {"Confidence16"});

    auto* coordinateSelectorNode = _currentCamera.Scan3dCoordinateSelector.GetNode();
    auto* invalidDataValueNode = _currentCamera.Scan3dInvalidDataValue.GetNode();
    if(coordinateSelectorNode && invalidDataValueNode &&
       GenApi::IsWritable(coordinateSelectorNode) &&
       GenApi::IsWritable(invalidDataValueNode)){
        for(const auto* axis : {"CoordinateA", "CoordinateB", "CoordinateC"}){
            _currentCamera.Scan3dCoordinateSelector.SetValue(axis);
            _currentCamera.Scan3dInvalidDataValue.SetValue(std::numeric_limits<float>::quiet_NaN());
        }
    }

    std::lock_guard<std::mutex> lock(_scene3DProfileMutex);
    _scene3DProfile.family = PylonScene3DProfile::DeviceFamily::Blaze;
    _scene3DProfile.geometry = PylonScene3DProfile::GeometryKind::DirectXyzRange;
}

void Camera::configureStereoAceStream(GenApi::INodeMap& nodeMap)
{
    _streamKind.store(StreamKind::MultiPart3D, std::memory_order_release);
    enableComponent(nodeMap, "Intensity", {"RGB8", "Mono8"});
    enableComponent(nodeMap, "Disparity", {"Coord3D_C16"});

    std::lock_guard<std::mutex> lock(_scene3DProfileMutex);
    _scene3DProfile.family = PylonScene3DProfile::DeviceFamily::StereoAce;
    _scene3DProfile.geometry = PylonScene3DProfile::GeometryKind::DisparityReconstruction;
}

void Camera::configureStereoMiniStream(GenApi::INodeMap& nodeMap)
{
    _streamKind.store(StreamKind::MultiPart3D, std::memory_order_release);
    enableComponent(nodeMap, "Intensity");
    enableComponent(nodeMap, "Range", {"Coord3D_ABC32f", "Coord3D_C16"});

    std::lock_guard<std::mutex> lock(_scene3DProfileMutex);
    _scene3DProfile.family = PylonScene3DProfile::DeviceFamily::StereoMini;
    _scene3DProfile.geometry = PylonScene3DProfile::GeometryKind::DirectXyzRange;
}

bool Camera::readCaptureSettings()
{
    return accessFeatures([this](GenApi::INodeMap& nodeMap, std::uint64_t) {
        const auto settings = CameraCaptureSettings::read(
            nodeMap, _currentCamera.GetDeviceInfo().GetDeviceClass().c_str(), scene3DProfile());
        _ticksPerSecond.store(settings.ticksPerSecond, std::memory_order_release);
        std::lock_guard<std::mutex> lock(_scene3DProfileMutex);
        _scene3DProfile = settings.profile;
    });
}

void Camera::forgetTimestampTickFrequency() noexcept
{
    _ticksPerSecond.store(0, std::memory_order_release);
}

bool Camera::grab(const size_t frames, GrabRunFinished finished, GrabFrameFailed frameFailed,
                  std::string& reason){
    CameraFixedBufferHooks fixedHooks;
    std::shared_ptr<FixedBufferFactory> fixedFactory;
    auto cleanupFixed = [&] {
        if (fixedFactory) {
            fixedFactory->releaseAllInFlight();
            try { _currentCamera.SetBufferFactory(nullptr); } catch (...) {}
            if (fixedHooks.releaseAll) {
                try { fixedHooks.releaseAll(); } catch (...) {}
            }
            fixedFactory.reset();
        }
    };
    try{
        if(!isOpened()) return false;
        if(_isRunning.load(std::memory_order_acquire)) return false;
        if(_thread.joinable()){
            _thread.join();
        }

        const bool triggerMode = _currentCamera.TriggerMode.GetValue()
            == Basler_UniversalCameraParams::TriggerModeEnums::TriggerMode_On;
        if(!readCaptureSettings()){
            reason = "Camera is disconnected.";
            return false;
        }
        _grabErrorCount.store(0, std::memory_order_release);
        _runDelivered.store(0, std::memory_order_release);
        _runFailed.store(0, std::memory_order_release);

        {
            std::lock_guard<std::mutex> lock(_fixedBufferHooksMutex);
            fixedHooks = _fixedBufferHooks;
        }
        const std::size_t minimumBuffers = triggerMode ? 30U : 6U;
        const Pylon::EGrabStrategy strategy = triggerMode ? GrabStrategy_OneByOne : GrabStrategy_LatestImageOnly;

        const auto startGrabbing = [&](Pylon::IBufferFactory* const factory, const std::size_t buffers) {
            _currentCamera.SetBufferFactory(factory, Pylon::Cleanup_None);
            _currentCamera.MaxNumBuffer = static_cast<std::int64_t>(buffers);
            _currentCamera.StartGrabbing(strategy, GrabLoop_ProvidedByUser);
        };
        std::size_t payloadBytes = 0U;
        if (fixedHooks.acquire && fixedHooks.deliver) {
            try {
                accessFeatures([&](GenApi::INodeMap& nodeMap, std::uint64_t) {
                    auto* payloadNode = nodeMap.GetNode("PayloadSize");
                    if (!payloadNode || !GenApi::IsReadable(payloadNode)) return;
                    const std::int64_t rawPayload = GenApi::CIntegerPtr(payloadNode)->GetValue();
                    if (rawPayload > 0) payloadBytes = static_cast<std::size_t>(rawPayload);
                });
            } catch (...) {
                payloadBytes = 0U;
            }
        }
        if (payloadBytes > 0U) {
            // Whatever keeps the consumer's buffers from being used, the capture itself can still run.
            try {
                auto factory = std::make_shared<FixedBufferFactory>();
                std::weak_ptr<FixedBufferFactory> weakFactory(factory);
                auto addresses = fixedHooks.acquire(payloadBytes, minimumBuffers,
                    [weakFactory](const std::size_t index) {
                        if (const auto live = weakFactory.lock()) live->releaseBuffer(index);
                    });
                if (!addresses.empty()) {
                    fixedFactory = std::move(factory);
                    if (addresses.size() < minimumBuffers) throw std::runtime_error("the consumer gave too few buffers");
                    fixedFactory->configure(std::move(addresses), payloadBytes);
                    startGrabbing(fixedFactory.get(), fixedFactory->size());
                }
            } catch (...) {
                // pylon may pass on what the factory threw (std::bad_alloc), not only its own exceptions.
                std::string cause = "unknown exception";
                try { throw; }
                catch (const GenericException& e) { cause = e.GetDescription(); }
                catch (const std::exception& e) { cause = e.what(); }
                catch (...) {}
                CameraSystem::syslog("Capture into the consumer's buffers did not start, so frames are copied: "
                    + cause, true);
                try { if (_currentCamera.IsGrabbing()) _currentCamera.StopGrabbing(); } catch (...) {}
                cleanupFixed();
            }
        }
        if (!fixedFactory) startGrabbing(nullptr, minimumBuffers);

        _isRunning.store(true, std::memory_order_release);
        _frameSeq.store(0, std::memory_order_release);

        _thread = std::thread([this, frames, finished = std::move(finished),
                               frameFailed = std::move(frameFailed),
                               fixedFactory = std::move(fixedFactory),
                               fixedHooks = std::move(fixedHooks)]() mutable {
            std::size_t slowCallbackCount = 0;
            CameraGrabDiagnostics::RunProgress progress(frames);
            std::string failureReason;
            bool terminalFrameFailure = false;
            const auto notifyFrameFailure = [&](const std::string& cause) {
                if (!frameFailed) return;
                try {
                    frameFailed(cause);
                } catch (...) {
                    CameraSystem::syslog("Grab frame-failure callback failed.", true);
                }
            };
            const auto logFrameFailure = [&](const std::string& cause) {
                _runFailed.store(progress.failed(), std::memory_order_relaxed);
                if (CameraGrabDiagnostics::shouldReportFailure(progress.diagnosticEvents())) {
                    const auto cameraName = getConnectedCameraName();
                    CameraSystem::syslog(cause + " camera="
                        + (cameraName.empty() ? "<unknown>" : cameraName)
                        + " failureCount=" + std::to_string(progress.diagnosticEvents()) + ".", true);
                }
            };
            const auto reportFrameFailure = [&](const std::string& cause) {
                const bool terminal = progress.failedFrame();
                logFrameFailure(cause);
                if (terminal) {
                    failureReason = cause;
                    terminalFrameFailure = true;
                } else {
                    notifyFrameFailure(cause);
                }
                return terminal;
            };
            // Separate SDK container acquisition from consumer callback dispatch.
            // A callback exception is not another failed SDK frame.
            const auto dispatchContainer = [&](const CGrabResultPtr& result, const std::size_t seq,
                                               const CameraCaptureFacts& facts) -> std::optional<std::string> {
                bool containerReady = false;
                try {
                    auto container = result->GetDataContainer();
                    containerReady = true;
                    // Producer data exists; whether a consumer accepts/publishes it
                    // is independently accounted by that consumer.
                    _runDelivered.fetch_add(1, std::memory_order_relaxed);
                    dispatchCallbacks(_grab3DCallbackMutex, _grab3DCallbacks, container, seq, facts);
                } catch (const GenericException& e) {
                    if (!containerReady) return std::string("GetDataContainer failed: ") + e.GetDescription();
                    CameraSystem::syslog(std::string("3D consumer callback failed: ") + e.GetDescription(), true);
                } catch (const std::exception& e) {
                    if (!containerReady) return std::string("GetDataContainer failed: ") + e.what();
                    CameraSystem::syslog(std::string("3D consumer callback failed: ") + e.what(), true);
                } catch (...) {
                    if (!containerReady) return "GetDataContainer failed with an unknown exception.";
                    CameraSystem::syslog("3D consumer callback failed with an unknown exception.", true);
                }
                return std::nullopt;
            };
            try{
                CGrabResultPtr grabResult;

                while(_isRunning.load(std::memory_order_acquire) && _deviceAvailable.load(std::memory_order_acquire) && _currentCamera.IsGrabbing()){
                    if(_currentCamera.RetrieveResult(1000, grabResult, Pylon::TimeoutHandling_Return)){
                        // A multipart result that failed has no components.
                        const auto incomplete = _streamKind.load(std::memory_order_acquire) == StreamKind::MultiPart3D
                            ? std::nullopt : incompleteImageOf(grabResult);
                        std::string grabFailure;
                        if(!grabResult->GrabSucceeded()){
                            grabFailure = "Incomplete grab result errorCode=" + std::to_string(grabResult->GetErrorCode())
                                + " description=" + std::string(grabResult->GetErrorDescription().c_str());
                        }
                        if(grabFailure.empty() || incomplete){
                            if(incomplete){
                                progress.incompleteFrame();
                                logFrameFailure(grabFailure + " receivedBytes=" + std::to_string(incomplete->receivedBytes));
                            }
                            auto seq = _frameSeq.fetch_add(1, std::memory_order_acq_rel) + 1;
                            auto captureFacts = captureFactsFromGrabResult(grabResult);
                            captureFacts.incomplete = incomplete;
                            captureFacts.camera = _identity;
                            captureFacts.ticksPerSecond = _ticksPerSecond.load(std::memory_order_acquire);
                            const auto callbackStarted = std::chrono::steady_clock::now();
                            std::optional<std::string> containerFailure;
                            if(fixedFactory && fixedHooks.deliver){
                                const auto index = static_cast<std::size_t>(grabResult->GetBufferContext());
                                const bool matchesFixed = index < fixedFactory->size()
                                    && fixedFactory->addressOf(index) == grabResult->GetBuffer();
                                if (matchesFixed) {
                                    _runDelivered.fetch_add(1, std::memory_order_relaxed);
                                    // Retain BEFORE deliver so a synchronous reuse(index) inside deliver finds it.
                                    fixedFactory->retainInFlight(index, grabResult);
                                    bool handedOff = false;
                                    try {
                                        handedOff = fixedHooks.deliver(grabResult, index, seq, captureFacts);
                                    } catch (...) {
                                        handedOff = false;
                                    }
                                    // Drop local loop handle before next RetrieveResult; factory holds it until reuse.
                                    grabResult.Release();
                                    if (!handedOff) fixedFactory->releaseBuffer(index);
                                } else if(_streamKind.load(std::memory_order_acquire) == StreamKind::MultiPart3D){
                                    containerFailure = dispatchContainer(grabResult, seq, captureFacts);
                                } else {
                                    CPylonImage image;
                                    attachImage(image, grabResult, incomplete.has_value());
                                    _runDelivered.fetch_add(1, std::memory_order_relaxed);
                                    dispatchCallbacks(_grabCallbackMutex, _grabCallbacks, image, seq, captureFacts);
                                }
                            }else if(_streamKind.load(std::memory_order_acquire) == StreamKind::MultiPart3D){
                                containerFailure = dispatchContainer(grabResult, seq, captureFacts);
                            }else{
                                CPylonImage image;
                                attachImage(image, grabResult, incomplete.has_value());
                                _runDelivered.fetch_add(1, std::memory_order_relaxed);
                                dispatchCallbacks(_grabCallbackMutex, _grabCallbacks, image, seq, captureFacts);
                            }

                            if (containerFailure) {
                                if (reportFrameFailure(*containerFailure)) break;
                                continue;
                            }
                            const auto callbackTime = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - callbackStarted);
                            if(callbackTime >= std::chrono::milliseconds(500)){
                                ++slowCallbackCount;
                                if(slowCallbackCount <= 3 || slowCallbackCount % 100 == 0){
                                    CameraSystem::syslog(getConnectedCameraName() + ": processing frame "
                                        + std::to_string(seq) + " took " + std::to_string(callbackTime.count())
                                        + " ms (" + std::to_string(slowCallbackCount) + " slow frames).", true);
                                }
                            }

                            const bool targetReached = progress.deliveredFrame();
                            if(targetReached){
                                _isRunning.store(false, std::memory_order_release);
                                break;
                            }
                        } else {
                            if (reportFrameFailure(grabFailure)) break;
                        }
                    } else {
                        progress.noResult();
                        if (CameraGrabDiagnostics::shouldReportFailure(progress.diagnosticEvents())) {
                            const auto cameraName = getConnectedCameraName();
                            CameraSystem::syslog(
                                "Grab result timeout/no result camera="
                                    + (cameraName.empty() ? "<unknown>" : cameraName)
                                    + " failureCount=" + std::to_string(progress.diagnosticEvents()) + ".",
                                true);
                        }
                    }
                }
            }catch(const GenericException &e){
                failureReason = e.GetDescription();
                CameraSystem::syslog(e.GetDescription(),true);
            }catch(const std::exception &e){
                failureReason = e.what();
                CameraSystem::syslog(e.what(),true);
            }catch(...){
                failureReason = "Unknown exception in Camera::grab thread.";
                CameraSystem::syslog("Unknown exception in Camera::grab thread.", true);
            }
            const bool targetReached = progress.targetReached();
            const bool stoppedByRequest = targetReached || !_isRunning.load(std::memory_order_acquire);
            if(failureReason.empty() && !stoppedByRequest){
                failureReason = "Camera stopped grabbing.";
            }
            _isRunning.store(false, std::memory_order_release);
            try{
                if(_currentCamera.IsGrabbing()) _currentCamera.StopGrabbing();
            }catch(const GenericException &e){
                CameraSystem::syslog(std::string("StopGrabbing cleanup failed: ")
                    + e.GetDescription(), true);
            }catch(const std::exception &e){
                CameraSystem::syslog(std::string("StopGrabbing cleanup failed: ")
                    + e.what(), true);
            }
            // Release every retained CGrabResultPtr after StopGrabbing() so pylon invokes FreeBuffer()
            // for all buffers BEFORE detaching the factory and destroying host FrameBuffers.
            if (fixedFactory) {
                fixedFactory->releaseAllInFlight();
                try { _currentCamera.SetBufferFactory(nullptr); } catch (...) {}
                if (fixedHooks.releaseAll) {
                    try { fixedHooks.releaseAll(); } catch (...) {}
                }
                fixedFactory.reset();
            }
            // Single reports a returned failed result only after the vendor
            // grab and fixed-buffer ownership have been cleaned up.
            if (terminalFrameFailure) notifyFrameFailure(failureReason);
            if (finished) {
                try {
                    finished(progress.delivered(), stoppedByRequest, failureReason);
                } catch (...) {
                    CameraSystem::syslog("Grab completion callback failed.", true);
                }
            }
        });
        return true;
    }catch(const GenericException &e){
        reason = e.GetDescription();
    }catch(const std::exception &e){
        reason = e.what();
    }
    abandonGrabStart();
    cleanupFixed();
    CameraSystem::syslog("Camera grab start failed: " + reason, true);
    return false;
}

void Camera::abandonGrabStart(){
    _isRunning.store(false, std::memory_order_release);
    try{
        if(_currentCamera.IsGrabbing()) _currentCamera.StopGrabbing();
        // StartGrabbing() locks the parameters of the camera and leaves them locked when it throws.
        // AcquisitionMode would then refuse every later start until the camera is connected again.
        GenApi::CIntegerPtr locked(_currentCamera.GetNodeMap().GetNode("TLParamsLocked"));
        if(locked.IsValid() && GenApi::IsWritable(locked)) locked->SetValue(0);
    }catch(const GenericException &e){
        CameraSystem::syslog(std::string("Cleanup of a failed grab start failed: ") + e.GetDescription(), true);
    }catch(const std::exception &e){
        CameraSystem::syslog(std::string("Cleanup of a failed grab start failed: ") + e.what(), true);
    }
}

CameraAcquisitionStart Camera::startAcquisition(const CameraAcquisitionAction action)
{
    return startAcquisition(action, GrabRunFinished{});
}

CameraAcquisitionStart Camera::startAcquisition(const CameraAcquisitionAction action, GrabRunFinished finished)
{
    return startAcquisition(action, std::move(finished), {});
}

CameraAcquisitionStart Camera::startAcquisition(const CameraAcquisitionAction action, GrabRunFinished finished,
                                               GrabFrameFailed frameFailed)
{
    CameraAcquisitionStart result;
    if (!isOpened()) {
        result.reason = "Camera is disconnected.";
        return result;
    }
    if (_isRunning.load(std::memory_order_acquire)) {
        result.reason = "Camera acquisition is already running.";
        return result;
    }

    const std::string desired = action == CameraAcquisitionAction::Single ? "SingleFrame" : "Continuous";
    std::string failure;
    if (!writeAcquisitionMode(desired, &result.previousMode, &result.currentMode, &failure)) {
        result.reason = failure.empty() ? "AcquisitionMode could not be written." : std::move(failure);
        return result;
    }

    result.modeChanged = result.previousMode != result.currentMode;

    const size_t frames = action == CameraAcquisitionAction::Single ? 1U : 0U;
    std::string refusal;
    if (!grab(frames, std::move(finished), std::move(frameFailed), refusal)) {
        result.reason = refusal.empty() ? "Camera acquisition did not start."
                                        : "Camera acquisition did not start: " + refusal;
        return result;
    }
    result.started = true;
    return result;
}

CameraAcquisitionCapabilities Camera::acquisitionCapabilities() const
{
    std::lock_guard<std::mutex> lock(_acquisitionCapabilitiesMutex);
    return _acquisitionCapabilities;
}

CameraAcquisitionCapabilities Camera::observeAcquisitionCapabilities(GenApi::INodeMap& nodeMap) const
{
    CameraAcquisitionCapabilities capabilities;
    auto* node = nodeMap.GetNode("AcquisitionMode");
    if (!node) {
        capabilities.singleReason = "The device has no AcquisitionMode feature.";
        return capabilities;
    }
    if (!GenApi::IsAvailable(node)) {
        capabilities.singleReason = "AcquisitionMode is not available on this device.";
        return capabilities;
    }
    if (!GenApi::IsWritable(node)) {
        capabilities.singleReason = "AcquisitionMode is not writable in the device's current state.";
        return capabilities;
    }
    try {
        auto* entry = GenApi::CEnumerationPtr(node)->GetEntryByName("SingleFrame");
        if (entry && GenApi::IsAvailable(entry)) capabilities.singleAvailable = true;
        else capabilities.singleReason = "AcquisitionMode does not offer SingleFrame.";
    } catch (const GenericException& error) {
        capabilities.singleReason = std::string("AcquisitionMode entries could not be read: ")
            + error.GetDescription();
    } catch (const std::exception& error) {
        capabilities.singleReason = std::string("AcquisitionMode entries could not be read: ")
            + error.what();
    }
    return capabilities;
}

void Camera::setAcquisitionCapabilities(CameraAcquisitionCapabilities capabilities)
{
    std::lock_guard<std::mutex> lock(_acquisitionCapabilitiesMutex);
    _acquisitionCapabilities = std::move(capabilities);
}

void Camera::refreshAcquisitionCapabilities()
{
    CameraAcquisitionCapabilities capabilities;
    try {
        // A stop/refresh waits for a short change observation instead of silently skipping,
        // so Single availability cannot stay stale until the next write.
        if (!accessFeatures([&](GenApi::INodeMap& nodeMap, std::uint64_t) {
            capabilities = observeAcquisitionCapabilities(nodeMap);
        })) return;
    } catch (const GenericException&) {
        return;
    } catch (const std::exception&) {
        return;
    }
    setAcquisitionCapabilities(std::move(capabilities));
}

void Camera::resetAcquisitionCapabilities(const std::string& reason)
{
    setAcquisitionCapabilities({false, reason});
}

bool Camera::writeAcquisitionMode(const std::string& desired, std::string* previous,
    std::string* current, std::string* reason)
{
    bool observed = false;
    std::string failure;
    CameraAcquisitionCapabilities capabilities;
    try {
        // An acquisition action waits for short feature observation instead of failing
        // with Busy, so a change subscription never blocks a lifecycle request.
        const bool admitted = accessFeatures([&](GenApi::INodeMap& nodeMap, std::uint64_t) {
            auto* node = nodeMap.GetNode("AcquisitionMode");
            if (!node) {
                failure = "The device has no AcquisitionMode feature.";
                return;
            }
            if (!GenApi::IsAvailable(node)) {
                failure = "AcquisitionMode is not available on this device.";
                return;
            }
            if (!GenApi::IsWritable(node)) {
                failure = "AcquisitionMode is not writable in the device's current state.";
                return;
            }
            GenApi::CEnumerationPtr mode(node);
            previous->assign(mode->ToString().c_str());
            if (*previous != desired) mode->FromString(GenICam::gcstring(desired.c_str()));
            current->assign(mode->ToString().c_str());
            if (*current != desired) {
                failure = "AcquisitionMode readback is " + *current + " after requesting " + desired + ".";
                return;
            }
            capabilities = observeAcquisitionCapabilities(nodeMap);
            observed = true;
        });
        if (!admitted) {
            if (reason) *reason = "Camera is disconnected.";
            return false;
        }
    } catch (const GenericException& error) {
        if (reason) *reason = error.GetDescription();
        return false;
    } catch (const std::exception& error) {
        if (reason) *reason = error.what();
        return false;
    } catch (...) {
        if (reason) *reason = "AcquisitionMode could not be written.";
        return false;
    }
    if (!observed) {
        if (reason) *reason = failure.empty() ? "AcquisitionMode could not be written." : std::move(failure);
        return false;
    }
    setAcquisitionCapabilities(std::move(capabilities));
    return true;
}

void Camera::stopLocked(){
    try{
        requestStop();

        if(_thread.joinable() && _thread.get_id() != std::this_thread::get_id()){
            _thread.join();
        }
    }catch(const GenericException &e){
        CameraSystem::syslog(e.GetDescription(),true);
    }catch(const std::exception &e){
        CameraSystem::syslog(std::string("Camera stop failed: ") + e.what(), true);
    }
}

void Camera::stop(){
    // The lifecycle lock is not held here, so the capability refresh can wait for a short
    // feature observation after the SDK unlocked AcquisitionMode.
    stopLocked();
    refreshAcquisitionCapabilities();
}

void Camera::requestStop()
{
    _isRunning.store(false, std::memory_order_release);
}

CameraRuntimeDiagnostics Camera::runtimeDiagnostics() const noexcept
{
    return {_isRunning.load(std::memory_order_acquire),
        _runDelivered.load(std::memory_order_acquire),
        _runFailed.load(std::memory_order_acquire)};
}

std::vector<string> Camera::getUpdatedCameraList() const {
    return _system->getCameraList();
}

std::vector<string> Camera::getCachedCameraList() const {
    return _system->getCachedCameraList();
}

GenApi::INodeMap &Camera::getNodeMap(){
    return _currentCamera.GetNodeMap();
}

bool Camera::accessFeatures(const std::function<void(GenApi::INodeMap&, std::uint64_t)>& operation, bool* busy)
{
    if (busy) *busy = false;
    std::unique_lock<std::mutex> lifecycle(_featureLifecycleMutex, std::defer_lock);
    if (busy) {
        if (!lifecycle.try_lock()) { *busy = true; return false; }
    } else lifecycle.lock();
    Pylon::AutoLock cameraLock(_currentCamera.GetLock());
    if (!_deviceAvailable.load(std::memory_order_acquire) || !_currentCamera.IsOpen()) return false;
    auto& map = _currentCamera.GetNodeMap();
    GenApi::AutoLock nodeLock(map.GetLock());
    operation(map, _connectionGeneration.load(std::memory_order_acquire));
    return true;
}

PylonScene3DProfile Camera::scene3DProfile() const
{
    std::lock_guard<std::mutex> lock(_scene3DProfileMutex);
    return _scene3DProfile;
}

Camera::CallbackId Camera::registerDeviceRemovedCallback(DeviceRemovedCallback cb)
{
    return registerCallback(_removedCallbackMutex, _removedCallbacks, _nextRemovedCallbackId, std::move(cb));
}

bool Camera::deregisterDeviceRemovedCallback(const CallbackId id)
{
    return deregisterCallback(_removedCallbackMutex, _removedCallbacks, id);
}

void Camera::clearDeviceRemovedCallbacks()
{
    clearCallbacks(_removedCallbackMutex, _removedCallbacks);
}

Camera::CallbackId Camera::registerNodeUpdatedCallback(NodeCallback cb)
{
    return registerCallback(_nodeCallbackMutex, _nodeCallbacks, _nextNodeCallbackId, std::move(cb));
}

bool Camera::deregisterNodeUpdatedCallback(const CallbackId id)
{
    return deregisterCallback(_nodeCallbackMutex, _nodeCallbacks, id);
}

void Camera::clearNodeUpdatedCallbacks()
{
    clearCallbacks(_nodeCallbackMutex, _nodeCallbacks);
}

void Camera::OnDetached(CInstantCamera &camera){
    _deviceAvailable.store(false, std::memory_order_release);
}

void Camera::OnDestroyed(CInstantCamera &camera){
    requestStop();
    _deviceAvailable.store(false, std::memory_order_release);
    resetAcquisitionCapabilities("Camera is disconnected.");
    dispatchCallbacks(_statusMutex, _statusObservers, GrabbingStatus, false);
    dispatchCallbacks(_statusMutex, _statusObservers, ConnectionStatus, false);
}

void Camera::OnOpened(CInstantCamera &camera){
    markOpened(camera);
}

void Camera::OnClosed(CInstantCamera &camera){
    _deviceAvailable.store(false, std::memory_order_release);
    resetAcquisitionCapabilities("Camera is disconnected.");
    {
        std::lock_guard<std::mutex> lock(_connectionStateMutex);
        _connectedCameraName.clear();
    }
    dispatchCallbacks(_statusMutex, _statusObservers, ConnectionStatus, false);
}

void Camera::OnCameraDeviceRemoved(CInstantCamera &camera){
    requestStop();
    _deviceAvailable.store(false, std::memory_order_release);
    resetAcquisitionCapabilities("Camera is disconnected.");
    const auto cameraName = safeCameraName(camera, getConnectedCameraName());
    {
        std::lock_guard<std::mutex> lock(_connectionStateMutex);
        _connectedCameraName.clear();
    }
    dispatchCallbacks(_statusMutex, _statusObservers, GrabbingStatus, false);
    dispatchCallbacks(_statusMutex, _statusObservers, ConnectionStatus, false);
    dispatchCallbacks(_removedCallbackMutex, _removedCallbacks, cameraName);
}

void Camera::OnGrabStarted(CInstantCamera &camera){
    dispatchCallbacks(_statusMutex, _statusObservers, GrabbingStatus, true);
}

void Camera::OnGrabStopped(CInstantCamera &camera){
    dispatchCallbacks(_statusMutex, _statusObservers, GrabbingStatus, false);
}

void Camera::OnGrabError(CInstantCamera& camera, const char* errorMessage)
{
    const auto failureCount = _grabErrorCount.fetch_add(1, std::memory_order_relaxed) + 1U;
    if (!CameraGrabDiagnostics::shouldReportFailure(failureCount)) return;

    const auto cameraName = safeCameraName(camera, getConnectedCameraName());
    CameraSystem::syslog(
        "Camera grab error camera="
            + (cameraName.empty() ? "<unknown>" : cameraName)
            + " failureCount=" + std::to_string(failureCount)
            + " description=" + (errorMessage ? errorMessage : "<none>") + ".",
        true);
}

void Camera::OnCameraEvent(CInstantCamera &camera, intptr_t userProvidedId, GenApi::INode *pNode){
    if(!pNode || !_deviceAvailable.load(std::memory_order_acquire)) return;

    std::string nodeName;

    try{
        nodeName = pNode->GetName().c_str();
    }catch(const GenericException &e){
        CameraSystem::syslog(e.GetDescription(), true);
        return;
    }catch(const std::exception &e){
        CameraSystem::syslog(e.what(), true);
        return;
    }

    if(!nodeName.empty()){
        dispatchCallbacks(_nodeCallbackMutex, _nodeCallbacks, nodeName);
    }
}

void Camera::markOpened(CInstantCamera& camera)
{
    const auto cameraName = safeCameraName(camera, {});
    bool wasAvailable;
    {
        std::lock_guard<std::mutex> lock(_connectionStateMutex);
        _connectedCameraName = cameraName;
        wasAvailable = _deviceAvailable.exchange(true, std::memory_order_acq_rel);
        if (!wasAvailable) _connectionGeneration.fetch_add(1, std::memory_order_acq_rel);
    }
    if(wasAvailable) return;

    dispatchCallbacks(_statusMutex, _statusObservers, ConnectionStatus, true);
}

void Camera::registerNodeEventHandlers()
{
    clearNodeEventHandlers();

    GenApi::NodeList_t nodes;
    _currentCamera.GetNodeMap().GetNodes(nodes);
    for(const auto cur : nodes){
        if(cur->GetName() == "Root") continue;
        if(cur->GetPrincipalInterfaceType() != GenApi::intfICategory) continue;
        if(!GenApi::IsAvailable(cur)) continue;

        GenApi::NodeList_t children;
        cur->GetChildren(children);

        for(const auto child : children){
            const auto accessMode = child->GetAccessMode();
            if(accessMode != GenApi::RO && accessMode != GenApi::RW) continue;
            if(!GenApi::IsReadable(child)) continue;

            try{
                std::string nodeName = child->GetName().c_str();
                if(std::find(_registeredNodeEventNames.begin(), _registeredNodeEventNames.end(), nodeName) != _registeredNodeEventNames.end()) continue;

                _currentCamera.RegisterCameraEventHandler(this,
                                                         nodeName.c_str(),
                                                         _allottedNumber,
                                                         ERegistrationMode::RegistrationMode_Append,
                                                         ECleanup::Cleanup_None,
                                                         CameraEventAvailability_Optional);
                _registeredNodeEventNames.push_back(std::move(nodeName));
            }catch(const GenericException &e){
                CameraSystem::syslog(e.GetDescription(), true);
            }
        }
    }
}

void Camera::clearNodeEventHandlers()
{
    for(const auto& nodeName : _registeredNodeEventNames){
        _currentCamera.DeregisterCameraEventHandler(this, nodeName.c_str());
    }
    _registeredNodeEventNames.clear();
}

