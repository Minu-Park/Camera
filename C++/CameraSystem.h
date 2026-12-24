#ifndef CAMERASYSTEM_H
#define CAMERASYSTEM_H

/**
 * @file CameraSystem.h
 * @brief Manages Basler pylon runtime access, device listing, and Camera creation.
 *
 * Owns Camera wrapper instances and keeps transport-layer device creation inside
 * the Camera submodule.
 */

#include <pylon/PylonIncludes.h>
#include "Camera.h"

#include <cstddef>
#include <functional>
#include <mutex>
#include <thread>

using namespace Pylon;
using namespace std;

class CameraSystem{
public:
    using DeviceEnumerator = std::function<void(DeviceInfoList_t&)>;

    CameraSystem();
    explicit CameraSystem(DeviceEnumerator deviceEnumerator);
    ~CameraSystem();

    void updateCameraList();
    std::vector<std::string> getCameraList();
    std::vector<std::string> getCachedCameraList() const;
    /** @brief Copies cached identities, optionally refreshing them through the discovery authority. */
    std::vector<CameraDeviceDescriptor> deviceCatalog(bool refresh);
    bool isAccessible(const std::string &camera);

    CDeviceInfo getCameraInfo(const std::string &cameraName);

    Camera* addCamera();
    void removeCamera(Camera* camera);
    Camera* getCamera(int allottedNumber) const;
    IPylonDevice *createDevice(const std::string &cameraName="", bool exactIdentity = false);
    /** @brief Creates one device from a caller-owned enumeration identity. */
    IPylonDevice *createDevice(const CDeviceInfo &deviceInfo);
    /** @brief Composes the zero-device diagnostic from the live pylon environment. */
    static std::string emptyDiscoveryMessage();

    /** @brief Receives the diagnostics of the module; may be called from any thread. */
    using Log = std::function<void(const std::string &message, bool warning)>;
    /** @brief Sets who receives the diagnostics of every camera. Without one they are dropped. */
    static void setLog(Log log);
    static void syslog(const std::string &message, bool warning=false);

private:
    void updateCameraListImpl();
    std::vector<CameraDeviceDescriptor> deviceCatalogLocked() const;

    DeviceEnumerator _deviceEnumerator;
    CTlFactory *_tlFactory = nullptr;
    DeviceInfoList_t _devices;
    std::vector<Camera*> _cameraList;
    std::size_t _nextCameraNumber = 0;
    mutable std::mutex _mutex;
    std::mutex _enumerationMutex;
};


#endif // CAMERASYSTEM_H
