#ifndef CAMERA_H
#define CAMERA_H

/**
 * @file Camera.h
 * @brief Wrapper for one Basler pylon camera connection, grab loop, and node callbacks.
 *
 * Keeps SDK types inside the Camera submodule and exposes status/grab callback
 * hooks to the host application.
 */

#include <pylon/PylonIncludes.h>
#include <pylon/BaslerUniversalInstantCamera.h>
#include "PylonScene3DProfile.h"
#include <chrono>
#include <thread>
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

using namespace Pylon;
using namespace std;

class CameraSystem;
/** @brief Who captured; none of it can change while the camera is connected. */
struct CameraIdentity {
    std::string vendor;
    std::string model;
    std::string serialNumber;
};
/** @brief An image of which only a part arrived. pylon tells how many bytes did, not which ones. */
struct CameraIncompleteImage {
    std::uint64_t receivedBytes = 0;
    /** Bytes of the whole image; unknown when other data follows the image in the buffer. */
    std::optional<std::uint64_t> expectedBytes;
};
/** @brief What is known about the capture of one grab result; absent when the camera did not say. */
struct CameraCaptureFacts {
    /** Native ChunkFrameID; zero is a valid identifier and negative sentinels are omitted. */
    std::optional<std::uint64_t> frameId;
    /** Device time in camera ticks; zero is valid and negative sentinels are omitted. */
    std::optional<std::uint64_t> timestampTicks;
    /** Ticks of timestampTicks per second; zero when the camera does not tell. */
    std::uint64_t ticksPerSecond = 0;
    /** Exposure time of this frame in microseconds. Only chunk data tells it. */
    std::optional<double> exposureTimeUs;
    CameraIdentity camera;
    /**
     * Present when the image did not arrive as a whole. pylon counts the bytes that arrived; it does not say which ones.
     * The image is shown up to receivedBytes, but which of its samples are measured is not known. Check this before
     * measuring.
     */
    std::optional<CameraIncompleteImage> incomplete;

    /**
     * @brief Applies the signed-chunk rule without borrowing the grab result.
     * @details A missing node or a negative sentinel omits that fact. A zero id and time stay
     * present; an exposure time has to be a positive number.
     */
    [[nodiscard]] static CameraCaptureFacts fromChunkValues(
        std::optional<std::int64_t> rawFrameId,
        std::optional<std::int64_t> rawTimestampTicks,
        std::optional<double> rawExposureTimeUs = std::nullopt) noexcept;
    /**
     * @brief Tick frequency of the camera clock.
     * @details GigE cameras report GevTimestampTickFrequency. USB3 Vision cameras have no such
     * feature and count nanoseconds. Zero for every other camera that reports none.
     */
    [[nodiscard]] static std::uint64_t timestampTickFrequency(
        std::optional<std::int64_t> gevTimestampTickFrequency,
        const std::string& deviceClass) noexcept;
};
/** @brief What the frames of a capture need and the camera does not send with them. */
struct CameraCaptureSettings {
    /** See CameraCaptureFacts::ticksPerSecond. */
    std::uint64_t ticksPerSecond = 0;
    PylonScene3DProfile profile;

    /**
     * @brief Reads the settings of the camera as it is now.
     * @details A capture works without them. A value that the camera refuses to tell is logged and
     * stays unknown; the one of an earlier capture is not used again. A stereo calibration that is
     * not complete is unknown as a whole.
     * @param profile What the camera is; only its calibration is read.
     */
    [[nodiscard]] static CameraCaptureSettings read(
        GenApi::INodeMap& nodeMap,
        const std::string& deviceClass,
        PylonScene3DProfile profile);
};
/** @brief Live producer counters for the Camera device statusbar. */
struct CameraRuntimeDiagnostics {
    bool grabbing = false;
    /** Frames that were passed on, incomplete images included. */
    std::uint64_t delivered = 0;
    /** Results that pylon calls failed: frames without an image, and incomplete images. */
    std::uint64_t failed = 0;
};
/** @brief The acquisition action that owns AcquisitionMode and its frame count. */
enum class CameraAcquisitionAction { Single, Live };
/** @brief Copies an acquisition start and the AcquisitionMode change it applied. */
struct CameraAcquisitionStart {
    bool started = false;
    std::string reason;
    bool modeChanged = false;
    std::string previousMode;
    std::string currentMode;
};
/** @brief Copies cached Single availability observed from the remote node map. */
struct CameraAcquisitionCapabilities {
    bool singleAvailable = false;
    std::string singleReason;
};
/**
 * @brief Optional external fixed-buffer hooks for 2D captures (zero copy into host memory).
 *
 * Keeps Camera independent of any specific host SDK. When installed, Camera uses acquire() before
 * StartGrabbing(). When acquire() gives no buffers or throws, or when pylon refuses them, the capture
 * runs with pylon's own buffers.
 */
struct CameraFixedBufferHooks {
    /**
     * Requests fixed buffers of @p payloadBytes each with at least @p minimumBuffers for pylon.
     * @p releaseBuffer(i) must be called when downstream readers finish with buffer i.
     * Returns the fixed buffer addresses, or empty to use pylon's own buffers.
     */
    std::function<std::vector<void*>(std::size_t payloadBytes, std::size_t minimumBuffers,
                                     std::function<void(std::size_t)> releaseBuffer)> acquire;
    /**
     * Delivers one 2D grab result residing in fixed buffer @p bufferIndex; @p facts say whether it is incomplete.
     * Must return true if @p releaseBuffer(bufferIndex) will be called by the consumer; returning
     * false causes Camera to release the grab result immediately (re-queueing bufferIndex in pylon).
     */
    std::function<bool(const Pylon::CGrabResultPtr& result, std::size_t bufferIndex,
                       std::size_t sequence, const CameraCaptureFacts& facts)> deliver;
    /** Called after StopGrabbing() and all fixed buffers have been revoked from pylon. */
    std::function<void()> releaseAll;
};
/** @brief Copies a transport-owned target identity independently of feature widgets. */
struct CameraDeviceDescriptor { std::string id; std::string displayName; std::string serial; };
class Camera : public Pylon::CConfigurationEventHandler,
               public Pylon::CCameraEventHandler
{
    friend class CameraSystem;

public:
    using CallbackId = size_t;

    explicit Camera(CameraSystem* parent, int allottedNumber=0);
    ~Camera() override;

    enum Status{
        GrabbingStatus,
        ConnectionStatus
    };
    using StatusCallback = std::function<void(Status status, bool on)>;
    /**
     * @brief Registers a callback for camera status transitions.
     * @param cb Callback invoked when grabbing or connection state changes.
     * @return Callback identifier that can be passed to `deregisterStatusCallback()`.
     */
    CallbackId registerStatusCallback(StatusCallback cb);
    /**
     * @brief Removes a previously registered camera status callback.
     * @param id Callback identifier returned by `registerStatusCallback()`.
     * @return `true` if the callback existed and was removed.
     */
    bool deregisterStatusCallback(CallbackId id);
    /**
     * @brief Removes every registered camera status callback.
     */
    void clearStatusCallbacks();

    /**
     * @brief Opens a camera by friendly name or exact identity.
     * @param cameraName Target friendly name, full name, or empty for the first accessible camera.
     * @param errorOut When non-null, cleared on entry and filled with the SDK exception detail on failure.
     */
    bool open(const std::string& cameraName="", std::string* errorOut = nullptr);
    /**
     * @brief Opens one enumerated device by its copied enumeration identity.
     * @param deviceInfo Enumeration identity from a caller-owned device search.
     * @param errorOut When non-null, cleared on entry and filled with the SDK exception detail on failure.
     */
    bool open(const Pylon::CDeviceInfo& deviceInfo, std::string* errorOut = nullptr);
    bool isOpened() const;
    void close();
    std::string getConnectedCameraName() const;
    /** @brief Copies the cached targets, or refreshes the catalog when requested. */
    std::vector<CameraDeviceDescriptor> deviceCatalog(bool refresh) const;
    /** @brief Reports one grab worker ending, why it ended, and whether a stop was requested. */
    using GrabRunFinished = std::function<void(std::size_t delivered, bool stoppedByRequest, const std::string& reason)>;
    /**
     * @brief Reports one returned result that no grab callback got: pylon calls it failed, and it has no image.
     * An incomplete 2D image goes to the GrabCallback instead. A receive timeout or a consumer rejection is not reported.
     */
    using GrabFrameFailed = std::function<void(const std::string& reason)>;
    /** @brief Receives a physical-removal notification with the connected camera name. */
    using DeviceRemovedCallback = std::function<void(const std::string& cameraName)>;
    /**
     * @brief Registers a callback for physical removal of the connected camera.
     * @return Callback identifier that can be passed to `deregisterDeviceRemovedCallback()`.
     */
    CallbackId registerDeviceRemovedCallback(DeviceRemovedCallback cb);
    /**
     * @brief Removes a previously registered removal callback.
     * @return `true` if the callback existed and was removed.
     */
    bool deregisterDeviceRemovedCallback(CallbackId id);
    /** @brief Removes every registered removal callback. */
    void clearDeviceRemovedCallbacks();

    using GrabCallback = std::function<void(const CPylonImage&, size_t frame, const CameraCaptureFacts& facts)>;
    /**
     * @brief Registers a callback for 2D grab results.
     * @param cb Callback invoked for every 2D image, incomplete ones included: CameraCaptureFacts::incomplete is set
     * for them, and GrabFrameFailed is not called. Diagnostics count such an image as delivered and as failed.
     * @return Callback identifier that can be passed to `deregisterGrabCallback()`.
     */
    CallbackId registerGrabCallback(GrabCallback cb);
    /**
     * @brief Removes a previously registered 2D grab callback.
     * @param id Callback identifier returned by `registerGrabCallback()`.
     * @return `true` if the callback existed and was removed.
     */
    bool deregisterGrabCallback(CallbackId id);
    /**
     * @brief Removes every registered 2D grab callback.
     */
    void clearGrabCallbacks();

    using Grab3DCallback = std::function<void(const Pylon::CPylonDataContainer&, size_t frame, const CameraCaptureFacts& facts)>;
    /**
     * @brief Registers a callback for 3D grab results.
     * @param cb Callback invoked for every successfully grabbed 3D container. A failed one has no data and goes to
     * GrabFrameFailed.
     * @return Callback identifier that can be passed to `deregisterGrab3DCallback()`.
     */
    CallbackId registerGrab3DCallback(Grab3DCallback cb);
    /**
     * @brief Removes a previously registered 3D grab callback.
     * @param id Callback identifier returned by `registerGrab3DCallback()`.
     * @return `true` if the callback existed and was removed.
     */
    bool deregisterGrab3DCallback(CallbackId id);
    /**
     * @brief Removes every registered 3D grab callback.
     */
    void clearGrab3DCallbacks();

    /** @brief Installs or clears optional fixed-buffer hooks for eligible 2D captures. */
    void setFixedBufferHooks(CameraFixedBufferHooks hooks);

    /**
     * @brief Writes AcquisitionMode for the requested action and starts its native acquisition.
     * @param action Single writes `SingleFrame` and targets one frame; Live writes `Continuous`.
     * @return The applied or refused start, including the previous/current mode when changed.
     * @note Only AcquisitionMode is written; trigger and other user settings stay untouched.
     */
    CameraAcquisitionStart startAcquisition(CameraAcquisitionAction action);
    /**
     * @brief Starts the action and reports how its grab worker ended.
     * @param finished Called once on the grab worker; may be empty. A refused start does not call it.
     */
    CameraAcquisitionStart startAcquisition(CameraAcquisitionAction action, GrabRunFinished finished);
    /** Also reports results without an image from the same grab worker, see GrabFrameFailed. Single
     * reports such a result after native cleanup and before finished. */
    CameraAcquisitionStart startAcquisition(CameraAcquisitionAction action, GrabRunFinished finished,
                                           GrabFrameFailed frameFailed);
    /** @brief Copies cached Single availability without an SDK wait. */
    [[nodiscard]] CameraAcquisitionCapabilities acquisitionCapabilities() const;
    /** @brief Refreshes the cached Single availability through the existing feature admission. */
    void refreshAcquisitionCapabilities();
    /**
     * @brief Gives no tick frequency to further frames until the next start reads it again.
     * @note Call before writing a feature that switches the camera clock, such as PTP.
     */
    void forgetTimestampTickFrequency() noexcept;
    /** Requests stop and joins the frame-receive worker. */
    void stop();
    /** Requests worker stop without joining the caller. */
    void requestStop();
    /** @brief Returns live producer counters for the device statusbar. */
    [[nodiscard]] CameraRuntimeDiagnostics runtimeDiagnostics() const noexcept;

    std::vector<std::string> getUpdatedCameraList() const;
    std::vector<std::string> getCachedCameraList() const;
    GenApi::INodeMap& getNodeMap();
    /** @brief Runs short feature work under owning locks; a busy output selects nonwaiting admission.
     *  @note Without a busy output, worker callers retain serialized waiting behavior.
     */
    bool accessFeatures(const std::function<void(GenApi::INodeMap&, std::uint64_t)>& operation,
        bool* busy = nullptr);
    [[nodiscard]] PylonScene3DProfile scene3DProfile() const;

    using NodeCallback = std::function<void(const std::string& nodeName)>;
    /**
     * @brief Registers a callback for node updates emitted by camera events.
     * @param cb Callback invoked with the node name when a camera node changes.
     * @return Callback identifier that can be passed to `deregisterNodeUpdatedCallback()`.
     */
    CallbackId registerNodeUpdatedCallback(NodeCallback cb);
    /**
     * @brief Removes a previously registered node update callback.
     * @param id Callback identifier returned by `registerNodeUpdatedCallback()`.
     * @return `true` if the callback existed and was removed.
     */
    bool deregisterNodeUpdatedCallback(CallbackId id);
    /**
     * @brief Removes every registered node update callback.
     */
    void clearNodeUpdatedCallbacks();
private:
    enum class StreamKind
    {
        Image2D,
        MultiPart3D
    };

    CameraSystem *_system;
    mutable std::mutex _connectionStateMutex;
    std::string _connectedCameraName;
    /** @brief Shares SDK setup behind the existing lifecycle lock. */
    bool openLocked(const std::string& cameraName, bool exactIdentity = false, std::string* errorOut = nullptr);
    /** @brief Attaches and opens one created device; the caller holds the lifecycle lock. */
    bool openAttached(Pylon::IPylonDevice* device, std::string* errorOut = nullptr);
    /** @brief Shares SDK teardown and reports failure behind the existing lifecycle lock. */
    bool closeLocked(std::string* errorOut = nullptr);
    /** @brief Stops acquisition without re-observing features; the caller holds the lifecycle lock. */
    void stopLocked();
    int _allottedNumber = 0;

    std::thread _thread;
    std::atomic<bool> _isRunning=false;
    std::atomic<bool> _deviceAvailable=false;
    std::atomic<std::uint64_t> _connectionGeneration{0};
    std::mutex _featureLifecycleMutex;

    std::mutex _statusMutex;
    std::unordered_map<size_t, StatusCallback> _statusObservers;
    std::atomic<size_t> _nextStatusObserverId{1};

    std::mutex _grabCallbackMutex;
    std::unordered_map<size_t, GrabCallback> _grabCallbacks;
    std::atomic<size_t> _nextGrabCallbackId{1};

    std::mutex _grab3DCallbackMutex;
    std::unordered_map<size_t, Grab3DCallback> _grab3DCallbacks;
    std::atomic<size_t> _nextGrab3DCallbackId{1};

    mutable std::mutex _fixedBufferHooksMutex;
    CameraFixedBufferHooks _fixedBufferHooks;

    std::mutex _nodeCallbackMutex;
    std::unordered_map<size_t, NodeCallback> _nodeCallbacks;
    std::atomic<size_t> _nextNodeCallbackId{1};

    std::mutex _removedCallbackMutex;
    std::unordered_map<size_t, DeviceRemovedCallback> _removedCallbacks;
    std::atomic<size_t> _nextRemovedCallbackId{1};

    std::atomic<size_t> _frameSeq{0};
    std::atomic<size_t> _grabErrorCount{0};
    std::atomic<std::uint64_t> _runDelivered{0};
    std::atomic<std::uint64_t> _runFailed{0};
    std::atomic<StreamKind> _streamKind{StreamKind::Image2D};
    /** Written while connecting, before any grab worker reads it. */
    CameraIdentity _identity;
    std::atomic<std::uint64_t> _ticksPerSecond{0};
    std::vector<std::string> _registeredNodeEventNames;
    mutable std::mutex _scene3DProfileMutex;
    PylonScene3DProfile _scene3DProfile;
    mutable std::mutex _acquisitionCapabilitiesMutex;
    CameraAcquisitionCapabilities _acquisitionCapabilities{
        false, "The camera connection has not observed AcquisitionMode yet."};

    /**
     * @brief Arms pylon acquisition after the caller has applied AcquisitionMode.
     * @param frames Number of frames to deliver, or zero for continuous mode.
     * @param finished Called once on the grab worker with the delivered count.
     * @param frameFailed Called for a failed returned frame; Single reports after native cleanup.
     * @param reason Receives why pylon refused the start.
     * @return `true` when the grab worker started.
     */
    bool grab(size_t frames, GrabRunFinished finished, GrabFrameFailed frameFailed, std::string& reason);
    /**
     * @brief Reads once per start what frames need and the camera does not send with them.
     * @return `false` while disconnected.
     */
    bool readCaptureSettings();
    /** @brief Leaves the camera ready for another start after pylon refused one. */
    void abandonGrabStart();
    /** @brief Writes AcquisitionMode and refreshes the cached Single availability. */
    bool writeAcquisitionMode(const std::string& desired, std::string* previous,
        std::string* current, std::string* reason);
    /** @brief Observes AcquisitionMode's SingleFrame capability on one node map. */
    CameraAcquisitionCapabilities observeAcquisitionCapabilities(GenApi::INodeMap& nodeMap) const;
    /** @brief Stores one copied capability snapshot. */
    void setAcquisitionCapabilities(CameraAcquisitionCapabilities capabilities);
    /** @brief Reports a disconnected lifetime instead of a stale capability. */
    void resetAcquisitionCapabilities(const std::string& reason);

    /** @brief Exposes the SDK's recursive lifecycle lock to this owning wrapper. */
    class LockedCamera final : public CBaslerUniversalInstantCamera {
    public:
        using Pylon::CInstantCamera::GetLock;
    };
    LockedCamera _currentCamera;

    void configureStreamForConnectedCamera();
    void configureBlazeStream(GenApi::INodeMap& nodeMap);
    void configureStereoAceStream(GenApi::INodeMap& nodeMap);
    void configureStereoMiniStream(GenApi::INodeMap& nodeMap);
    void markOpened(Pylon::CInstantCamera& camera);
    void registerNodeEventHandlers();
    void clearNodeEventHandlers();


protected:
    // Pylon::CConfigurationEventHandler functions
    void OnDetached(Pylon::CInstantCamera& camera) override;
    void OnDestroyed(Pylon::CInstantCamera& camera) override;
    void OnOpened(Pylon::CInstantCamera& camera) override;
    void OnClosed(Pylon::CInstantCamera& camera) override;
    void OnGrabStarted(Pylon::CInstantCamera& camera) override;
    void OnGrabStopped(Pylon::CInstantCamera& camera) override;
    void OnGrabError(Pylon::CInstantCamera& camera, const char* errorMessage) override;
    void OnCameraDeviceRemoved(Pylon::CInstantCamera& camera) override;

    // Pylon::CCameraEventHandler function
    void OnCameraEvent(Pylon::CInstantCamera& camera, intptr_t userProvidedId, GenApi::INode* pNode) override;

};

#endif // CAMERA_H
