#include <Playground/DevicePlugin.h>

#include "Camera.h"
#include "CameraDeviceIdentity.h"
#include "CameraGrabDiagnostics.h"
#include "CameraParameters.h"
#include "CameraSystem.h"
#include "PylonAssemblyRejection.h"
#include "PylonGraphicsFrameAdapter.h"

#include <pylon/PylonIncludes.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using namespace playground;

/** @brief Fence for callbacks pylon already copied for dispatch when they are deregistered. */
struct CallbackState {
    bool enter()
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (closed) return false;
        ++inFlight;
        return true;
    }
    void leave()
    {
        bool idle = false;
        {
            std::lock_guard<std::mutex> lock(mutex);
            idle = --inFlight == 0;
        }
        if (idle) idleCondition.notify_all();
    }
    /** @brief Refuses new entries and waits until every entered callback has left. */
    void close()
    {
        std::unique_lock<std::mutex> lock(mutex);
        closed = true;
        idleCondition.wait(lock, [this] { return inFlight == 0; });
    }

    std::mutex mutex;
    std::condition_variable idleCondition;
    std::size_t inFlight = 0;
    bool closed = false;
};

struct CallbackGuard {
    explicit CallbackGuard(const std::shared_ptr<CallbackState>& state) : state(state), entered(state->enter()) {}
    ~CallbackGuard() { if (entered) state->leave(); }
    CallbackGuard(const CallbackGuard&) = delete;
    CallbackGuard& operator=(const CallbackGuard&) = delete;
    explicit operator bool() const noexcept { return entered; }
    std::shared_ptr<CallbackState> state;
    bool entered = false;
};

[[nodiscard]] const char* imageReasonText(const PylonImageRejection::Reason reason) noexcept
{
    using Reason = PylonImageRejection::Reason;
    switch (reason) {
    case Reason::MissingBytes: return "image bytes are missing";
    case Reason::InvalidDimensions: return "image dimensions are invalid";
    case Reason::UnsupportedFormat: return "image pixel format is not supported natively";
    case Reason::InvalidStride: return "image stride is invalid";
    case Reason::StrideBelowMinimum: return "image stride is below the row size";
    case Reason::ExtentOverflow: return "image extent is too large";
    case Reason::TruncatedBytes: return "image bytes are truncated";
    case Reason::OddWidth: return "image width is odd for its format";
    case Reason::UnsupportedConversion: return "image format conversion failed";
    case Reason::StorageRefused: return "frame storage was refused";
    case Reason::NoImage: break;
    }
    return "no image was produced";
}

[[nodiscard]] const char* rangeReasonText(const PylonRangeRejection::Reason reason) noexcept
{
    using Reason = PylonRangeRejection::Reason;
    switch (reason) {
    case Reason::MissingRange: return "range part is missing";
    case Reason::MissingData: return "range data is missing";
    case Reason::InvalidDimensions: return "range dimensions are invalid";
    case Reason::UnsupportedFormat: return "range format is not supported";
    case Reason::InvalidLayout: return "range layout is invalid";
    case Reason::StrideBelowMinimum: return "range stride is below the row size";
    case Reason::TruncatedData: return "range data is truncated";
    case Reason::MissingCalibration: return "range calibration is missing";
    case Reason::InvalidCalibration: return "range calibration is invalid";
    case Reason::UnsupportedGeometry: return "range geometry is not supported";
    case Reason::UnsupportedUnit: return "range unit is not supported";
    case Reason::SizeLimitExceeded: return "range size limit exceeded";
    case Reason::StorageRefused: return "frame storage was refused";
    }
    return "range assembly failed";
}

class BaslerDevice final : public Device
{
public:
    BaslerDevice(std::shared_ptr<CameraSystem> system, Pylon::CDeviceInfo info)
        : _system(std::move(system)), _info(std::move(info)), _state(std::make_shared<CallbackState>())
    {
    }

    ~BaslerDevice() override { shutdownCamera(); }

    void open() override
    {
        _camera = _system->addCamera();
        if (!_camera) throw DeviceError("No Basler camera was detected.");
        std::string error;
        if (!_camera->open(_info, &error))
            throw DeviceError(error.empty() ? "The camera could not be opened." : error);
        try {
            const bool accessed = _camera->accessFeatures(
                [&](GenApi::INodeMap& map, std::uint64_t) {
                    GenApi::NodeList_t nodes;
                    map.GetNodes(nodes);
                    for (auto* node : nodes) {
                        const auto described = CameraParameters::describe(node);
                        if (!described) continue;
                        if (described->command) {
                            const std::string name = described->parameter.name;
                            addCommand(described->parameter, [this, name] { runCommand(name); },
                                [this, name] { return readParameter(name); });
                        } else {
                            const std::string name = described->parameter.name;
                            addParameter(described->parameter, [this, name] { return readParameter(name); },
                                [this, name](const ParameterValue& value) { writeParameter(name, value); });
                        }
                    }
                });
            if (!accessed) throw DeviceError("Camera is disconnected.", DeviceErrorKind::Disconnected);
        } catch (const Pylon::GenericException& exception) {
            throw DeviceError(exception.GetDescription());
        } catch (const DeviceError&) {
            throw;
        } catch (const std::exception& exception) {
            throw DeviceError(exception.what());
        }
        registerCallbacks();
        syncSingleAvailability();
    }

    void close() override { shutdownCamera(); }

    void start(CaptureMode mode) override
    {
        _stopping.store(false, std::memory_order_release);
        _cancelled.store(false, std::memory_order_release);
        // Both callbacks are confined to one grab worker, and their terminal
        // state must not be reset by a later start.
        const auto notifications = std::make_shared<CameraGrabDiagnostics::RunNotifications>(
            mode == CaptureMode::Single);
        const auto started = _camera->startAcquisition(
            mode == CaptureMode::Single ? CameraAcquisitionAction::Single : CameraAcquisitionAction::Live,
            [this, notifications](const std::size_t delivered, const bool, const std::string& reason) {
                notifications->finished(grabNotificationsCancelled(), delivered, [&] {
                    captureFailed(reason.empty() ? "Camera grabbing stopped." : reason);
                });
            },
            [this, notifications](const std::string& reason) {
                notifications->frameFailure(grabNotificationsCancelled(), [&] { frameFailed(reason); });
            });
        if (!started.started)
            throw DeviceError(started.reason.empty() ? "Camera acquisition did not start." : started.reason);
        if (started.modeChanged)
            log(LogLevel::Info, "AcquisitionMode changed for "
                + std::string(mode == CaptureMode::Single ? "single" : "live") + ": "
                + started.previousMode + " -> " + started.currentMode + ".");
    }

    void stop() override
    {
        _stopping.store(true, std::memory_order_release);
        _cancelled.store(true, std::memory_order_release);
        if (_camera) _camera->stop();
        syncSingleAvailability();
        parametersChanged();
    }

    void beforeReading() override { syncSingleAvailability(); }

private:
    /** @brief Finds one node under the feature locks and turns SDK errors into DeviceError. */
    template <typename Work>
    void withNode(const std::string& name, Work&& work)
    {
        bool accessed = false;
        bool found = false;
        try {
            accessed = _camera->accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
                auto* node = map.GetNode(name.c_str());
                if (!node) return;
                found = true;
                work(node);
            });
        } catch (const DeviceError&) {
            throw;
        } catch (const std::bad_variant_access&) {
            throw DeviceError("The value type does not match the parameter.", DeviceErrorKind::InvalidValue);
        } catch (const Pylon::GenericException& exception) {
            throw DeviceError(exception.GetDescription());
        } catch (const std::exception& exception) {
            throw DeviceError(exception.what());
        }
        if (!accessed) throw DeviceError("Camera is disconnected.", DeviceErrorKind::Disconnected);
        if (!found) throw DeviceError("Parameter not found.", DeviceErrorKind::NotFound);
    }

    [[nodiscard]] ParameterState readParameter(const std::string& name)
    {
        ParameterState state;
        withNode(name, [&](GenApi::INode* node) {
            const bool available = GenApi::IsAvailable(node);
            state.readable = GenApi::IsReadable(node);
            state.writable = GenApi::IsWritable(node);
            if (!available) {
                state.unavailableReason = "The SDK reports this feature unavailable.";
                return;
            }
            const auto type = node->GetPrincipalInterfaceType();
            if (type == GenApi::intfICommand) return;
            if (type == GenApi::intfIInteger) {
                auto number = GenApi::CIntegerPtr(node);
                state.minimum = static_cast<std::int64_t>(number->GetMin());
                state.maximum = static_cast<std::int64_t>(number->GetMax());
                state.step = static_cast<std::int64_t>(number->GetInc());
            } else if (type == GenApi::intfIFloat) {
                auto number = GenApi::CFloatPtr(node);
                const double minimum = number->GetMin();
                const double maximum = number->GetMax();
                if (std::isfinite(minimum)) state.minimum = minimum;
                if (std::isfinite(maximum)) state.maximum = maximum;
                if (number->HasInc()) {
                    const double step = number->GetInc();
                    if (std::isfinite(step)) state.step = step;
                }
            } else if (type == GenApi::intfIEnumeration) {
                GenApi::NodeList_t entries;
                GenApi::CEnumerationPtr(node)->GetEntries(entries);
                for (auto* entry : entries)
                    if (GenApi::IsAvailable(entry))
                        state.choices.push_back(GenApi::CEnumEntryPtr(entry)->GetSymbolic().c_str());
            }
            state.value = CameraParameters::readValue(node);
        });
        return state;
    }

    void writeParameter(const std::string& name, const ParameterValue& value)
    {
        withNode(name, [&](GenApi::INode* node) {
            if (!GenApi::IsWritable(node))
                throw DeviceError("Parameter is not writable in the device's current state.",
                                  DeviceErrorKind::Unavailable);
            ParameterValue converted = value;
            if (node->GetPrincipalInterfaceType() == GenApi::intfIFloat) {
                double number = 0.0;
                if (const auto* real = std::get_if<double>(&value)) number = *real;
                else if (const auto* integer = std::get_if<std::int64_t>(&value)) number = static_cast<double>(*integer);
                else throw DeviceError("The value type does not match the parameter.",
                                       DeviceErrorKind::InvalidValue);
                if (!std::isfinite(number))
                    throw DeviceError("The value is not a finite number.", DeviceErrorKind::InvalidValue);
                converted = number;
            }
            // PTP switches the camera clock and with it the tick frequency.
            if (name == "GevIEEE1588" || name == "PtpEnable") _camera->forgetTimestampTickFrequency();
            CameraParameters::writeValue(node, converted);
        });
        if (name == "AcquisitionMode") {
            _camera->refreshAcquisitionCapabilities();
            syncSingleAvailability();
        }
        parametersChanged();
    }

    void runCommand(const std::string& name)
    {
        withNode(name, [&](GenApi::INode* node) {
            if (!GenApi::IsWritable(node))
                throw DeviceError("Command cannot be run in the device's current state.",
                                  DeviceErrorKind::Unavailable);
            GenApi::CCommandPtr(node)->Execute();
        });
        parametersChanged();
    }

    void registerCallbacks()
    {
        _grabCallbackId = _camera->registerGrabCallback(
            [this](const Pylon::CPylonImage& image, const std::size_t sequence, const CameraCaptureFacts& facts) {
                onGrab2D(image, sequence, facts);
            });
        _grab3DCallbackId = _camera->registerGrab3DCallback(
            [this](const Pylon::CPylonDataContainer& container, const std::size_t sequence,
                   const CameraCaptureFacts& facts) {
                onGrab3D(container, sequence, facts);
            });
        CameraFixedBufferHooks fixedHooks;
        fixedHooks.acquire = [this](const std::size_t payloadBytes, const std::size_t minimumBuffers,
                                    std::function<void(std::size_t)> releaseBuffer) -> std::vector<void*> {
            _fixedBuffers = frameBuffers(payloadBytes, minimumBuffers, std::move(releaseBuffer), 0U);
            std::vector<void*> addresses;
            addresses.reserve(_fixedBuffers.size());
            for (std::size_t i = 0; i < _fixedBuffers.size(); ++i) addresses.push_back(_fixedBuffers.data(i));
            return addresses;
        };
        fixedHooks.deliver = [this](const Pylon::CGrabResultPtr& result, const std::size_t bufferIndex,
                                    const std::size_t sequence, const CameraCaptureFacts& facts) -> bool {
            return onGrab2DFixed(result, bufferIndex, sequence, facts);
        };
        fixedHooks.releaseAll = [this] {
            _fixedBuffers = {};
        };
        _camera->setFixedBufferHooks(std::move(fixedHooks));
        // Node and removal callbacks run on pylon threads under pylon locks. Behind the
        // fence they only post (parameterChanged, runLater, deviceLost), never wait.
        _nodeCallbackId = _camera->registerNodeUpdatedCallback(
            [this, state = _state](const std::string& name) {
                const CallbackGuard guard(state);
                if (!guard) return;
                if (name == "Root") {
                    runLater([this] {
                        if (_closed.load(std::memory_order_acquire) || !_camera) return;
                        _camera->refreshAcquisitionCapabilities();
                        syncSingleAvailability();
                        parametersChanged();
                    });
                } else {
                    parameterChanged(name);
                }
            });
        _removedCallbackId = _camera->registerDeviceRemovedCallback(
            [this, state = _state](const std::string& name) {
                const CallbackGuard guard(state);
                if (!guard) return;
                deviceLost(name.empty() ? "The camera was removed."
                                        : "The camera " + name + " was removed.");
            });
    }

    void shutdownCamera()
    {
        _closed.store(true, std::memory_order_release);
        _cancelled.store(true, std::memory_order_release);
        if (!_camera) {
            _state->close();
            return;
        }
        // _camera stays valid until the grab thread has been joined and every callback
        // deregistered; grab callbacks still use it (scene profile) while they run.
        Camera* const camera = _camera;
        try {
            camera->stop();
        } catch (...) {
        }
        if (_grabCallbackId != 0) camera->deregisterGrabCallback(_grabCallbackId);
        if (_grab3DCallbackId != 0) camera->deregisterGrab3DCallback(_grab3DCallbackId);
        camera->setFixedBufferHooks({});
        _fixedBuffers = {};
        if (_nodeCallbackId != 0) camera->deregisterNodeUpdatedCallback(_nodeCallbackId);
        if (_removedCallbackId != 0) camera->deregisterDeviceRemovedCallback(_removedCallbackId);
        _state->close();
        try {
            camera->close();
        } catch (...) {
        }
        _system->removeCamera(camera);
        _camera = nullptr;
    }

    void syncSingleAvailability()
    {
        if (!_camera) return;
        const auto capabilities = _camera->acquisitionCapabilities();
        setCaptureUnavailable(CaptureMode::Single,
            capabilities.singleAvailable ? std::string() : capabilities.singleReason);
    }

    /** @brief Reports a frame that could not be filled. Refused memory is a dropped frame, not a failed one. */
    void reportLost(GraphicsFrameBuilder& builder, const std::string& reason)
    {
        if (_cancelled.load(std::memory_order_acquire)) return;
        const auto frame = builder.publish();
        if (frame || frame.error() == GraphicsFrameError::InvalidInput)
            frameFailed("Camera frame could not be assembled: " + reason + ".");
        else
            deliver(frame);
    }

    void logImageRejection(const PylonImageRejection& evidence)
    {
        if (evidence.reason == PylonImageRejection::Reason::StorageRefused) return; // deliver() reports it.
        log(LogLevel::Warning,
            "Camera image frame anomaly: " + std::string(imageReasonText(evidence.reason)) + ".");
    }

    void logRangeRejection(const PylonRangeRejection& evidence)
    {
        if (evidence.reason == PylonRangeRejection::Reason::StorageRefused) return; // deliver() reports it.
        log(LogLevel::Warning,
            "Camera range frame anomaly: " + std::string(rangeReasonText(evidence.reason)) + ".");
    }

    bool onGrab2DFixed(const Pylon::CGrabResultPtr& result, const std::size_t bufferIndex,
                       const std::size_t sequence, const CameraCaptureFacts& facts)
    {
        if (_cancelled.load(std::memory_order_acquire) || !_fixedBuffers) return false;
        try {
            GraphicsFrameBuilder builder = frameBuilder(_fixedBuffers, bufferIndex);
            const PylonScene3DProfile profile = _camera ? _camera->scene3DProfile() : PylonScene3DProfile{};
            const bool isMultiPart = profile.family != PylonScene3DProfile::DeviceFamily::Image2D;
            bool added = false;
            if (isMultiPart) {
                const auto container = result->GetDataContainer();
                std::optional<PylonImageRejection> imageRejection;
                std::optional<PylonRangeRejection> rangeRejection;
                PylonFrameAnomalies anomalies;
                added = _adapter.convertGraphicsFrameToBuilder(
                    container, profile, builder, facts, sequence,
                    &imageRejection, &rangeRejection, &_cancelled, &anomalies);
                if (imageRejection) logImageRejection(*imageRejection);
                if (anomalies.count > 0) {
                    for (std::size_t i = 0; i < anomalies.count; ++i) logRangeRejection(anomalies.entries[i]);
                    for (std::size_t reason = 0; reason < anomalies.overflowByReason.size(); ++reason) {
                        if (anomalies.overflowByReason[reason] == 0) continue;
                        PylonRangeRejection evidence;
                        evidence.reason = static_cast<PylonRangeRejection::Reason>(reason);
                        logRangeRejection(evidence);
                    }
                } else if (rangeRejection) {
                    logRangeRejection(*rangeRejection);
                }
                if (!added) {
                    const PylonRangeRejection* evidence =
                        anomalies.count > 0 ? &anomalies.entries[0]
                        : rangeRejection ? &*rangeRejection : nullptr;
                    reportLost(builder, evidence ? rangeReasonText(evidence->reason)
                                                 : "no range or image was produced");
                    return false;
                }
            } else {
                std::optional<PylonImageRejection> rejection;
                added = _adapter.addDirectImageToBuilder(
                    result, builder, facts, sequence, &rejection, &_cancelled);
                if (!added) {
                    // Converted, packed, or non-direct 2D layout: use the same fixed-buffer
                    // builder so GraphicsEngine owns fallback placement, with original and
                    // independently interpreted samples; deliver() still returns bufferIndex.
                    Pylon::CPylonImage image;
                    image.AttachGrabResultBuffer(result);
                    added = _adapter.convertGraphicsImageToBuilder(
                        image, builder, facts, sequence, &rejection, &_cancelled);
                    if (rejection) logImageRejection(*rejection);
                    if (!added) {
                        reportLost(builder, rejection ? imageReasonText(rejection->reason) : "no image was produced");
                        return false;
                    }
                }
            }
            auto built = builder.publish();
            if (built) {
                (void)deliver(built, 0U);
                // deliver() guarantees reuse(bufferIndex) fires exactly once for every valid fixed frame.
                return true;
            }
            (void)deliver(built, 0U);
            return false;
        } catch (const std::exception& exception) {
            if (_cancelled.load(std::memory_order_acquire)) return false;
            frameFailed(std::string("Camera frame delivery failed: ") + exception.what());
            return false;
        } catch (...) {
            if (_cancelled.load(std::memory_order_acquire)) return false;
            frameFailed("Camera frame delivery failed with an unknown exception.");
            return false;
        }
    }

    void onGrab2D(const Pylon::CPylonImage& image, const std::size_t sequence, const CameraCaptureFacts& facts)
    {
        if (_cancelled.load(std::memory_order_acquire)) return;
        try {
            GraphicsFrameBuilder builder = frameBuilder();
            std::optional<PylonImageRejection> rejection;
            const bool added = _adapter.convertGraphicsImageToBuilder(
                image, builder, facts, sequence, &rejection, &_cancelled);
            if (rejection) logImageRejection(*rejection);
            if (!added) {
                reportLost(builder, rejection ? imageReasonText(rejection->reason) : "no image was produced");
                return;
            }
            deliver(builder.publish());
        } catch (const std::exception& exception) {
            if (_cancelled.load(std::memory_order_acquire)) return;
            frameFailed(std::string("Camera frame conversion failed: ") + exception.what());
        } catch (...) {
            if (_cancelled.load(std::memory_order_acquire)) return;
            frameFailed("Camera frame conversion failed with an unknown exception.");
        }
    }

    void onGrab3D(const Pylon::CPylonDataContainer& container, const std::size_t sequence,
                  const CameraCaptureFacts& facts)
    {
        if (_cancelled.load(std::memory_order_acquire)) return;
        try {
            const PylonScene3DProfile profile = _camera->scene3DProfile();
            GraphicsFrameBuilder builder = frameBuilder();
            std::optional<PylonImageRejection> imageRejection;
            std::optional<PylonRangeRejection> rangeRejection;
            PylonFrameAnomalies anomalies;
            const bool added = _adapter.convertGraphicsFrameToBuilder(
                container, profile, builder, facts, sequence,
                &imageRejection, &rangeRejection, &_cancelled, &anomalies);
            if (imageRejection) logImageRejection(*imageRejection);
            if (anomalies.count > 0) {
                for (std::size_t i = 0; i < anomalies.count; ++i) logRangeRejection(anomalies.entries[i]);
                for (std::size_t reason = 0; reason < anomalies.overflowByReason.size(); ++reason) {
                    if (anomalies.overflowByReason[reason] == 0) continue;
                    PylonRangeRejection evidence;
                    evidence.reason = static_cast<PylonRangeRejection::Reason>(reason);
                    logRangeRejection(evidence);
                }
            } else if (rangeRejection) {
                logRangeRejection(*rangeRejection);
            }
            if (!added) {
                const PylonRangeRejection* evidence =
                    anomalies.count > 0 ? &anomalies.entries[0]
                    : rangeRejection ? &*rangeRejection : nullptr;
                reportLost(builder, evidence ? rangeReasonText(evidence->reason) : "no range or image was produced");
                return;
            }
            deliver(builder.publish());
        } catch (const std::exception& exception) {
            if (_cancelled.load(std::memory_order_acquire)) return;
            frameFailed(std::string("Camera frame conversion failed: ") + exception.what());
        } catch (...) {
            if (_cancelled.load(std::memory_order_acquire)) return;
            frameFailed("Camera frame conversion failed with an unknown exception.");
        }
    }

    bool grabNotificationsCancelled() const noexcept
    {
        return _closed.load(std::memory_order_acquire) || _stopping.load(std::memory_order_acquire)
            || _cancelled.load(std::memory_order_acquire);
    }

    std::shared_ptr<CameraSystem> _system;
    Pylon::CDeviceInfo _info;
    std::shared_ptr<CallbackState> _state;
    Camera* _camera = nullptr;
    Camera::CallbackId _grabCallbackId = 0;
    Camera::CallbackId _grab3DCallbackId = 0;
    Camera::CallbackId _nodeCallbackId = 0;
    Camera::CallbackId _removedCallbackId = 0;
    PylonGraphicsFrameAdapter _adapter;
    FrameBuffers _fixedBuffers;
    std::atomic<bool> _closed{false};
    std::atomic<bool> _stopping{false};
    std::atomic<bool> _cancelled{false};
};

class BaslerPlugin final : public DevicePlugin
{
public:
    BaslerPlugin()
    {
        CameraSystem::setLog([this](const std::string& message, const bool warning) {
            log(warning ? LogLevel::Warning : LogLevel::Info, message);
        });
    }
    ~BaslerPlugin() override { CameraSystem::setLog({}); }

    std::vector<DeviceInfo> findDevices() override
    {
        const auto system = ensureSystem();
        (void)system;
        const bool firstSearch = _firstSearch.load(std::memory_order_acquire);
        const auto deadline = std::chrono::steady_clock::now()
            + (firstSearch ? std::chrono::seconds(10) : std::chrono::milliseconds(0));
        Pylon::DeviceInfoList_t found;
        for (;;) {
            found.clear();
            try {
                Pylon::CTlFactory::GetInstance().EnumerateDevices(found);
            } catch (const Pylon::GenericException& exception) {
                throw DeviceError(exception.GetDescription());
            }
            if (!found.empty() || searchCancelled()) break;
            if (!firstSearch || std::chrono::steady_clock::now() >= deadline) break;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
        std::vector<DeviceInfo> devices;
        devices.reserve(found.size());
        std::vector<std::string> duplicateIds;
        {
            std::lock_guard<std::mutex> lock(_mutex);
            std::set<std::string> seenIds;
            for (const auto& info : found) {
                const auto fields = CameraDeviceIdentity::fieldsOf(info);
                const std::string id = CameraDeviceIdentity::deviceIdFor(fields);
                // The first device owns an id, matching the host's duplicate-id rule,
                // so a later duplicate cannot redirect createDevice() through _found.
                if (!seenIds.insert(id).second) {
                    duplicateIds.push_back(id);
                    continue;
                }
                DeviceInfo device;
                device.id = id;
                device.name = fields.friendlyName.empty() ? fields.modelName : fields.friendlyName;
                if (!fields.serialNumber.empty())
                    device.details.push_back({"Serial number", fields.serialNumber});
                if (!fields.modelName.empty())
                    device.details.push_back({"Model", fields.modelName});
                device.exclusiveKey = fields.serialNumber.empty()
                    ? std::string()
                    : cameraKey(fields.serialNumber);
                _found[device.id] = info;
                devices.push_back(std::move(device));
            }
        }
        for (const auto& id : duplicateIds)
            log(LogLevel::Warning, "A second camera with the id \"" + id + "\" was ignored.");
        if (devices.empty() && !searchCancelled())
            log(LogLevel::Warning, CameraSystem::emptyDiscoveryMessage());
        _firstSearch.store(false, std::memory_order_release);
        return devices;
    }

    std::unique_ptr<Device> createDevice(const DeviceInfo& info) override
    {
        const auto system = ensureSystem();
        std::lock_guard<std::mutex> lock(_mutex);
        const auto found = _found.find(info.id);
        if (found == _found.end())
            throw DeviceError("The camera is no longer in the search results.", DeviceErrorKind::NotFound);
        return std::make_unique<BaslerDevice>(system, found->second);
    }

private:
    [[nodiscard]] std::shared_ptr<CameraSystem> ensureSystem()
    {
        std::lock_guard<std::mutex> lock(_mutex);
        if (!_system) _system = std::make_shared<CameraSystem>();
        return _system;
    }

    std::mutex _mutex;
    // Declared before _found so the copied enumeration identities are released
    // while pylon is still initialized.
    std::shared_ptr<CameraSystem> _system;
    std::map<std::string, Pylon::CDeviceInfo> _found;
    std::atomic<bool> _firstSearch{true};
};

} // namespace

PLAYGROUND_DEVICE_PLUGIN(BaslerPlugin)
