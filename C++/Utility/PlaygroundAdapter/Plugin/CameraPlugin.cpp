#include <Playground/DevicePlugin.h>

#if defined(_WIN32)
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include "Camera.h"
#include "CameraParameters.h"
#include "CameraSystem.h"
#include "PylonAssemblyRejection.h"
#include "PylonGraphicsFrameAdapter.h"

#include <pylon/PylonIncludes.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(__APPLE__) || defined(__linux__)
#include <dlfcn.h>
#endif

namespace {

using namespace playground;

/** @brief One-after-another fence for callbacks copied by pylon dispatch. */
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

    std::mutex posterMutex;
    std::function<void(const std::string&)> parameterPoster;
    std::function<void(const std::string&)> removalPoster;
    std::shared_ptr<const std::set<std::string>> declaredNames;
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

[[nodiscard]] std::string deviceIdFor(const Pylon::CDeviceInfo& info)
{
    const std::string serial = info.GetSerialNumber().c_str();
    const std::string model = info.GetModelName().c_str();
    if (!serial.empty()) return model.empty() ? serial : model + " #" + serial;
    return info.GetFullName().c_str();
}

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

[[nodiscard]] std::string moduleDirectory()
{
#if defined(_WIN32)
    HMODULE module = nullptr;
    if (!GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS,
            reinterpret_cast<LPCSTR>(&moduleDirectory), &module))
        return {};
    char buffer[MAX_PATH] = {};
    const DWORD count = GetModuleFileNameA(module, buffer, sizeof(buffer));
    if (count == 0 || count >= sizeof(buffer)) return {};
    const std::string path(buffer, count);
    const auto separator = path.find_last_of("\\/");
    return separator == std::string::npos ? std::string() : path.substr(0, separator);
#elif defined(__APPLE__) || defined(__linux__)
    Dl_info info{};
    if (!dladdr(reinterpret_cast<void*>(&moduleDirectory), &info) || !info.dli_fname) return {};
    const std::string path = info.dli_fname;
    const auto separator = path.find_last_of('/');
    return separator == std::string::npos ? std::string() : path.substr(0, separator);
#else
    return {};
#endif
}

/** @brief Points the GenTL producer search at the runtime payload staged with this plugin. */
void appendGenTlSearchPath()
{
    const std::string base = moduleDirectory();
    if (base.empty()) return;
    const char* separator =
#if defined(_WIN32)
        ";";
#else
        ":";
#endif
    std::string value;
    if (const char* current = std::getenv("GENICAM_GENTL64_PATH")) value = current;
    for (const std::string& relative :
         {std::string("runtime"), std::string("runtime/pylon-runtime"),
          std::string("runtime/stereo-mini"), std::string("runtime/pylon-runtime/stereo-mini")}) {
        const std::string candidate = base + "/" + relative;
        std::error_code error;
        if (!std::filesystem::is_directory(candidate, error)) continue;
        if (value.find(candidate) != std::string::npos) continue;
        if (!value.empty()) value += separator;
        value += candidate;
    }
    if (value.empty()) return;
#if defined(_WIN32)
    _putenv_s("GENICAM_GENTL64_PATH", value.c_str());
#else
    setenv("GENICAM_GENTL64_PATH", value.c_str(), 1);
#endif
}

[[nodiscard]] ParameterLevel levelOf(const std::string& level)
{
    if (level == "Advanced") return ParameterLevel::Advanced;
    if (level == "Expert") return ParameterLevel::Expert;
    if (level == "Hidden") return ParameterLevel::Hidden;
    return ParameterLevel::Basic;
}

[[nodiscard]] ParameterType typeOf(const CameraParameters::Kind kind)
{
    switch (kind) {
    case CameraParameters::Kind::Integer: return ParameterType::Integer;
    case CameraParameters::Kind::Real: return ParameterType::Real;
    case CameraParameters::Kind::Boolean: return ParameterType::Boolean;
    case CameraParameters::Kind::Choice: return ParameterType::Choice;
    default: return ParameterType::Text;
    }
}

[[nodiscard]] ParameterEditor editorOf(const CameraParameters::Editor editor)
{
    switch (editor) {
    case CameraParameters::Editor::Slider: return ParameterEditor::Slider;
    case CameraParameters::Editor::Text: return ParameterEditor::Text;
    default: return ParameterEditor::Automatic;
    }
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
        registerCallbacks();
        std::string error;
        if (!_camera->open(_info, &error))
            throw DeviceError(error.empty() ? "The camera could not be opened." : error);
        try {
            std::set<std::string> declared;
            const bool accessed = _camera->accessFeatures(
                [&](GenApi::INodeMap& map, std::uint64_t) {
                    GenApi::NodeList_t nodes;
                    map.GetNodes(nodes);
                    for (auto* node : nodes) {
                        const auto description = CameraParameters::describe(node);
                        if (!description) continue;
                        declared.insert(description->name);
                        Parameter parameter;
                        parameter.name = description->name;
                        parameter.type = typeOf(description->kind);
                        parameter.displayName = description->displayName;
                        parameter.description = description->description;
                        parameter.unit = description->unit;
                        parameter.group = description->group;
                        parameter.level = levelOf(description->level);
                        parameter.editor = editorOf(description->editor);
                        parameter.selectors = description->selectors;
                        parameter.shared = description->shared;
                        const std::string name = description->name;
                        if (description->kind == CameraParameters::Kind::Command) {
                            addCommand(parameter, [this, name] { runCommand(name); },
                                [this, name] { return readParameter(name); });
                        } else {
                            addParameter(parameter, [this, name] { return readParameter(name); },
                                [this, name](const ParameterValue& value) { writeParameter(name, value); });
                        }
                    }
                });
            if (!accessed) throw DeviceError("Camera is disconnected.", DeviceErrorKind::Disconnected);
            {
                std::lock_guard<std::mutex> lock(_state->posterMutex);
                _state->declaredNames = std::make_shared<const std::set<std::string>>(std::move(declared));
                _state->parameterPoster = [this](const std::string& name) {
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
                };
            }
        } catch (const Pylon::GenericException& exception) {
            throw DeviceError(exception.GetDescription());
        } catch (const DeviceError&) {
            throw;
        } catch (const std::exception& exception) {
            throw DeviceError(exception.what());
        }
        // The removal poster needs this device; install it after the parameter poster.
        {
            std::lock_guard<std::mutex> lock(_state->posterMutex);
            _state->removalPoster = [this](const std::string& name) {
                deviceLost(name.empty() ? "The camera was removed."
                                        : "The camera " + name + " was removed.");
            };
        }
        syncSingleAvailability();
        showCounters();
        runLater([this] { pollCounters(); }, std::chrono::seconds(1));
    }

    void close() override { shutdownCamera(); }

    void start(CaptureMode mode) override
    {
        _stopping.store(false, std::memory_order_release);
        _cancelled.store(false, std::memory_order_release);
        _finishedHandled.store(false, std::memory_order_release);
        _mode.store(mode == CaptureMode::Single ? 1 : 0, std::memory_order_release);
        const auto started = _camera->startAcquisition(
            mode == CaptureMode::Single ? CameraAcquisitionAction::Single : CameraAcquisitionAction::Live,
            [this](const std::size_t delivered, const bool stoppedByRequest, const std::string& reason) {
                onGrabFinished(delivered, stoppedByRequest, reason);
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
        _nodeCallbackId = _camera->registerNodeUpdatedCallback(
            [state = _state](const std::string& name) {
                const CallbackGuard guard(state);
                if (!guard) return;
                std::function<void(const std::string&)> poster;
                std::shared_ptr<const std::set<std::string>> declared;
                {
                    std::lock_guard<std::mutex> lock(state->posterMutex);
                    poster = state->parameterPoster;
                    declared = state->declaredNames;
                }
                if (!poster) return;
                if (name != "Root" && declared && !declared->count(name)) return;
                poster(name);
            });
        _removedCallbackId = _camera->registerDeviceRemovedCallback(
            [state = _state](const std::string& name) {
                const CallbackGuard guard(state);
                if (!guard) return;
                std::function<void(const std::string&)> poster;
                {
                    std::lock_guard<std::mutex> lock(state->posterMutex);
                    poster = state->removalPoster;
                }
                if (poster) poster(name);
            });
    }

    void shutdownCamera()
    {
        _closed.store(true, std::memory_order_release);
        _cancelled.store(true, std::memory_order_release);
        Camera* camera = _camera;
        _camera = nullptr;
        if (!camera) {
            _state->close();
            return;
        }
        try {
            camera->stop();
        } catch (...) {
        }
        if (_grabCallbackId != 0) camera->deregisterGrabCallback(_grabCallbackId);
        if (_grab3DCallbackId != 0) camera->deregisterGrab3DCallback(_grab3DCallbackId);
        if (_nodeCallbackId != 0) camera->deregisterNodeUpdatedCallback(_nodeCallbackId);
        if (_removedCallbackId != 0) camera->deregisterDeviceRemovedCallback(_removedCallbackId);
        _state->close();
        {
            std::lock_guard<std::mutex> lock(_state->posterMutex);
            _state->parameterPoster = {};
            _state->removalPoster = {};
        }
        try {
            camera->close();
        } catch (...) {
        }
        _system->removeCamera(camera);
    }

    void syncSingleAvailability()
    {
        if (!_camera) return;
        const auto capabilities = _camera->acquisitionCapabilities();
        setCaptureUnavailable(CaptureMode::Single,
            capabilities.singleAvailable ? std::string() : capabilities.singleReason);
    }

    void showCounters()
    {
        if (!_camera) return;
        const auto diagnostics = _camera->runtimeDiagnostics();
        setStatus({"grabbing", "Grabbing", diagnostics.grabbing});
        setStatus({"frames-delivered", "Frames delivered",
            static_cast<std::int64_t>(diagnostics.delivered)});
        setStatus({"frames-failed", "Frames failed",
            static_cast<std::int64_t>(diagnostics.failed)});
    }

    void pollCounters()
    {
        if (_closed.load(std::memory_order_acquire)) return;
        showCounters();
        runLater([this] { pollCounters(); }, std::chrono::seconds(1));
    }

    [[nodiscard]] ParameterState readParameter(const std::string& name)
    {
        ParameterState state;
        bool accessed = false;
        std::string failure;
        DeviceErrorKind kind = DeviceErrorKind::Failed;
        _camera->accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
            accessed = true;
            auto* node = map.GetNode(name.c_str());
            if (!node) {
                failure = "Parameter not found.";
                kind = DeviceErrorKind::NotFound;
                return;
            }
            const bool available = GenApi::IsAvailable(node);
            state.readable = GenApi::IsReadable(node);
            state.writable = GenApi::IsWritable(node);
            if (!available) {
                state.unavailableReason = "The SDK reports this feature unavailable.";
                return;
            }
            try {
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
            } catch (const Pylon::GenericException& exception) {
                failure = exception.GetDescription();
            } catch (const std::exception& exception) {
                failure = exception.what();
            }
        });
        if (!accessed) throw DeviceError("Camera is disconnected.", DeviceErrorKind::Disconnected);
        if (!failure.empty()) throw DeviceError(failure, kind);
        return state;
    }

    void writeParameter(const std::string& name, const ParameterValue& value)
    {
        bool accessed = false;
        bool applied = false;
        std::string failure;
        DeviceErrorKind kind = DeviceErrorKind::Failed;
        _camera->accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
            accessed = true;
            auto* node = map.GetNode(name.c_str());
            if (!node) {
                failure = "Parameter not found.";
                kind = DeviceErrorKind::NotFound;
                return;
            }
            if (!GenApi::IsWritable(node)) {
                failure = "Parameter is not writable in the device's current state.";
                kind = DeviceErrorKind::Unavailable;
                return;
            }
            try {
                CameraParameters::Value converted;
                if (node->GetPrincipalInterfaceType() == GenApi::intfIFloat) {
                    double number = 0.0;
                    if (const auto* real = std::get_if<double>(&value)) number = *real;
                    else if (const auto* integer = std::get_if<std::int64_t>(&value)) number = static_cast<double>(*integer);
                    else {
                        failure = "The value type does not match the parameter.";
                        kind = DeviceErrorKind::InvalidValue;
                        return;
                    }
                    if (!std::isfinite(number)) {
                        failure = "The value is not a finite number.";
                        kind = DeviceErrorKind::InvalidValue;
                        return;
                    }
                    converted = number;
                } else {
                    converted = value;
                }
                CameraParameters::writeValue(node, converted);
                applied = true;
            } catch (const std::bad_variant_access&) {
                failure = "The value type does not match the parameter.";
                kind = DeviceErrorKind::InvalidValue;
            } catch (const Pylon::GenericException& exception) {
                failure = exception.GetDescription();
            } catch (const std::exception& exception) {
                failure = exception.what();
            }
        });
        if (!accessed) throw DeviceError("Camera is disconnected.", DeviceErrorKind::Disconnected);
        if (!failure.empty()) throw DeviceError(failure, kind);
        if (!applied) return;
        if (name == "AcquisitionMode") {
            _camera->refreshAcquisitionCapabilities();
            syncSingleAvailability();
        }
        parametersChanged();
    }

    void runCommand(const std::string& name)
    {
        bool accessed = false;
        bool applied = false;
        std::string failure;
        DeviceErrorKind kind = DeviceErrorKind::Failed;
        _camera->accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
            accessed = true;
            auto* node = map.GetNode(name.c_str());
            if (!node) {
                failure = "Parameter not found.";
                kind = DeviceErrorKind::NotFound;
                return;
            }
            if (!GenApi::IsWritable(node)) {
                failure = "Command cannot be run in the device's current state.";
                kind = DeviceErrorKind::Unavailable;
                return;
            }
            try {
                GenApi::CCommandPtr(node)->Execute();
                applied = true;
            } catch (const Pylon::GenericException& exception) {
                failure = exception.GetDescription();
            } catch (const std::exception& exception) {
                failure = exception.what();
            }
        });
        if (!accessed) throw DeviceError("Camera is disconnected.", DeviceErrorKind::Disconnected);
        if (!failure.empty()) throw DeviceError(failure, kind);
        if (applied) parametersChanged();
    }

    void logImageRejection(const PylonImageRejection& evidence)
    {
        log(LogLevel::Warning,
            "Camera image frame anomaly: " + std::string(imageReasonText(evidence.reason)) + ".");
    }

    void logRangeRejection(const PylonRangeRejection& evidence)
    {
        log(LogLevel::Warning,
            "Camera range frame anomaly: " + std::string(rangeReasonText(evidence.reason)) + ".");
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
                if (!_cancelled.load(std::memory_order_acquire))
                    frameFailed("Camera frame could not be assembled: "
                        + std::string(rejection ? imageReasonText(rejection->reason) : "no image was produced") + ".");
                return;
            }
            deliver(builder.publish());
        } catch (const std::exception& exception) {
            if (_cancelled.load(std::memory_order_acquire)) return;
            log(LogLevel::Warning, std::string("Camera frame conversion failed: ") + exception.what());
            frameFailed(std::string("Camera frame conversion failed: ") + exception.what());
        } catch (...) {
            if (_cancelled.load(std::memory_order_acquire)) return;
            log(LogLevel::Warning, "Camera frame conversion failed with an unknown exception.");
            frameFailed("Camera frame conversion failed with an unknown exception.");
        }
    }

    void onGrab3D(const Pylon::CPylonDataContainer& container, const std::size_t sequence,
                  const CameraCaptureFacts& facts)
    {
        if (_cancelled.load(std::memory_order_acquire)) return;
        try {
            GraphicsFrameBuilder builder = frameBuilder();
            std::optional<PylonImageRejection> imageRejection;
            std::optional<PylonRangeRejection> rangeRejection;
            PylonFrameAnomalies anomalies;
            const bool added = _adapter.convertGraphicsFrameToBuilder(
                container, {}, _camera->scene3DProfile(), builder, facts, sequence,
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
                if (!_cancelled.load(std::memory_order_acquire)) {
                    const PylonRangeRejection* evidence =
                        anomalies.count > 0 ? &anomalies.entries[0]
                        : rangeRejection ? &*rangeRejection : nullptr;
                    frameFailed("Camera frame could not be assembled: "
                        + std::string(evidence ? rangeReasonText(evidence->reason) : "no range or image was produced") + ".");
                }
                return;
            }
            deliver(builder.publish());
        } catch (const std::exception& exception) {
            if (_cancelled.load(std::memory_order_acquire)) return;
            log(LogLevel::Warning, std::string("Camera frame conversion failed: ") + exception.what());
            frameFailed(std::string("Camera frame conversion failed: ") + exception.what());
        } catch (...) {
            if (_cancelled.load(std::memory_order_acquire)) return;
            log(LogLevel::Warning, "Camera frame conversion failed with an unknown exception.");
            frameFailed("Camera frame conversion failed with an unknown exception.");
        }
    }

    void onGrabFinished(const std::size_t delivered, const bool, const std::string& reason)
    {
        if (_closed.load(std::memory_order_acquire) || _stopping.load(std::memory_order_acquire)) return;
        if (_mode.load(std::memory_order_acquire) == 1 && delivered > 0) return;
        if (_finishedHandled.exchange(true, std::memory_order_acq_rel)) return;
        captureFailed(reason.empty() ? "Camera grabbing stopped." : reason);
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
    std::atomic<bool> _closed{false};
    std::atomic<bool> _stopping{false};
    std::atomic<bool> _cancelled{false};
    std::atomic<bool> _finishedHandled{false};
    std::atomic<int> _mode{0};
};

class BaslerPlugin final : public DevicePlugin
{
public:
    BaslerPlugin() { appendGenTlSearchPath(); }

    std::vector<DeviceInfo> findDevices() override
    {
        const auto system = ensureSystem();
        const bool firstSearch = _firstSearch.load(std::memory_order_acquire);
        const auto deadline = std::chrono::steady_clock::now()
            + (firstSearch ? std::chrono::seconds(60) : std::chrono::milliseconds(0));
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
        {
            std::lock_guard<std::mutex> lock(_mutex);
            for (const auto& info : found) {
                DeviceInfo device;
                device.id = deviceIdFor(info);
                const std::string friendly = info.GetFriendlyName().c_str();
                const std::string model = info.GetModelName().c_str();
                const std::string serial = info.GetSerialNumber().c_str();
                device.name = friendly.empty() ? model : friendly;
                if (!serial.empty()) device.details.push_back({"Serial number", serial});
                if (!model.empty()) device.details.push_back({"Model", model});
                device.exclusiveKey = serial.empty() ? std::string() : cameraKey(serial);
                _found[device.id] = info;
                devices.push_back(std::move(device));
            }
        }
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
