#ifdef NDEBUG
#undef NDEBUG
#endif
#include "CameraSystem.h"
#include "PylonGraphicsFrameAdapter.h"

#include <pylon/PylonIncludes.h>

#include <algorithm>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// StopGrabbing() hides a stop that the camera refused and reports a normal one. The next start is
// where the refusal shows, because pylon first stops the camera again. These tests pin that the
// start tells the reason of pylon and that the same connection captures again once the camera
// stops: a refused StartGrabbing() leaves the parameters locked, AcquisitionMode among them.
// A returned failed result is different again: the image is delivered with the samples that
// arrived, the result counts as failed and its reason is logged. The emulator forces
// such results with ForceFailedBufferCount/ForceFailedBuffer. Live runs software-triggered below,
// one trigger at a time, so pylon returns exactly one result per trigger and the counts are exact
// instead of depending on LatestImageOnly skipping results in free-running Live.

namespace {

/// CTest reports this result as skipped (SKIP_RETURN_CODE), never as passed.
constexpr int kSkipped = 77;

std::atomic<bool> refuseStop{false};

void onAcquisitionStop(GenApi::INode*)
{
    if (refuseStop.load()) throw RUNTIME_EXCEPTION("The camera refused to stop.");
}

void captureLive(Camera& camera)
{
    const auto started = camera.startAcquisition(CameraAcquisitionAction::Live);
    if (!started.started) std::fprintf(stderr, "Live did not start: %s\n", started.reason.c_str());
    assert(started.started);
    // The CTest timeout ends a run in which no frame arrives.
    while (camera.runtimeDiagnostics().delivered < 2)
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
}

void setEnumFeature(Camera& camera, const char* name, const char* value)
{
    bool applied = false;
    const bool accessed = camera.accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
        auto* node = map.GetNode(name);
        if (!node || !GenApi::IsAvailable(node) || !GenApi::IsWritable(node)) return;
        GenApi::CEnumerationPtr(node)->FromString(GenICam::gcstring(value));
        applied = true;
    });
    assert(accessed && applied);
}

void executeCommandFeature(Camera& camera, const char* name)
{
    bool applied = false;
    const bool accessed = camera.accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
        auto* node = map.GetNode(name);
        if (!node || !GenApi::IsAvailable(node) || !GenApi::IsWritable(node)) return;
        GenApi::CCommandPtr(node)->Execute();
        applied = true;
    });
    assert(accessed && applied);
}

/// Sends one software trigger. The start returns before the camera waits for a trigger, and a
/// trigger that comes earlier is lost, so the camera is asked first.
void sendSoftwareTrigger(Camera& camera)
{
    setEnumFeature(camera, "AcquisitionStatusSelector", "FrameTriggerWait");
    // The CTest timeout ends a run in which the camera never waits for a trigger.
    for (bool waiting = false; !waiting;) {
        const bool accessed = camera.accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
            waiting = GenApi::CBooleanPtr(map.GetNode("AcquisitionStatus"))->GetValue();
        });
        assert(accessed);
        if (!waiting) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    executeCommandFeature(camera, "TriggerSoftware");
}

/// An incomplete image keeps its size and its received samples. The others have no value, not even zero.
void checkIncompleteFrame(GraphicsFrameBuilder& builder, const CameraCaptureFacts& facts,
                          const std::uint8_t* const buffer)
{
    assert(facts.incomplete && facts.incomplete->receivedBytes && facts.incomplete->expectedBytes);
    const auto received = facts.incomplete->receivedBytes;
    const auto whole = *facts.incomplete->expectedBytes;
    assert(received < whole);

    const auto frame = builder.publish();
    assert(frame && frame.value().images().size() == 1U);
    const auto& image = frame.value().images().front();
    const auto width = static_cast<std::uint64_t>(image.payload.width);
    assert(width * static_cast<std::uint64_t>(image.payload.height) == whole); // Mono8
    assert(frame.value().sourceComponents().front().payload.partBytes.front().size() == received);

    const auto& attributes = image.descriptor.capture.attributes;
    const auto* const mark = attributes.find("incomplete");
    const auto* const arrived = attributes.find("receivedBytes");
    const auto* const expected = attributes.find("expectedBytes");
    assert(mark && mark->type == GraphicsAttributeType::Boolean && mark->integer == 1);
    assert(arrived && arrived->integer == static_cast<std::int64_t>(received));
    assert(expected && expected->integer == static_cast<std::int64_t>(whole));

    const auto reader = frame.value().read(image.payload.channels.front());
    assert(reader);
    const auto sample = [&](const std::uint64_t index) {
        return reader.value(static_cast<int>(index % width), static_cast<int>(index / width));
    };
    for (const std::uint64_t index : {std::uint64_t{0}, received - 1U}) {
        const auto value = sample(index);
        assert(value && *value == static_cast<double>(buffer[index]));
    }
    assert(!sample(received) && !sample(whole - 1U));
}

/// Arms the next @p count returned buffers to fail, before any grabbing starts.
void forceFailedBuffers(Camera& camera, const std::int64_t count)
{
    bool applied = false;
    const bool accessed = camera.accessFeatures([&](GenApi::INodeMap& map, std::uint64_t) {
        auto* countNode = map.GetNode("ForceFailedBufferCount");
        auto* commandNode = map.GetNode("ForceFailedBuffer");
        if (!countNode || !commandNode || !GenApi::IsAvailable(countNode) || !GenApi::IsAvailable(commandNode)
            || !GenApi::IsWritable(countNode) || !GenApi::IsWritable(commandNode))
            return;
        GenApi::CIntegerPtr(countNode)->SetValue(count);
        GenApi::CCommandPtr(commandNode)->Execute();
        applied = true;
    });
    assert(accessed && applied);
}

} // namespace

int main()
{
    CameraSystem system;
    Pylon::DeviceInfoList_t devices;
    Pylon::DeviceInfoList_t filter;
    Pylon::CDeviceInfo emulator;
    emulator.SetDeviceClass("BaslerCamEmu");
    filter.push_back(emulator);
    Pylon::CTlFactory::GetInstance().EnumerateDevices(devices, filter);
    if (devices.empty()) {
        std::printf("Camera acquisition start test skipped: no pylon camera emulator found.\n");
        return kSkipped;
    }

    std::mutex logMutex;
    std::vector<std::string> warnings;
    CameraSystem::setLog([&](const std::string& message, const bool warning) {
        std::lock_guard<std::mutex> lock(logMutex);
        if (warning) warnings.push_back(message);
    });

    Camera camera(&system);
    CameraCaptureFacts captured;
    camera.registerGrabCallback([&](const Pylon::CPylonImage&, std::size_t, const CameraCaptureFacts& facts) {
        std::lock_guard<std::mutex> lock(logMutex);
        captured = facts;
    });
    std::string error;
    if (!camera.open(devices.front(), &error)) {
        std::fprintf(stderr, "The pylon camera emulator did not open: %s\n", error.c_str());
        return 1;
    }
    const auto callback = GenApi::Register(camera.getNodeMap().GetNode("AcquisitionStop"),
        &onAcquisitionStop, GenApi::cbPostInsideLock);

    captureLive(camera);
    {
        // The emulator has no chunks and no timestamps: it is named, and nothing else is claimed.
        std::lock_guard<std::mutex> lock(logMutex);
        assert(captured.camera.vendor == "Basler" && !captured.camera.model.empty());
        assert(captured.camera.serialNumber == std::string(devices.front().GetSerialNumber().c_str()));
        assert(!captured.exposureTimeUs && !captured.timestampTicks && captured.ticksPerSecond == 0U);
    }
    refuseStop.store(true);
    camera.stop();

    const auto refused = camera.startAcquisition(CameraAcquisitionAction::Live);
    assert(!refused.started);
    assert(refused.reason.find("did not start") != std::string::npos);
    assert(refused.reason.find("The camera refused to stop.") != std::string::npos);

    {
        // The refusal reaches the log of the host, not the console.
        std::lock_guard<std::mutex> lock(logMutex);
        assert(std::any_of(warnings.begin(), warnings.end(), [](const std::string& message) {
            return message.find("The camera refused to stop.") != std::string::npos;
        }));
    }

    refuseStop.store(false);
    captureLive(camera);
    camera.stop();

    // Incomplete grab results on the emulator, before any fixed-buffer hooks are set. The
    // callbacks run on the grab worker, so the state they touch is mutex-protected or atomic.
    {
        std::mutex incompleteMutex;
        std::vector<std::string> failureReasons;
        std::optional<std::size_t> finishedDelivered;
        std::atomic<int> imagesDelivered{0};
        std::atomic<int> incompleteDelivered{0};
        std::atomic<int> failuresReported{0};
        const PylonGraphicsFrameAdapter adapter;
        std::atomic<bool> runFinished{false};

        const auto imageCallback = camera.registerGrabCallback(
            [&](const Pylon::CPylonImage& image, const std::size_t sequence, const CameraCaptureFacts& facts) {
                if (facts.incomplete) {
                    GraphicsFrameBuilder builder;
                    std::optional<PylonImageRejection> rejection;
                    assert(adapter.convertGraphicsImageToBuilder(image, builder, facts, sequence, &rejection));
                    assert(!rejection);
                    checkIncompleteFrame(builder, facts, static_cast<const std::uint8_t*>(image.GetBuffer()));
                    incompleteDelivered.fetch_add(1, std::memory_order_acq_rel);
                }
                imagesDelivered.fetch_add(1, std::memory_order_acq_rel);
            });

        const Camera::GrabFrameFailed frameFailed = [&](const std::string& reason) {
            std::lock_guard<std::mutex> lock(incompleteMutex);
            failureReasons.push_back(reason);
            failuresReported.fetch_add(1, std::memory_order_acq_rel);
        };
        const Camera::GrabRunFinished runFinishedCallback = [&](const std::size_t delivered, bool,
                                                                const std::string&) {
            std::lock_guard<std::mutex> lock(incompleteMutex);
            finishedDelivered = delivered;
            runFinished.store(true, std::memory_order_release);
        };
        const auto resetRun = [&] {
            std::lock_guard<std::mutex> lock(incompleteMutex);
            failureReasons.clear();
            finishedDelivered.reset();
            imagesDelivered.store(0, std::memory_order_release);
            incompleteDelivered.store(0, std::memory_order_release);
            failuresReported.store(0, std::memory_order_release);
            runFinished.store(false, std::memory_order_release);
        };
        const auto waitForFinished = [&] {
            // The CTest timeout ends a run in which the worker never finishes.
            while (!runFinished.load(std::memory_order_acquire))
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
        };

        // Single: the incomplete image is the one image of the run, which ends like any other.
        // The log tells pylon's reason.
        resetRun();
        forceFailedBuffers(camera, 1);
        {
            const auto started = camera.startAcquisition(CameraAcquisitionAction::Single,
                runFinishedCallback, frameFailed);
            assert(started.started);
        }
        waitForFinished();
        camera.stop();
        {
            std::lock_guard<std::mutex> lock(incompleteMutex);
            assert(failureReasons.empty());
            assert(finishedDelivered.has_value() && *finishedDelivered == 1U);
        }
        assert(imagesDelivered.load(std::memory_order_acquire) == 1);
        assert(incompleteDelivered.load(std::memory_order_acquire) == 1);
        assert(camera.runtimeDiagnostics().delivered == 1U && camera.runtimeDiagnostics().failed == 1U);
        {
            std::lock_guard<std::mutex> lock(logMutex);
            assert(std::any_of(warnings.begin(), warnings.end(), [](const std::string& message) {
                return message.find("The buffer was incompletely grabbed.") != std::string::npos
                    && message.find("receivedBytes=") != std::string::npos;
            }));
        }

        // The same connection then captures a normal Single, with no failure.
        resetRun();
        {
            const auto started = camera.startAcquisition(CameraAcquisitionAction::Single,
                runFinishedCallback, frameFailed);
            assert(started.started);
        }
        waitForFinished();
        camera.stop();
        {
            std::lock_guard<std::mutex> lock(incompleteMutex);
            assert(failureReasons.empty());
            assert(finishedDelivered.has_value() && *finishedDelivered == 1U);
        }
        assert(imagesDelivered.load(std::memory_order_acquire) == 1);
        assert(incompleteDelivered.load(std::memory_order_acquire) == 0);
        assert(camera.runtimeDiagnostics().delivered == 1U && camera.runtimeDiagnostics().failed == 0U);

        // Live under software trigger, one trigger at a time: each trigger yields exactly one
        // result, so the three incomplete and the two whole images are counted exactly.
        resetRun();
        setEnumFeature(camera, "TriggerSelector", "FrameStart");
        setEnumFeature(camera, "TriggerMode", "On");
        setEnumFeature(camera, "TriggerSource", "Software");
        forceFailedBuffers(camera, 3);
        {
            const auto started = camera.startAcquisition(CameraAcquisitionAction::Live,
                runFinishedCallback, frameFailed);
            assert(started.started);
        }
        assert(camera.runtimeDiagnostics().grabbing);
        for (int wanted = 1; wanted <= 5; ++wanted) {
            sendSoftwareTrigger(camera);
            // The CTest timeout ends a run in which no image arrives.
            while (imagesDelivered.load(std::memory_order_acquire) < wanted)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            assert(camera.runtimeDiagnostics().grabbing);
            assert(incompleteDelivered.load(std::memory_order_acquire) == std::min(wanted, 3));
            assert(camera.runtimeDiagnostics().failed == static_cast<std::uint64_t>(std::min(wanted, 3)));
        }
        // Stopping the capture adds no failure notification.
        camera.stop();
        {
            std::lock_guard<std::mutex> lock(incompleteMutex);
            assert(failureReasons.empty());
        }
        assert(failuresReported.load(std::memory_order_acquire) == 0);
        assert(imagesDelivered.load(std::memory_order_acquire) == 5);
        {
            const auto diagnostics = camera.runtimeDiagnostics();
            assert(!diagnostics.grabbing && diagnostics.delivered == 5U && diagnostics.failed == 3U);
        }
        // The fixed-buffer block below captures freely again.
        setEnumFeature(camera, "TriggerMode", "Off");
        camera.deregisterGrabCallback(imageCallback);
    }

    // Fixed-buffer zero-copy path on real pylon emulator: verifies fixed addresses, retention without
    // overwrite while grabbing, clean releaseAll after stop(), and re-registration after ROI change.
    {
        std::mutex fixedMutex;
        std::vector<std::byte*> ownedStorage;
        std::vector<void*> fixedAddresses;
        std::function<void(std::size_t)> releaseFn;
        std::atomic<int> directDeliveries{0};
        std::atomic<int> releaseAllCalls{0};
        std::optional<std::size_t> heldIndex;
        std::vector<std::uint8_t> heldSnapshot;
        std::size_t acquiredPayloadBytes = 0;

        CameraFixedBufferHooks hooks;
        hooks.acquire = [&](const std::size_t payloadBytes, const std::size_t minimumBuffers,
                            std::function<void(std::size_t)> releaseBuffer) -> std::vector<void*> {
            std::lock_guard<std::mutex> lock(fixedMutex);
            acquiredPayloadBytes = payloadBytes;
            releaseFn = std::move(releaseBuffer);
            const std::size_t total = minimumBuffers + 4U;
            ownedStorage.clear();
            fixedAddresses.clear();
            for (std::size_t i = 0; i < total; ++i) {
                auto* mem = static_cast<std::byte*>(::operator new(payloadBytes, std::align_val_t{4096U}));
                ownedStorage.push_back(mem);
                fixedAddresses.push_back(mem);
            }
            return fixedAddresses;
        };
        hooks.deliver = [&](const Pylon::CGrabResultPtr& result, const std::size_t index,
                            std::size_t, const CameraCaptureFacts&) -> bool {
            assert(index < fixedAddresses.size());
            assert(result->GetBuffer() == fixedAddresses[index]);
            const int n = directDeliveries.fetch_add(1, std::memory_order_acq_rel) + 1;
            std::function<void(std::size_t)> rel;
            {
                std::lock_guard<std::mutex> lock(fixedMutex);
                rel = releaseFn;
                if (n == 1) {
                    heldIndex = index;
                    const auto* bytes = static_cast<const std::uint8_t*>(result->GetBuffer());
                    heldSnapshot.assign(bytes, bytes + std::min<std::size_t>(result->GetImageSize(), 1024U));
                    return true; // Hold slot `heldIndex` across subsequent frames!
                }
                assert(!heldIndex || index != *heldIndex); // Held buffer must NEVER be handed out again!
            }
            if (rel) rel(index);
            return true;
        };
        hooks.releaseAll = [&] {
            std::lock_guard<std::mutex> lock(fixedMutex);
            releaseAllCalls.fetch_add(1, std::memory_order_relaxed);
            for (auto* mem : ownedStorage) ::operator delete(mem, std::align_val_t{4096U});
            ownedStorage.clear();
            fixedAddresses.clear();
            releaseFn = {};
        };

        camera.setFixedBufferHooks(hooks);
        captureLive(camera);
        while (directDeliveries.load(std::memory_order_acquire) < 12)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        // Verify held buffer was never overwritten while 11+ more frames arrived!
        {
            std::lock_guard<std::mutex> lock(fixedMutex);
            assert(heldIndex.has_value());
            const auto* bytes = static_cast<const std::uint8_t*>(fixedAddresses[*heldIndex]);
            assert(std::memcmp(bytes, heldSnapshot.data(), heldSnapshot.size()) == 0);
        }
        camera.stop();
        assert(releaseAllCalls.load() == 1);

        // Second capture after ROI change registers fresh buffers of the new payload size.
        const std::size_t firstPayload = acquiredPayloadBytes;
        camera.accessFeatures([](GenApi::INodeMap& map, std::uint64_t) {
            GenApi::CIntegerPtr width(map.GetNode("Width"));
            if (width.IsValid() && GenApi::IsWritable(width)) {
                const auto half = std::max(width->GetMin(), (width->GetValue() / 2 / width->GetInc()) * width->GetInc());
                if (half != width->GetValue()) width->SetValue(half);
            }
        });
        directDeliveries.store(0);
        heldIndex.reset();
        captureLive(camera);
        while (directDeliveries.load(std::memory_order_acquire) < 3)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        camera.stop();
        assert(releaseAllCalls.load() == 2);
        assert(acquiredPayloadBytes != 0U && acquiredPayloadBytes <= firstPayload);

        // A consumer that cannot give its buffers costs the capture nothing but the copy, and the reason is logged.
        {
            CameraFixedBufferHooks refusing = hooks;
            refusing.acquire = [](std::size_t, std::size_t, std::function<void(std::size_t)>) -> std::vector<void*> {
                throw std::runtime_error("No memory for frame buffers.");
            };
            camera.setFixedBufferHooks(refusing);
            directDeliveries.store(0);
            captureLive(camera);
            camera.stop();
            assert(directDeliveries.load() == 0 && releaseAllCalls.load() == 2);
            std::lock_guard<std::mutex> lock(logMutex);
            assert(std::any_of(warnings.begin(), warnings.end(), [](const std::string& message) {
                return message.find("No memory for frame buffers.") != std::string::npos;
            }));
        }
        // The next capture uses the buffers again.
        camera.setFixedBufferHooks(hooks);
        heldIndex.reset();
        captureLive(camera);
        while (directDeliveries.load(std::memory_order_acquire) < 3)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        camera.stop();
        assert(releaseAllCalls.load() == 3);

        // An incomplete image in one of the buffers is shown from there, like a whole one.
        {
            std::atomic<int> incompleteDeliveries{0};
            const PylonGraphicsFrameAdapter adapter;
            CameraFixedBufferHooks checking = hooks;
            checking.deliver = [&](const Pylon::CGrabResultPtr& result, const std::size_t index,
                                   const std::size_t sequence, const CameraCaptureFacts& facts) -> bool {
                assert(result->GetBuffer() == fixedAddresses[index]);
                if (facts.incomplete) {
                    GraphicsFrameBuilder builder;
                    std::optional<PylonImageRejection> rejection;
                    assert(adapter.addDirectImageToBuilder(result, builder, facts, sequence, &rejection));
                    assert(!rejection);
                    checkIncompleteFrame(builder, facts, static_cast<const std::uint8_t*>(result->GetBuffer()));
                    incompleteDeliveries.fetch_add(1, std::memory_order_acq_rel);
                }
                return false; // Nothing keeps the buffer.
            };
            camera.setFixedBufferHooks(checking);
            forceFailedBuffers(camera, 1);
            const auto started = camera.startAcquisition(CameraAcquisitionAction::Single);
            assert(started.started);
            // The CTest timeout ends a run in which the result does not arrive.
            while (camera.runtimeDiagnostics().grabbing || incompleteDeliveries.load(std::memory_order_acquire) == 0)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            camera.stop();
            assert(incompleteDeliveries.load(std::memory_order_acquire) == 1);
            assert(releaseAllCalls.load() == 4);
        }
        camera.setFixedBufferHooks({});
    }

    GenApi::Deregister(callback);
    camera.close();
    CameraSystem::setLog({});
    std::printf("Camera acquisition start passed.\n");
    return 0;
}
