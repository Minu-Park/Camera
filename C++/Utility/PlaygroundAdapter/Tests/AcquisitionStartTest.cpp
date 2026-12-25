#ifdef NDEBUG
#undef NDEBUG
#endif
#include "CameraSystem.h"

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
        camera.setFixedBufferHooks({});
    }

    GenApi::Deregister(callback);
    camera.close();
    CameraSystem::setLog({});
    std::printf("Camera acquisition start passed.\n");
    return 0;
}
