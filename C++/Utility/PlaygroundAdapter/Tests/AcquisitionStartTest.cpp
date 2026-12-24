#ifdef NDEBUG
#undef NDEBUG
#endif
#include "CameraSystem.h"

#include <pylon/PylonIncludes.h>

#include <algorithm>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <mutex>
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
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (camera.runtimeDiagnostics().delivered < 2) {
        assert(std::chrono::steady_clock::now() < deadline);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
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

    GenApi::Deregister(callback);
    camera.close();
    CameraSystem::setLog({});
    std::printf("Camera acquisition start passed.\n");
    return 0;
}
