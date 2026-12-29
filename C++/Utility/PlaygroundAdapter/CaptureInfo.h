#pragma once

#include "Camera.h"
#include <GraphicsEngine/GraphicsFrame.h>

namespace CameraAdapterDetail {

/** Writes what is known about one capture into the capture information of one resource. */
inline void applyCapture(GraphicsCaptureInfo& capture, const CameraCaptureFacts& facts)
{
    if (facts.timestampTicks)
        capture.time = {*facts.timestampTicks, facts.ticksPerSecond, GraphicsClock::Device};
    capture.camera.vendor = facts.camera.vendor;
    capture.camera.model = facts.camera.model;
    capture.camera.serialNumber = facts.camera.serialNumber;
    if (facts.exposureTimeUs)
        capture.attributes.setReal(GraphicsAttributeName::ExposureTime, *facts.exposureTimeUs, "us");
    if (!facts.incomplete) return;
    capture.attributes.setBoolean("incomplete", true);
    capture.attributes.setInteger("receivedBytes", static_cast<std::int64_t>(facts.incomplete->receivedBytes), "B");
    if (facts.incomplete->expectedBytes)
        capture.attributes.setInteger("expectedBytes", static_cast<std::int64_t>(*facts.incomplete->expectedBytes), "B");
}

} // namespace CameraAdapterDetail
