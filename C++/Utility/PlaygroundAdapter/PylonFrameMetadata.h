#pragma once

/**
 * @file PylonFrameMetadata.h
 * @brief Owned per-frame capture facts built from same-grab pylon chunk data.
 */

#include "Camera.h"

#include "DeviceRuntime/Contract/DeviceFrameFieldDictionary.h"
#include "DeviceRuntime/Contract/DeviceFrameMetadata.h"

#include <string>

/**
 * @brief Returns the immutable standard revision-1 dictionary used for Camera capture facts.
 * @details Its fixed fields are `capture.frameId` and `capture.timestampTicks`; both are
 *          present only when the grab produced the matching native chunk value.
 */
[[nodiscard]] const DeviceFrameFieldDictionary& pylonFrameFieldDictionary() noexcept;

/**
 * @brief Builds one checked immutable metadata block from same-grab chunk facts.
 * @param facts Signed chunk facts already filtered for availability and sentinels.
 * @param dictionary Dictionary that must match the dictionary paired on the DeviceFrame.
 * @param metadata Receives the checked block; unchanged on failure.
 * @param error Optional diagnostic for a refused record.
 * @return Whether every present field was encoded and the block was built.
 */
[[nodiscard]] bool buildPylonFrameMetadata(
    const CameraCaptureFacts& facts,
    const DeviceFrameFieldDictionary& dictionary,
    DeviceFrameMetadata* metadata,
    std::string* error = nullptr);
