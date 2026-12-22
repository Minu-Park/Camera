#include "PylonFrameMetadata.h"

#include <utility>

namespace {

void setError(std::string* error, const char* message)
{
    if (error) *error = message;
}

} // namespace

const DeviceFrameFieldDictionary& pylonFrameFieldDictionary() noexcept
{
    return standardDeviceFrameFieldDictionary();
}

bool buildPylonFrameMetadata(
    const CameraCaptureFacts& facts,
    const DeviceFrameFieldDictionary& dictionary,
    DeviceFrameMetadata* metadata,
    std::string* error)
{
    if (!metadata) {
        setError(error, "A metadata output is required.");
        return false;
    }
    if (!deviceFrameFieldDictionaryValid(dictionary)) {
        setError(error, "The camera frame field dictionary is invalid.");
        return false;
    }
    DeviceFrameMetadataBuilder builder(dictionary);
    bool added = true;
    if (facts.frameId) {
        added = builder.addUInt64(deviceFrameFieldCaptureFrameId, *facts.frameId, false, error);
    }
    if (added && facts.timestampTicks) {
        added = builder.addUInt64(
            deviceFrameFieldCaptureTimestampTicks, *facts.timestampTicks, false, error);
    }
    DeviceFrameMetadata built;
    if (!added || !builder.build(&built, error)) return false;
    *metadata = std::move(built);
    return true;
}
