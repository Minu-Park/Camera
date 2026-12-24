#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace CameraAdapterDetail {

/** @brief Packs SDK rows into destination rows; bytes that the source does not have become zero. */
inline void copyPackedRows(std::uint8_t* destination, const std::size_t destinationRowBytes,
                           const std::size_t height, const void* data, std::size_t readable,
                           std::size_t stride) noexcept
{
    if (!destination) return;
    if (!stride) stride = destinationRowBytes;
    const auto rowBytes = (std::min)(destinationRowBytes, stride);
    const auto* input = static_cast<const std::uint8_t*>(data);
    for (std::size_t y = 0; y < height; ++y) {
        // Only what is missing is cleared: clearing the whole image first would write every byte twice.
        const auto copied = (std::min)(rowBytes, readable);
        if (copied) std::memcpy(destination, input, copied);
        if (copied < destinationRowBytes) std::memset(destination + copied, 0, destinationRowBytes - copied);
        destination += destinationRowBytes;
        const auto consumed = (std::min)(stride, readable);
        input += consumed;
        readable -= consumed;
    }
}

} // namespace CameraAdapterDetail
