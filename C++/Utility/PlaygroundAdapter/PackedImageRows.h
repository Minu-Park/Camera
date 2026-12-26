#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace CameraAdapterDetail {

/** @brief Packs SDK rows into logical top-down destination rows; bytes that
 * the source does not have become zero. A bottom-up source is still read in
 * physical memory order and written directly to the corresponding output row.
 */
inline void copyPackedRows(std::uint8_t* destination, const std::size_t destinationRowBytes,
                           const std::size_t height, const void* data, std::size_t readable,
                           std::size_t stride, const bool bottomUp = false) noexcept
{
    if (!destination) return;
    if (!stride) stride = destinationRowBytes;
    const auto rowBytes = (std::min)(destinationRowBytes, stride);
    const auto* input = static_cast<const std::uint8_t*>(data);
    for (std::size_t y = 0; y < height; ++y) {
        // Only what is missing is cleared: clearing the whole image first would write every byte twice.
        auto* const output = destination + (bottomUp ? height - 1U - y : y) * destinationRowBytes;
        const auto copied = (std::min)(rowBytes, readable);
        if (copied) std::memcpy(output, input, copied);
        if (copied < destinationRowBytes) std::memset(output + copied, 0, destinationRowBytes - copied);
        const auto consumed = (std::min)(stride, readable);
        input += consumed;
        readable -= consumed;
    }
}

} // namespace CameraAdapterDetail
