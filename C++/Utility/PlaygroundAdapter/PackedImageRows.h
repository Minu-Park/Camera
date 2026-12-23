#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace CameraAdapterDetail {

/** @brief Packs SDK rows into destination rows, leaving short and missing bytes zero. */
inline void copyPackedRows(std::uint8_t* destination, const std::size_t destinationRowBytes,
                           const std::size_t height, const void* data, std::size_t readable,
                           std::size_t stride) noexcept
{
    if (!destination) return;
    if (!stride) stride = destinationRowBytes;
    const auto copyBytes = (std::min)(destinationRowBytes, stride);
    const auto* input = static_cast<const std::uint8_t*>(data);
    std::memset(destination, 0, destinationRowBytes * height);
    for (std::size_t y = 0; y < height; ++y) {
        std::memcpy(destination + y * destinationRowBytes, input, (std::min)(copyBytes, readable));
        if (readable <= stride) break;
        input += stride;
        readable -= stride;
    }
}

} // namespace CameraAdapterDetail
