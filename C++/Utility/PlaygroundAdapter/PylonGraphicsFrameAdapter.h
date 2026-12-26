#pragma once

#include "BlazeGraphicsFrameAdapter.h"
#include "Camera.h"
#include "PylonAssemblyRejection.h"
#include "PylonScene3DProfile.h"
#include <GraphicsEngine/GraphicsFrame.h>

#include <atomic>
#include <cstdint>
#include <limits>
#include <optional>

/** Non-owning SDK part view; payload stays owned by the caller through conversion. */
struct CameraStereoPartView
{
    const void* data = nullptr;
    std::size_t bytes = 0, width = 0, height = 0, stride = 0, padding = 0;
    Pylon::EPixelType pixelType = Pylon::PixelType_Undefined;
    std::uint32_t index = (std::numeric_limits<std::uint32_t>::max)();
    bool valid = false, hasStride = false;
    std::optional<Pylon::EImageOrientation> orientation;
    bool IsValid() const noexcept { return valid; }
    const void* GetData() const noexcept { return data; }
    std::size_t GetDataSize() const noexcept { return bytes; }
    std::size_t GetWidth() const noexcept { return width; }
    std::size_t GetHeight() const noexcept { return height; }
    std::size_t GetPaddingX() const noexcept { return padding; }
    Pylon::EPixelType GetPixelType() const noexcept { return pixelType; }
    bool GetStride(std::size_t& out) const noexcept { out = stride; return hasStride; }
};
struct CameraStereoParts { CameraStereoPartView intensity, range, disparity; };

/**
 * @brief Converts pylon 2D images and multipart containers into a GraphicsFrameBuilder.
 *
 * Conversion never throws on malformed device data: every part is planned at its own
 * declared extent, copied only as far as the SDK buffer reaches with the rest zero-filled,
 * and reported through the bounded rejection evidence. The caller publishes the builder.
 */
class PylonGraphicsFrameAdapter final
{
public:
    /** @brief True when @p pixelType matches GraphicsFrame's exact layout for zero-copy fixed buffers. */
    [[nodiscard]] static bool supportsDirectFixedBuffer(Pylon::EPixelType pixelType) noexcept;

    /**
     * @brief Adds one 2D grab result already residing in a fixed buffer directly to @p builder without copying.
     * @return False when the grab result does not match a direct zero-copy layout (caller may fall back to copy).
     */
    [[nodiscard]] bool addDirectImageToBuilder(
        const Pylon::CGrabResultPtr& result,
        GraphicsFrameBuilder& builder,
        const CameraCaptureFacts& capture = {},
        std::uint64_t frameSequence = 0U,
        std::optional<PylonImageRejection>* rejection = nullptr,
        const std::atomic<bool>* cancelled = nullptr) const;

    /** Adds one converted 2D pylon image to @p builder. */
    [[nodiscard]] bool convertGraphicsImageToBuilder(
        const Pylon::CPylonImage& image,
        GraphicsFrameBuilder& builder,
        const CameraCaptureFacts& capture = {},
        std::uint64_t frameSequence = 0U,
        std::optional<PylonImageRejection>* rejection = nullptr,
        const std::atomic<bool>* cancelled = nullptr) const;

    /** Adds one multipart capture (blaze or Stereo) to @p builder. */
    [[nodiscard]] bool convertGraphicsFrameToBuilder(
        const Pylon::CPylonDataContainer& container,
        const PylonScene3DProfile& profile,
        GraphicsFrameBuilder& builder,
        const CameraCaptureFacts& capture = {},
        std::uint64_t frameSequence = 0U,
        std::optional<PylonImageRejection>* imageRejection = nullptr,
        std::optional<PylonRangeRejection>* rangeRejection = nullptr,
        const std::atomic<bool>* cancelled = nullptr,
        PylonFrameAnomalies* anomalies = nullptr) const;

    /** Fits non-owning Stereo part views into @p builder while their SDK container is retained. */
    [[nodiscard]] bool convertStereoPartsToBuilder(
        const CameraStereoParts& parts,
        const PylonScene3DProfile& profile,
        GraphicsFrameBuilder& builder,
        const CameraCaptureFacts& capture = {},
        std::uint64_t frameSequence = 0U,
        std::optional<PylonRangeRejection>* rangeRejection = nullptr,
        const std::atomic<bool>* cancelled = nullptr,
        PylonFrameAnomalies* anomalies = nullptr) const;

    /** Writes a non-owning image part into @p builder, retaining the caller's bytes for this call. */
    [[nodiscard]] bool convertImageViewToBuilder(
        const CameraStereoPartView& part,
        GraphicsFrameBuilder& builder,
        const CameraCaptureFacts& capture = {},
        std::uint64_t frameSequence = 0U,
        std::optional<PylonImageRejection>* rejection = nullptr,
        const std::atomic<bool>* cancelled = nullptr) const;

    /** Converts one pylon image in @p contextSource and publishes the frame. */
    [[nodiscard]] std::optional<GraphicsFrame> convertGraphicsImageFrame(
        const Pylon::CPylonImage& image,
        const CameraCaptureFacts& capture,
        GraphicsFrameContextSource& contextSource,
        std::uint64_t frameSequence = 0U,
        std::optional<PylonImageRejection>* rejection = nullptr,
        GraphicsFrameError* storageError = nullptr,
        const std::atomic<bool>* cancelled = nullptr) const;

    /** Converts one multipart capture in @p contextSource and publishes the frame. */
    [[nodiscard]] std::optional<GraphicsFrame> convertGraphicsFrame(
        const Pylon::CPylonDataContainer& container,
        const CameraCaptureFacts& capture,
        const PylonScene3DProfile& profile,
        GraphicsFrameContextSource& contextSource,
        std::uint64_t frameSequence = 0U,
        std::optional<PylonImageRejection>* imageRejection = nullptr,
        std::optional<PylonRangeRejection>* rangeRejection = nullptr,
        GraphicsFrameError* storageError = nullptr,
        const std::atomic<bool>* cancelled = nullptr,
        PylonFrameAnomalies* anomalies = nullptr) const;

    /** Converts Stereo part views in @p contextSource and publishes the frame. */
    [[nodiscard]] std::optional<GraphicsFrame> convertStereoParts(
        const CameraStereoParts& parts,
        const PylonScene3DProfile& profile,
        GraphicsFrameContextSource& contextSource,
        std::uint64_t frameSequence = 0U,
        std::optional<PylonRangeRejection>* rangeRejection = nullptr,
        GraphicsFrameError* storageError = nullptr,
        const std::atomic<bool>* cancelled = nullptr,
        PylonFrameAnomalies* anomalies = nullptr) const;

    /** Converts one part view in @p contextSource and publishes the frame. */
    [[nodiscard]] std::optional<GraphicsFrame> convertImageViewFrame(
        const CameraStereoPartView& part,
        GraphicsFrameContextSource& contextSource,
        std::uint64_t frameSequence = 0U,
        std::optional<PylonImageRejection>* rejection = nullptr,
        GraphicsFrameError* storageError = nullptr,
        const std::atomic<bool>* cancelled = nullptr) const;

private:
    BlazeGraphicsFrameAdapter _blazeAdapter;
};
