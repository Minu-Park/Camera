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

#include "PylonSourceComponent.h"

struct CameraStereoParts {
    CameraStereoPartView intensity, range, disparity;
    // Actual container views in reported order; synthetic callers may supply only selected components.
    std::vector<CameraStereoPartView> originals;
};

/**
 * @brief Converts pylon 2D images and multipart containers into a GraphicsFrameBuilder.
 *
 * Retain original readable source components with their actual reported identity and
 * documented layout. Exact supported views alias them; converted/calibrated outputs
 * declare source lineage. Unsupported presentation remains original source data.
 * The caller publishes the builder and handles its storage result.
 */
class PylonGraphicsFrameAdapter final
{
public:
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

    /** Adds a reported 2D image already in a fixed buffer; no SDK result ownership is acquired. */
    [[nodiscard]] bool addDirectImageViewToBuilder(
        const CameraStereoPartView& part,
        GraphicsFrameBuilder& builder,
        const CameraCaptureFacts& capture = {},
        std::uint64_t frameSequence = 0U,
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
    CameraAdapterDetail::PylonSourceLayoutScratch _sourceLayout;
};
