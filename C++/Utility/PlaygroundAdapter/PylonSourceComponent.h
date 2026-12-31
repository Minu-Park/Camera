#pragma once

#include "CaptureInfo.h"
#include <pylon/PylonDataContainer.h>
#include <pylon/PixelType.h>
#include <GraphicsEngine/GraphicsFrame.h>

#include <atomic>
#include <initializer_list>
#include <optional>
#include <limits>
#include <string>
#include <vector>
#include <cstdint>
#include <utility>

/** Non-owning SDK part view; payload stays owned by the caller through frame assembly. */
struct CameraStereoPartView
{
    const void* data = nullptr;
    std::size_t bytes = 0, width = 0, height = 0, stride = 0, padding = 0;
    Pylon::EPixelType pixelType = Pylon::PixelType_Undefined;
    std::uint32_t index = (std::numeric_limits<std::uint32_t>::max)();
    bool valid = false, hasStride = false;
    std::optional<Pylon::EImageOrientation> orientation;
    std::optional<std::uint64_t> componentType;
    std::optional<std::uint64_t> sourceId, offsetX, offsetY, paddingY;
    bool paddingReported = false;
    bool IsValid() const noexcept { return valid; }
    const void* GetData() const noexcept { return data; }
    std::size_t GetDataSize() const noexcept { return bytes; }
    std::size_t GetWidth() const noexcept { return width; }
    std::size_t GetHeight() const noexcept { return height; }
    std::size_t GetPaddingX() const noexcept { return padding; }
    Pylon::EPixelType GetPixelType() const noexcept { return pixelType; }
    bool GetStride(std::size_t& out) const noexcept { out = stride; return hasStride; }
};
namespace CameraAdapterDetail {
/** Semantic identity comes from the reported pylon component, not its format or name. */
[[nodiscard]] inline GraphicsContentKind pylonContentKind(
    const std::optional<std::uint64_t> componentType) noexcept
{
    if (componentType) {
        switch (*componentType) {
        case Pylon::ComponentType_Intensity: return GraphicsContentKind::Intensity;
        case Pylon::ComponentType_Range: return GraphicsContentKind::Range;
        case Pylon::ComponentType_Confidence: return GraphicsContentKind::Confidence;
        case Pylon::ComponentType_Disparity: return GraphicsContentKind::Disparity;
        case Pylon::ComponentType_Error_STA: return GraphicsContentKind::DisparityError;
        default: break;
        }
    }
    return GraphicsContentKind::Unspecified;
}

// pylon exposes EPixelType, not the camera's own PixelFormat enum/namespace.
// Preserve the reported SDK code and attach only documented standard equivalences.
// See pylon PixelType.h and Basler Image Handling Support / EPixelType.
[[nodiscard]] inline std::optional<GraphicsFormatIdentity> standardPylonLayout(Pylon::EPixelType type)
{
    const char* authority = GraphicsFormatAuthority::Pfnc;
    switch (type) {
    case Pylon::PixelType_Mono10packed:
    case Pylon::PixelType_Mono12packed:
    case Pylon::PixelType_BayerGR12Packed:
    case Pylon::PixelType_BayerRG12Packed:
    case Pylon::PixelType_BayerGB12Packed:
    case Pylon::PixelType_BayerBG12Packed:
        authority = GraphicsFormatAuthority::GigEVision;
        break;
    case Pylon::PixelType_Mono8:
    case Pylon::PixelType_Coord3D_C8:
    case Pylon::PixelType_Coord3D_C16:
    case Pylon::PixelType_Coord3D_ABC32f:
    case Pylon::PixelType_Confidence8:
    case Pylon::PixelType_Confidence16:
    case Pylon::PixelType_Mono8signed:
    case Pylon::PixelType_Mono10:
    case Pylon::PixelType_Mono12:
    case Pylon::PixelType_Mono16:
    case Pylon::PixelType_Mono10p:
    case Pylon::PixelType_Mono12p:
    case Pylon::PixelType_BayerGR8:
    case Pylon::PixelType_BayerGR10:
    case Pylon::PixelType_BayerGR12:
    case Pylon::PixelType_BayerGR16:
    case Pylon::PixelType_BayerGR10p:
    case Pylon::PixelType_BayerGR12p:
    case Pylon::PixelType_BayerRG8:
    case Pylon::PixelType_BayerRG10:
    case Pylon::PixelType_BayerRG12:
    case Pylon::PixelType_BayerRG16:
    case Pylon::PixelType_BayerRG10p:
    case Pylon::PixelType_BayerRG12p:
    case Pylon::PixelType_BayerGB8:
    case Pylon::PixelType_BayerGB10:
    case Pylon::PixelType_BayerGB12:
    case Pylon::PixelType_BayerGB16:
    case Pylon::PixelType_BayerGB10p:
    case Pylon::PixelType_BayerGB12p:
    case Pylon::PixelType_BayerBG8:
    case Pylon::PixelType_BayerBG10:
    case Pylon::PixelType_BayerBG12:
    case Pylon::PixelType_BayerBG16:
    case Pylon::PixelType_BayerBG10p:
    case Pylon::PixelType_BayerBG12p:
    case Pylon::PixelType_RGB8packed:
    case Pylon::PixelType_BGR8packed:
    case Pylon::PixelType_RGBA8packed:
    case Pylon::PixelType_BGRA8packed:
    case Pylon::PixelType_RGB10packed:
    case Pylon::PixelType_BGR10packed:
    case Pylon::PixelType_RGB12packed:
    case Pylon::PixelType_BGR12packed:
    case Pylon::PixelType_RGB16packed:
    case Pylon::PixelType_RGB8planar:
    case Pylon::PixelType_RGB10planar:
    case Pylon::PixelType_RGB12planar:
    case Pylon::PixelType_RGB16planar:
    case Pylon::PixelType_YUV411packed:
    case Pylon::PixelType_YUV422packed:
    case Pylon::PixelType_YUV422_YUYV_Packed:
    case Pylon::PixelType_YUV444packed:
    case Pylon::PixelType_BiColorRGBG8:
    case Pylon::PixelType_BiColorRGBG10:
    case Pylon::PixelType_BiColorRGBG10p:
    case Pylon::PixelType_BiColorRGBG12:
    case Pylon::PixelType_BiColorRGBG12p:
    case Pylon::PixelType_BiColorBGRG8:
    case Pylon::PixelType_BiColorBGRG10:
    case Pylon::PixelType_BiColorBGRG10p:
    case Pylon::PixelType_BiColorBGRG12:
    case Pylon::PixelType_BiColorBGRG12p:
        break;
    default: return std::nullopt;
    }
    const auto code = static_cast<std::uint32_t>(type);
    if (!GraphicsFormatRegistry::find(authority, code)) return std::nullopt;
    return GraphicsFormatIdentity{authority, code, std::nullopt, {}};
}

// Stored bits of one sample or group row, from the pylon EPixelType bit-count field.
// For planar formats this is the row width of one plane, not of all planes.
[[nodiscard]] inline std::optional<std::size_t> pylonRowBits(
    const std::size_t width, const Pylon::EPixelType pixelType) noexcept
{
    if (!width || pixelType == Pylon::PixelType_Undefined) return std::nullopt;
    auto bits = (static_cast<std::uint32_t>(pixelType) >> 16U) & 0xFFU;
    if (!bits) return std::nullopt;
    if (Pylon::IsPlanar(pixelType)) {
        const auto planes = Pylon::PlaneCount(pixelType);
        if (!planes || bits % planes) return std::nullopt;
        bits /= planes;
    }
    if (width > (std::numeric_limits<std::size_t>::max)() / bits) return std::nullopt;
    return width * bits;
}

[[nodiscard]] inline std::optional<std::size_t> pylonRowBytes(
    const std::size_t width, const Pylon::EPixelType pixelType) noexcept
{
    const auto bits = pylonRowBits(width, pixelType);
    if (!bits) return std::nullopt;
    if (*bits > (std::numeric_limits<std::size_t>::max)() - 7U) return std::nullopt;
    return (*bits + 7U) / 8U;
}

/** Whether a standard pylon format has channels that form a displayable image. */
[[nodiscard]] inline bool pylonImageFormat(const Pylon::EPixelType pixelType) noexcept
{
    if (!standardPylonLayout(pixelType)) return false;
    return Pylon::IsMono(pixelType) || Pylon::IsRGB(pixelType) || Pylon::IsBGR(pixelType)
        || Pylon::IsRGBA(pixelType) || Pylon::IsBGRA(pixelType) || Pylon::IsYUV(pixelType)
        || Pylon::IsBiColor(pixelType);
}

inline void describePylonSourceLayout(GraphicsSampleComponentLayout& layout,
    const CameraStereoPartView& source)
{
    // Reassign every logical report, but retain the string and vector capacity
    // when a normal next frame describes a compatible single component.
    if (source.pixelType == Pylon::PixelType_Undefined) {
        layout.format.reset();
    } else {
        if (!layout.format) layout.format.emplace();
        layout.format->authority = GraphicsFormatAuthority::Vendor;
        layout.format->code = static_cast<std::uint32_t>(source.pixelType);
        layout.format->namespaceCode.reset();
        layout.format->vendorAuthority = "Basler.pylon.EPixelType";
    }
    layout.reportedFormatName.clear();
    layout.source = {};
    layout.extent.reset();
    layout.standardLayoutFormat = standardPylonLayout(source.pixelType);
    // pylon PixelType.h explicitly declares Error8 as vendor monochrome
    // 8-bit storage. The Stereo ace error map is not a PFNC format identity;
    // Mono8 describes the equivalent unsigned byte layout only. Require
    // BOTH actual reports; Error_STA alone does not establish the layout.
    if (source.componentType == Pylon::ComponentType_Error_STA
        && source.pixelType == Pylon::PixelType_Error8)
        layout.standardLayoutFormat = standardPylonLayout(Pylon::PixelType_Mono8);

    layout.source.componentType = source.componentType;
    layout.source.sourceId = source.sourceId;
    if (source.width && source.height)
        layout.extent = GraphicsSampleExtent{source.width, source.height};
    layout.parts.resize(1U);
    auto& part = layout.parts.front();
    part = {};
    part.extent = layout.extent;
    part.source.reportedWidth = source.width;
    part.source.reportedHeight = source.height;
    if (source.paddingReported || source.padding) part.source.reportedXPadding = source.padding;
    part.source.reportedXOffset = source.offsetX;
    part.source.reportedYOffset = source.offsetY;
    part.source.reportedYPadding = source.paddingY;
    if (source.index != (std::numeric_limits<std::uint32_t>::max)())
        part.source.partId = source.index;

    // GetStride is the actual byte distance between rows. For a continuous
    // packed image pylon deliberately reports no stride (ComputeStride).
    // A reported stride stays the declared row layout even when the payload is
    // shortened; GraphicsEngine marks samples past the readable bytes invalid.
    if (layout.extent && !Pylon::IsPlanar(source.pixelType) && !Pylon::IsYUVSemiplanar(source.pixelType)) {
        part.kind = GraphicsSampleStorageKind::Raster;
        const bool strided = source.hasStride && source.stride != 0U;
        const auto rowStrideBits = strided ? source.stride * 8U : std::size_t{0};
        if (strided && source.stride <= (std::numeric_limits<std::size_t>::max)() / 8U
            && (source.height <= 1U
                || source.height - 1U <= (std::numeric_limits<std::size_t>::max)() / rowStrideBits))
            part.raster = GraphicsRasterLayout{GraphicsSampleRowBoundary::LinePadded, rowStrideBits};
        else if (!strided && !source.padding && pylonRowBits(source.width, source.pixelType))
            part.raster = GraphicsRasterLayout{GraphicsSampleRowBoundary::ImageContinuous, std::nullopt};
        else if (!strided && source.padding) {
            const auto rowBits = pylonRowBits(source.width, source.pixelType);
            if (rowBits && *rowBits % 8U == 0U) {
                const auto rowBytes = *rowBits / 8U;
                if (source.padding <= (std::numeric_limits<std::size_t>::max)() - rowBytes) {
                    const auto stride = rowBytes + source.padding;
                    if (stride <= (std::numeric_limits<std::size_t>::max)() / 8U
                        && (source.height <= 1U
                            || source.height - 1U <= (std::numeric_limits<std::size_t>::max)() / (stride * 8U)))
                        part.raster = GraphicsRasterLayout{GraphicsSampleRowBoundary::LinePadded, stride * 8U};
                }
            }
        }
    }
    // Pylon explicitly describes its LSB-packed storage even for
    // SDK-specific codes whose canonical PFNC identity is not established.
    if (layout.standardLayoutFormat
        && layout.standardLayoutFormat->authority == GraphicsFormatAuthority::GigEVision) {
        part.byteOrder = GraphicsSampleByteOrder::NotApplicable;
        part.bitOrder = GraphicsSampleBitOrder::NotApplicable;
    } else if (Pylon::IsPackedInLsbFormat(source.pixelType)) {
        part.byteOrder = GraphicsSampleByteOrder::NotApplicable;
        part.bitOrder = GraphicsSampleBitOrder::LeastSignificantFirst;
    } else if (layout.standardLayoutFormat) {
        switch (source.pixelType) {
        case Pylon::PixelType_Mono10: case Pylon::PixelType_Mono12: case Pylon::PixelType_Mono16:
        case Pylon::PixelType_BayerGR10: case Pylon::PixelType_BayerGR12: case Pylon::PixelType_BayerGR16:
        case Pylon::PixelType_BayerRG10: case Pylon::PixelType_BayerRG12: case Pylon::PixelType_BayerRG16:
        case Pylon::PixelType_BayerGB10: case Pylon::PixelType_BayerGB12: case Pylon::PixelType_BayerGB16:
        case Pylon::PixelType_BayerBG10: case Pylon::PixelType_BayerBG12: case Pylon::PixelType_BayerBG16:
        case Pylon::PixelType_Coord3D_C16: case Pylon::PixelType_Coord3D_ABC32f:
        case Pylon::PixelType_Confidence16:
        case Pylon::PixelType_RGB10packed: case Pylon::PixelType_BGR10packed:
        case Pylon::PixelType_RGB12packed: case Pylon::PixelType_BGR12packed:
        case Pylon::PixelType_RGB16packed:
        case Pylon::PixelType_BiColorRGBG10: case Pylon::PixelType_BiColorBGRG10:
        case Pylon::PixelType_BiColorRGBG12: case Pylon::PixelType_BiColorBGRG12:
            part.byteOrder = GraphicsSampleByteOrder::LittleEndian; break;
        default: break;
        }
    }
}


[[nodiscard]] inline GraphicsSampleComponentLayout pylonSourceLayout(const CameraStereoPartView& source)
{
    GraphicsSampleComponentLayout layout;
    describePylonSourceLayout(layout, source);
    return layout;
}

/**
 * Describes the samples of a bottom-up image from its last stored row to its first, so that the image is upright and the
 * received bytes stay as they are. False when the rows cannot be reversed; the layout is unchanged then.
 */
[[nodiscard]] inline bool describeBottomUpRows(GraphicsSampleComponentLayout& layout)
{
    auto stored = graphicsChannelLayout(layout);
    if (stored.problem != nullptr || stored.channels.empty() || stored.height == 0U) return false;
    for (auto& channel : stored.channels) {
        if (!channel.position || channel.position->continuousRows || channel.rowsPerSample != 1U) return false;
        auto& position = *channel.position;
        position.firstBit += (stored.height - 1U) * static_cast<std::uint64_t>(position.rowStepBits);
        position.rowStepBits = -position.rowStepBits;
    }
    // A standard format describes its rows from the top down.
    layout.standardLayoutFormat.reset();
    for (auto& part : layout.parts) part.standardLayoutFormat.reset();
    layout.channels = std::move(stored.channels);
    layout.mosaic = std::move(stored.mosaic);
    return true;
}

/** Adapter-owned metadata-only scratch. Never retains source pointers or
 * samples. A concurrent or nested call uses its own local descriptor instead
 * of waiting or overwriting an in-use scratch. The builder copies the layout
 * within the visit, so published frames do not borrow it.
 */
class PylonSourceLayoutScratch
{
public:
    template<typename Visit>
    void with(const CameraStereoPartView& source, Visit&& visit) const
    {
        if (active_.test_and_set(std::memory_order_acquire)) {
            const auto local = pylonSourceLayout(source);
            visit(local);
            return;
        }
        struct Guard {
            std::atomic_flag& active;
            ~Guard() { active.clear(std::memory_order_release); }
        } guard{active_};
        describePylonSourceLayout(layout_, source);
        visit(static_cast<const GraphicsSampleComponentLayout&>(layout_));
    }

private:
    mutable std::atomic_flag active_ = ATOMIC_FLAG_INIT;
    mutable GraphicsSampleComponentLayout layout_;
};

// These are format semantics documented by the manufacturer, not values read
// from the device's feature nodes for this capture.
enum class PylonOriginalGeometry { Unspecified, BlazeCartesianMillimeter };

inline GraphicsFrameBuilder::SourceComponent retainPylonSource(
                       GraphicsFrameBuilder& builder, const GraphicsSampleComponentLayout& layout,
                       const GraphicsSamplePartSource* parts, const std::size_t count,
                       const CameraCaptureFacts& capture,
                       const std::optional<Pylon::EImageOrientation> orientation = std::nullopt,
                       const std::string_view id = "source-image", const std::string_view name = "Original Image",
                       const PylonOriginalGeometry geometry = PylonOriginalGeometry::Unspecified)
{
    auto original = builder.addSourceComponent(id, layout, parts, count, name);
    CameraAdapterDetail::applyCapture(original.capture(), capture);
    // EComponentType is the reported meaning of a pylon component (not
    // its pixel encoding). Preserve known camera roles on the original,
    // leaving absent, undefined and other reported types unclassified.
    original.capture().content = pylonContentKind(layout.source.componentType);
    if (orientation)
        original.capture().attributes.setInteger("Basler.pylon.ImageOrientation", static_cast<int>(*orientation));
    if (geometry == PylonOriginalGeometry::BlazeCartesianMillimeter) {
        original.capture().attributes.setText("Scan3dCoordinateSystem", "Cartesian");
        original.capture().attributes.setText("Scan3dDistanceUnit", "Millimeter");
    }
    return original;
}

// Common single-part captures use stack literal spans, not a heap vector.
// The builder immediately copies these descriptors (not the source samples).
inline GraphicsFrameBuilder::SourceComponent retainPylonSource(
                       GraphicsFrameBuilder& builder, const GraphicsSampleComponentLayout& layout,
                       const std::initializer_list<GraphicsSamplePartSource> parts,
                       const CameraCaptureFacts& capture,
                       const std::optional<Pylon::EImageOrientation> orientation = std::nullopt,
                       const std::string_view id = "source-image", const std::string_view name = "Original Image",
                       const PylonOriginalGeometry geometry = PylonOriginalGeometry::Unspecified)
{
    return retainPylonSource(builder, layout, parts.begin(), parts.size(), capture, orientation, id, name, geometry);
}

inline GraphicsFrameBuilder::SourceComponent retainPylonSource(
                       GraphicsFrameBuilder& builder, const GraphicsSampleComponentLayout& layout,
                       const std::vector<GraphicsSamplePartSource>& parts, const CameraCaptureFacts& capture,
                       const std::optional<Pylon::EImageOrientation> orientation = std::nullopt,
                       const std::string_view id = "source-image", const std::string_view name = "Original Image")
{
    return retainPylonSource(builder, layout, parts.data(), parts.size(), capture, orientation, id, name);
}

[[nodiscard]] inline CameraStereoPartView pylonPartView(
    const Pylon::CPylonDataComponent& original, const std::uint32_t ordinal)
{
    CameraStereoPartView view;
    if (!original.IsValid()) return view;
    view.valid = true; view.index = ordinal;
    view.data = original.GetData(); view.bytes = original.GetDataSize();
    view.width = original.GetWidth(); view.height = original.GetHeight();
    view.pixelType = original.GetPixelType(); view.padding = original.GetPaddingX();
    view.hasStride = original.GetStride(view.stride); view.paddingReported = true;
    view.componentType = static_cast<std::uint32_t>(original.GetComponentType());
    // CPylonDataComponent::GetSourceId returns zero when the device does
    // not supply source IDs. No availability flag distinguishes that
    // sentinel from an ID zero; do not invent a report in that case.
    if (const auto sourceId = original.GetSourceId(); sourceId != 0U)
        view.sourceId = sourceId;
    view.offsetX = original.GetOffsetX();
    view.offsetY = original.GetOffsetY();
    view.paddingY = original.GetPaddingY();
    return view;
}

[[nodiscard]] inline std::string pylonPartId(const CameraStereoPartView& part, const std::string_view role)
{
    // No ordinal was reported: use a compact local role key, never an
    // invented part ID. Known ordinal-based keys are unchanged.
    if (part.index == (std::numeric_limits<std::uint32_t>::max)())
        return "src-" + std::string(role);
    return "source-part-" + std::to_string(part.index);
}

[[nodiscard]] inline std::optional<GraphicsFrameBuilder::SourceComponent> retainPylonPart(
    GraphicsFrameBuilder& builder, const CameraStereoPartView& part,
    const PylonSourceLayoutScratch& scratch, const CameraCaptureFacts& capture,
    const std::string_view role,
    const PylonOriginalGeometry geometry = PylonOriginalGeometry::Unspecified)
{
    if (!part.data || !part.bytes) return std::nullopt;
    std::optional<GraphicsFrameBuilder::SourceComponent> retained;
    scratch.with(part, [&](const auto& layout) {
        retained.emplace(retainPylonSource(builder, layout, {{part.data, part.bytes}}, capture,
                                          part.orientation, pylonPartId(part, role), "Original component", geometry));
    });
    return retained;
}

} // namespace CameraAdapterDetail
