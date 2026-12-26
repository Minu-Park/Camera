#include "PylonGraphicsFrameAdapter.h"
#include "CaptureInfo.h"
#include "PackedImageRows.h"

#include <pylon/ImageFormatConverter.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <utility>

namespace {

struct Coord3DPoint
{
    float x;
    float y;
    float z;
};

using StereoParts = CameraStereoParts;

[[nodiscard]] CameraStereoPartView stereoPartView(const Pylon::CPylonDataComponent& part)
{
    CameraStereoPartView view;
    if (!part.IsValid()) return view;
    view.valid = true;
    view.data = part.GetData(); view.bytes = part.GetDataSize();
    view.width = part.GetWidth(); view.height = part.GetHeight();
    view.pixelType = part.GetPixelType(); view.padding = part.GetPaddingX();
    view.hasStride = part.GetStride(view.stride);
    view.index = (std::numeric_limits<std::uint32_t>::max)();
    return view;
}

[[nodiscard]] StereoParts stereoParts(const Pylon::CPylonDataContainer& container)
{
    StereoParts parts;
    for (std::size_t i = 0; i < container.GetDataComponentCount(); ++i) {
        auto part = container.GetDataComponent(i);
        if (!part.IsValid()) continue;
        switch (part.GetComponentType()) {
        case Pylon::ComponentType_Intensity: if (!parts.intensity.IsValid()) { parts.intensity = stereoPartView(part); parts.intensity.index = static_cast<std::uint32_t>(i); } break;
        case Pylon::ComponentType_Range: if (!parts.range.IsValid()) { parts.range = stereoPartView(part); parts.range.index = static_cast<std::uint32_t>(i); } break;
        case Pylon::ComponentType_Disparity: if (!parts.disparity.IsValid()) { parts.disparity = stereoPartView(part); parts.disparity.index = static_cast<std::uint32_t>(i); } break;
        default: break;
        }
    }
    return parts;
}

template <typename T>
[[nodiscard]] T stereoSample(const CameraStereoPartView& part, std::size_t stride,
                             std::size_t x, std::size_t y) noexcept
{
    T value{};
    const auto max = (std::numeric_limits<std::size_t>::max)();
    if (!part.data || !stride || y > max / stride || x > max / sizeof(T)) return value;
    const auto row = y * stride;
    const auto column = x * sizeof(T);
    if (column >= stride || row > max - column) return value;
    const auto offset = row + column;
    if (offset >= part.bytes) return value;
    std::memcpy(&value, static_cast<const std::uint8_t*>(part.data) + offset,
                (std::min)({sizeof(T), stride - column, part.bytes - offset}));
    return value;
}

/** @brief Fixed layout values of a source, copied without vendor strings or payload. */
struct ImageEvidenceContext
{
    std::uint64_t frameSequence = 0U;
    std::uint64_t pixelFormat = 0U;
    std::uint64_t reportedStride = 0U;
    std::uint64_t readableBytes = 0U;
    std::uint32_t width = 0U;
    std::uint32_t height = 0U;
};

[[nodiscard]] std::uint32_t boundedExtent(const std::uint64_t value) noexcept
{
    return static_cast<std::uint32_t>(
        std::min<std::uint64_t>(value, (std::numeric_limits<std::uint32_t>::max)()));
}

/** Records the first observed 2D failure; later fallback failures never replace it. */
void recordImageRejection(
    std::optional<PylonImageRejection>* rejection,
    const ImageEvidenceContext& context,
    const PylonImageRejection::Reason reason,
    const PylonImageRejection::Conversion conversion = PylonImageRejection::Conversion::None,
    const std::uint64_t effectiveStride = 0U,
    const std::uint64_t minimumRowBytes = 0U,
    const std::uint64_t requiredBytes = 0U)
{
    if (!rejection || *rejection) return;
    PylonImageRejection evidence;
    evidence.reason = reason;
    evidence.conversion = conversion;
    evidence.width = context.width;
    evidence.height = context.height;
    evidence.frameSequence = context.frameSequence;
    evidence.pixelFormat = context.pixelFormat;
    evidence.reportedStride = context.reportedStride;
    evidence.readableBytes = context.readableBytes;
    evidence.effectiveStride = effectiveStride;
    evidence.minimumRowBytes = minimumRowBytes;
    evidence.requiredBytes = requiredBytes;
    *rejection = std::move(evidence);
}

void applyFrameId(GraphicsFrameBuilder& builder, const CameraCaptureFacts& facts)
{
    if (!facts.frameId) return;
    builder.metadata().frameId = std::to_string(*facts.frameId);
    builder.metadata().frameIndex = *facts.frameId;
}

[[nodiscard]] bool isCancelled(const std::atomic<bool>* cancelled) noexcept
{
    return cancelled && cancelled->load(std::memory_order_acquire);
}

[[nodiscard]] GraphicsImagePixelFormat graphicsPixelFormat(
    const Pylon::EPixelType pixelType) noexcept
{
    switch (pixelType)
    {
    case Pylon::PixelType_Mono8:
    case Pylon::PixelType_Mono8signed:
        return GraphicsImagePixelFormat::Mono8;
    case Pylon::PixelType_Mono16:
        return GraphicsImagePixelFormat::Mono16;
    case Pylon::PixelType_RGB8packed:
        return GraphicsImagePixelFormat::RGB24;
    case Pylon::PixelType_BGR8packed:
        return GraphicsImagePixelFormat::BGR24;
    case Pylon::PixelType_RGBA8packed:
        return GraphicsImagePixelFormat::RGBA32;
    case Pylon::PixelType_BGRA8packed:
        return GraphicsImagePixelFormat::BGRA32;
    default:
        return GraphicsImagePixelFormat::Unknown;
    }
}

/** The GraphicsEngine image that takes the samples of a pylon type as they are. */
struct NativeFormat
{
    GraphicsImagePixelFormat format = GraphicsImagePixelFormat::Unknown;
    GraphicsImagePacking packing = GraphicsImagePacking::Packed;
    std::uint8_t monoBits = 0U; ///< Significant bits of a monochrome image; zero when they are not known.
};

[[nodiscard]] NativeFormat nativeFormat(const Pylon::EPixelType pixelType) noexcept
{
    using Format = GraphicsImagePixelFormat;
    using Packing = GraphicsImagePacking;
    switch (pixelType)
    {
    case Pylon::PixelType_YUV422packed: return {Format::YCbCr422_8_CbYCrY};
    case Pylon::PixelType_YUV422_YUYV_Packed: return {Format::YCbCr422_8};
    case Pylon::PixelType_Mono10: return {Format::Mono16, Packing::Packed, 10U};
    case Pylon::PixelType_Mono12: return {Format::Mono16, Packing::Packed, 12U};
    case Pylon::PixelType_Mono16: return {Format::Mono16, Packing::Packed, 16U};
    case Pylon::PixelType_BayerGR8: return {Format::BayerGR8};
    case Pylon::PixelType_BayerRG8: return {Format::BayerRG8};
    case Pylon::PixelType_BayerGB8: return {Format::BayerGB8};
    case Pylon::PixelType_BayerBG8: return {Format::BayerBG8};
    case Pylon::PixelType_BayerGR16: return {Format::BayerGR16};
    case Pylon::PixelType_BayerRG16: return {Format::BayerRG16};
    case Pylon::PixelType_BayerGB16: return {Format::BayerGB16};
    case Pylon::PixelType_BayerBG16: return {Format::BayerBG16};
    // Without "p" or "Packed" in its name, a type holds each sample in the low bits of a 16-bit word.
    case Pylon::PixelType_BayerGR10: return {Format::BayerGR10, Packing::LowBits};
    case Pylon::PixelType_BayerRG10: return {Format::BayerRG10, Packing::LowBits};
    case Pylon::PixelType_BayerGB10: return {Format::BayerGB10, Packing::LowBits};
    case Pylon::PixelType_BayerBG10: return {Format::BayerBG10, Packing::LowBits};
    case Pylon::PixelType_BayerGR12: return {Format::BayerGR12, Packing::LowBits};
    case Pylon::PixelType_BayerRG12: return {Format::BayerRG12, Packing::LowBits};
    case Pylon::PixelType_BayerGB12: return {Format::BayerGB12, Packing::LowBits};
    case Pylon::PixelType_BayerBG12: return {Format::BayerBG12, Packing::LowBits};
    // "p": samples without gaps, the lowest bit first.
    case Pylon::PixelType_Mono10p: return {Format::Mono10, Packing::Packed, 10U};
    case Pylon::PixelType_Mono12p: return {Format::Mono12, Packing::Packed, 12U};
    case Pylon::PixelType_BayerGR10p: return {Format::BayerGR10};
    case Pylon::PixelType_BayerRG10p: return {Format::BayerRG10};
    case Pylon::PixelType_BayerGB10p: return {Format::BayerGB10};
    case Pylon::PixelType_BayerBG10p: return {Format::BayerBG10};
    case Pylon::PixelType_BayerGR12p: return {Format::BayerGR12};
    case Pylon::PixelType_BayerRG12p: return {Format::BayerRG12};
    case Pylon::PixelType_BayerGB12p: return {Format::BayerGB12};
    case Pylon::PixelType_BayerBG12p: return {Format::BayerBG12};
    // "Packed" of GigE Vision: two samples in three bytes.
    case Pylon::PixelType_Mono10packed: return {Format::Mono10, Packing::PackedPairs, 10U};
    case Pylon::PixelType_Mono12packed: return {Format::Mono12, Packing::PackedPairs, 12U};
    case Pylon::PixelType_BayerGR12Packed: return {Format::BayerGR12, Packing::PackedPairs};
    case Pylon::PixelType_BayerRG12Packed: return {Format::BayerRG12, Packing::PackedPairs};
    case Pylon::PixelType_BayerGB12Packed: return {Format::BayerGB12, Packing::PackedPairs};
    case Pylon::PixelType_BayerBG12Packed: return {Format::BayerBG12, Packing::PackedPairs};
    default: return {graphicsPixelFormat(pixelType)};
    }
}

/**
 * Writes rows that start at a byte from an image whose rows follow each other without gaps, so that a row may
 * start inside a byte. Bytes that the source does not have become zero.
 */
void copyContinuousRows(std::uint8_t* const destination, const std::size_t destinationStride,
                        const std::size_t width, const std::size_t height, const NativeFormat& native,
                        const void* const source, const std::size_t sourceBytes) noexcept
{
    const auto* const input = static_cast<const std::uint8_t*>(source);
    const auto at = [=](const std::size_t index) { return index < sourceBytes ? unsigned{input[index]} : 0U; };
    const auto rowBits = width * static_cast<std::size_t>(
        GraphicsImageValidation::storedBitsPerPixel(native.format, native.packing));
    const auto rowBytes = (rowBits + 7U) / 8U;
    for (std::size_t y = 0; y < height; ++y) {
        auto* const row = destination + y * destinationStride;
        const auto firstBit = y * rowBits;
        auto from = firstBit / 8U;
        if (native.packing == GraphicsImagePacking::PackedPairs && firstBit % 24U != 0U) {
            // The row starts with the second sample of a pair, so each pair of it takes a half of two others:
            // the outer bytes hold the high bits, the halves of the middle one the low bits.
            from = firstBit / 24U * 3U;
            for (std::size_t to = 0; to < rowBytes; to += 3U, from += 3U) {
                row[to] = static_cast<std::uint8_t>(at(from + 2U));
                row[to + 1U] = static_cast<std::uint8_t>(at(from + 1U) >> 4U);
                if (to + 2U >= rowBytes) break;
                row[to + 1U] = static_cast<std::uint8_t>(row[to + 1U] | (at(from + 4U) & 0x0FU) << 4U);
                row[to + 2U] = static_cast<std::uint8_t>(at(from + 3U));
            }
        } else {
            const auto shift = static_cast<unsigned>(firstBit % 8U);
            for (std::size_t to = 0; to < rowBytes; ++to, ++from)
                row[to] = static_cast<std::uint8_t>((at(from) | at(from + 1U) << 8U) >> shift);
        }
        // The rest of the last byte belongs to the next row.
        if (rowBits % 8U != 0U) row[rowBytes - 1U] &= static_cast<std::uint8_t>((1U << (rowBits % 8U)) - 1U);
        std::memset(row + rowBytes, 0, destinationStride - rowBytes);
    }
}

[[nodiscard]] bool pylonStride(const Pylon::CPylonImage& image, int& stride,
                               std::uint64_t* reportedStride = nullptr)
{
    std::size_t strideBytes = 0U;
    if (!image.GetStride(strideBytes))
    {
        return false;
    }
    if (reportedStride) *reportedStride = strideBytes;
    if (strideBytes > static_cast<std::size_t>((std::numeric_limits<int>::max)()))
    {
        return false;
    }
    stride = static_cast<int>(strideBytes);
    return true;
}

constexpr std::size_t kIntMax = static_cast<std::size_t>((std::numeric_limits<int>::max)());
constexpr std::size_t kSizeMax = (std::numeric_limits<std::size_t>::max)();

// pylon exposes EPixelType, not the camera's own PixelFormat enum/namespace.
// Preserve the reported SDK code and attach only documented standard equivalences.
// See pylon PixelType.h and Basler Image Handling Support / EPixelType.
[[nodiscard]] std::optional<GraphicsFormatIdentity> pylonReportedFormat(Pylon::EPixelType type)
{
    if (type == Pylon::PixelType_Undefined) return std::nullopt;
    return GraphicsFormatIdentity{GraphicsFormatAuthority::Vendor,
        static_cast<std::uint32_t>(type), std::nullopt, "Basler.pylon.EPixelType"};
}

[[nodiscard]] std::optional<GraphicsFormatIdentity> standardPylonLayout(Pylon::EPixelType type)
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
    case Pylon::PixelType_YUV422packed:
    case Pylon::PixelType_YUV422_YUYV_Packed:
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

[[nodiscard]] GraphicsSampleComponentLayout pylonSourceLayout(
    const CameraStereoPartView& source)
{
    GraphicsSampleComponentLayout layout;
    layout.format = pylonReportedFormat(source.pixelType);
    layout.standardLayoutFormat = standardPylonLayout(source.pixelType);
    if (source.width && source.height)
        layout.extent = GraphicsSampleExtent{source.width, source.height};
    GraphicsSamplePartLayout part;
    part.extent = layout.extent;
    part.source.reportedWidth = source.width;
    part.source.reportedHeight = source.height;
    part.source.reportedXPadding = source.padding;
    if (source.index != (std::numeric_limits<std::uint32_t>::max)())
        part.source.partId = source.index;

    // GetStride is the actual byte distance between rows. For a continuous
    // packed image pylon deliberately reports no stride (ComputeStride).
    if (layout.extent && !Pylon::IsPlanar(source.pixelType) && !Pylon::IsYUVSemiplanar(source.pixelType)) {
        part.kind = GraphicsSampleStorageKind::Raster;
        if (source.hasStride && source.stride && source.stride <= kSizeMax / 8U
            && source.height - 1U <= (source.bytes - 1U) / source.stride)
            part.raster = GraphicsRasterLayout{GraphicsSampleRowBoundary::LinePadded, source.stride * 8U};
        else if (!source.hasStride && !source.padding && Pylon::IsPacked(source.pixelType))
            part.raster = GraphicsRasterLayout{GraphicsSampleRowBoundary::ImageContinuous, std::nullopt};
    }
    if (layout.standardLayoutFormat) {
        // Grouped GigE bytes are not little-endian scalar words or a PFNC bitstream.
        if (layout.standardLayoutFormat->authority == GraphicsFormatAuthority::GigEVision) {
            part.byteOrder = GraphicsSampleByteOrder::NotApplicable;
            part.bitOrder = GraphicsSampleBitOrder::NotApplicable;
        } else if (Pylon::IsPackedInLsbFormat(source.pixelType)) {
            part.byteOrder = GraphicsSampleByteOrder::NotApplicable;
            part.bitOrder = GraphicsSampleBitOrder::LeastSignificantFirst;
        } else if (const auto native = nativeFormat(source.pixelType);
                   native.packing == GraphicsImagePacking::LowBits
                   || native.format == GraphicsImagePixelFormat::Mono16
                   || native.format == GraphicsImagePixelFormat::BayerGR16
                   || native.format == GraphicsImagePixelFormat::BayerRG16
                   || native.format == GraphicsImagePixelFormat::BayerGB16
                   || native.format == GraphicsImagePixelFormat::BayerBG16) {
            // Pylon's unpacked word images (e.g. Mono12 from pylon Viewer)
            // have little-endian samples on the supported platforms.
            part.byteOrder = GraphicsSampleByteOrder::LittleEndian;
        } else {
            switch (source.pixelType) {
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
    layout.parts.push_back(std::move(part));
    return layout;
}

void retainPylonSource(GraphicsFrameBuilder& builder, const GraphicsSampleComponentLayout& layout,
                       const std::vector<GraphicsSamplePartSource>& parts, const CameraCaptureFacts& capture,
                       const std::optional<Pylon::EImageOrientation> orientation = std::nullopt)
{
    auto original = builder.addSourceComponent("source-image", layout, parts, "Original Image");
    CameraAdapterDetail::applyCapture(original.capture(), capture);
    if (orientation)
        original.capture().attributes.setInteger("Basler.pylon.ImageOrientation", static_cast<int>(*orientation));
}

void addPylonAlias(GraphicsFrameBuilder& builder, const CameraStereoPartView& part,
                   const CameraCaptureFacts& capture, std::uint64_t frameSequence)
{
    auto image = builder.addSourceImageView("image", "source-image", 0U, "Image");
    image->bitsPerPixel = GraphicsImageValidation::storedBitsPerPixel(image->pixelFormat, image->packing);
    image->declaredMonoSourceBits = nativeFormat(part.pixelType).monoBits;
    image->sourceFormat = static_cast<int>(part.pixelType);
    image->frameSequence = frameSequence;
    CameraAdapterDetail::applyCapture(image.capture(), capture);
}


/** Collects every Stereo part anomaly of one frame: the first one and the bounded per-frame list. */
struct StereoReport
{
    using Reason = PylonRangeRejection::Reason;
    std::optional<PylonRangeRejection>* first = nullptr;
    PylonFrameAnomalies* list = nullptr;
    std::uint64_t sequence = 0U;

    void add(const CameraStereoPartView& part, const Reason reason, const std::uint64_t minimumRow = 0U,
             const std::uint64_t effectiveStride = 0U, const std::uint64_t required = 0U) const
    {
        if (!first && !list) return;
        PylonRangeRejection evidence;
        evidence.reason = reason;
        evidence.affectedPart = part.index;
        evidence.width = boundedExtent(part.width);
        evidence.height = boundedExtent(part.height);
        evidence.frameSequence = sequence;
        evidence.pixelFormat = static_cast<std::uint64_t>(part.pixelType);
        evidence.reportedStride = part.hasStride ? part.stride : 0U;
        evidence.effectiveStride = effectiveStride;
        evidence.minimumRowBytes = minimumRow;
        evidence.readableBytes = part.bytes;
        evidence.requiredBytes = required;
        if (list) list->add(evidence);
        if (first && !*first) *first = evidence;
    }
};

/** Bytes a part needs to hold every row at its effective stride; saturates on overflow. */
[[nodiscard]] std::size_t stereoRequiredBytes(std::size_t rowBytes, std::size_t stride, std::size_t rows) noexcept
{
    if (!rows) return 0U;
    const auto last = (std::min)(rowBytes, stride);
    if (rows > 1U && stride > kSizeMax / (rows - 1U)) return kSizeMax;
    const auto lead = (rows - 1U) * stride;
    return last > kSizeMax - lead ? kSizeMax : lead + last;
}

/** SDK row pitch of a part: reported stride, else packed row plus padding. Zero falls back to the row size. */
[[nodiscard]] std::size_t stereoStride(const CameraStereoPartView& part, std::size_t rowBytes) noexcept
{
    std::size_t stride = rowBytes;
    if (part.hasStride) stride = part.stride;
    else if (part.padding <= kSizeMax - rowBytes) stride = rowBytes + part.padding;
    return stride ? stride : rowBytes;
}

/** Records the stride and truncation anomalies of a part; the copy that follows never reads past its bytes. */
void diagnoseStereoLayout(const StereoReport& report, const CameraStereoPartView& part,
                          std::size_t rowBytes, std::size_t stride, std::size_t rows)
{
    const auto required = stereoRequiredBytes(rowBytes, stride, rows);
    if (part.hasStride && part.stride < rowBytes)
        report.add(part, StereoReport::Reason::StrideBelowMinimum, rowBytes, stride, required);
    if (part.bytes < required)
        report.add(part, StereoReport::Reason::TruncatedData, rowBytes, stride, required);
}

[[nodiscard]] std::size_t stereoElementBytes(const Pylon::EPixelType type) noexcept
{
    switch (graphicsPixelFormat(type)) {
    case GraphicsImagePixelFormat::Mono8: return 1U;
    case GraphicsImagePixelFormat::Mono16: return 2U;
    case GraphicsImagePixelFormat::RGB24:
    case GraphicsImagePixelFormat::BGR24: return 3U;
    case GraphicsImagePixelFormat::RGBA32:
    case GraphicsImagePixelFormat::BGRA32: return 4U;
    default: break;
    }
    std::uint32_t bits = 0U;
    try { bits = Pylon::BitPerPixel(type); } catch (...) {}
    return bits != 0U && bits % 8U == 0U ? bits / 8U : 1U;
}

[[nodiscard]] GraphicsImagePixelFormat stereoFormatForBytes(const std::size_t bytes) noexcept
{
    switch (bytes) {
    case 2U: return GraphicsImagePixelFormat::Mono16;
    case 3U: return GraphicsImagePixelFormat::RGB24;
    case 4U: return GraphicsImagePixelFormat::Mono32;
    default: return GraphicsImagePixelFormat::Mono8;
    }
}

/** One planned image part: its own declared extent, format and effective source stride. */
struct StereoImagePlan
{
    bool present = false;
    bool degenerate = false;
    int width = 0, height = 0;
    std::size_t stride = 0U;
    std::size_t rowBytes = 0U;
    GraphicsImagePixelFormat format = GraphicsImagePixelFormat::Mono8;
};

/**
 * Plans a part as an image at its own width, height and element size. A format GE does not know
 * maps to the GE type with the same bytes per element, else to raw bytes. `because` names the
 * reason a range part is published as an image instead of a range, recorded once for the part.
 */
[[nodiscard]] StereoImagePlan planStereoImage(const CameraStereoPartView& part, const StereoReport& report,
    const PylonRangeRejection::Reason absentReason, const std::optional<PylonRangeRejection::Reason> because)
{
    using Reason = StereoReport::Reason;
    StereoImagePlan plan;
    if (!part.IsValid()) { report.add(part, absentReason); return plan; }
    if (!part.data || !part.bytes) { report.add(part, Reason::MissingData); return plan; }
    auto format = graphicsPixelFormat(part.pixelType);
    const bool unexpected = format == GraphicsImagePixelFormat::Unknown;
    const auto elementBytes = stereoElementBytes(part.pixelType);
    if (unexpected) format = stereoFormatForBytes(elementBytes);
    if (because) report.add(part, *because);
    else if (unexpected) report.add(part, Reason::UnsupportedFormat);

    std::size_t imageWidth = part.width;
    plan.degenerate = !part.width || !part.height || part.width > kIntMax || part.height > kIntMax;
    if (plan.degenerate) {
        report.add(part, Reason::InvalidDimensions);
        if (part.bytes > kIntMax) { report.add(part, Reason::SizeLimitExceeded); return plan; }
        format = GraphicsImagePixelFormat::Mono8; imageWidth = part.bytes;
        plan.height = 1;
    } else {
        plan.height = static_cast<int>(part.height);
        if (unexpected && elementBytes > 4U) {
            if (part.width > kIntMax / elementBytes) { report.add(part, Reason::SizeLimitExceeded); return plan; }
            imageWidth = part.width * elementBytes;
        }
    }
    const auto rowBytes = GraphicsImageValidation::minimumRowBytes(
        format, GraphicsImagePacking::Packed, static_cast<int>(imageWidth));
    if (!rowBytes || rowBytes > kIntMax || static_cast<std::size_t>(plan.height) > kSizeMax / rowBytes) {
        report.add(part, Reason::SizeLimitExceeded); return plan;
    }
    plan.format = format;
    plan.width = static_cast<int>(imageWidth);
    plan.rowBytes = rowBytes;
    plan.stride = plan.degenerate ? rowBytes : stereoStride(part, rowBytes);
    if (!plan.degenerate) diagnoseStereoLayout(report, part, rowBytes, plan.stride, part.height);
    plan.present = true;
    return plan;
}

[[nodiscard]] std::size_t mappedIndex(const int targetX, const int targetY, const int targetWidth,
                                      const int targetHeight, const int sourceWidth, const int sourceHeight) noexcept
{
    const int sourceX = std::min(sourceWidth - 1, targetX * sourceWidth / targetWidth);
    const int sourceY = std::min(sourceHeight - 1, targetY * sourceHeight / targetHeight);
    return static_cast<std::size_t>(sourceY) * static_cast<std::size_t>(sourceWidth)
         + static_cast<std::size_t>(sourceX);
}

enum class StereoRangeKind { None, Xyz, Depth, Disparity, Raw };

/** One planned range part: a range frame built from the samples, or the same bytes as a raw image. */
struct StereoRangePlan
{
    StereoRangeKind kind = StereoRangeKind::None;
    int width = 0, height = 0;
    std::size_t count = 0U, stride = 0U;
    StereoImagePlan raw;
    bool intensity = false, rgb = false;
};

struct StereoPlan
{
    StereoImagePlan image;
    StereoRangePlan range;
};

[[nodiscard]] bool depthCalibrated(const PylonScene3DProfile& profile) noexcept
{
    return std::isfinite(profile.coordinateScale) && profile.coordinateScale > 0.0
        && std::isfinite(profile.coordinateOffset)
        && std::isfinite(profile.focalLength) && profile.focalLength > 0.0
        && std::isfinite(profile.principalPointU) && std::isfinite(profile.principalPointV);
}

[[nodiscard]] PylonRangeRejection::Reason calibrationReason(const PylonScene3DProfile& profile) noexcept
{
    return profile.coordinateScale == 0.0 && profile.focalLength == 0.0 && profile.baseline == 0.0
        ? PylonRangeRejection::Reason::MissingCalibration : PylonRangeRejection::Reason::InvalidCalibration;
}

[[nodiscard]] StereoRangePlan planStereoRange(const CameraStereoPartView& part,
    const PylonScene3DProfile& profile, const bool ace, const StereoImagePlan& intensity,
    const CameraStereoPartView& intensityPart, const StereoReport& report)
{
    using Reason = StereoReport::Reason;
    StereoRangePlan plan;
    if (!part.IsValid()) { report.add(part, Reason::MissingRange); return plan; }
    if (!part.data || !part.bytes) { report.add(part, Reason::MissingData); return plan; }
    std::optional<Reason> because;
    const auto type = part.pixelType;
    if (type == Pylon::PixelType_Coord3D_ABC32f) {
        plan.kind = StereoRangeKind::Xyz;
        if (ace) report.add(part, Reason::UnsupportedFormat);
    } else if (type == Pylon::PixelType_Coord3D_C16) {
        if (ace) {
            if (profile.hasDisparityCalibration()) plan.kind = StereoRangeKind::Disparity;
            else because = calibrationReason(profile);
        } else {
            if (depthCalibrated(profile)) plan.kind = StereoRangeKind::Depth;
            else because = calibrationReason(profile);
        }
    } else {
        because = Reason::UnsupportedFormat;
    }
    const auto elementBytes = type == Pylon::PixelType_Coord3D_ABC32f ? sizeof(Coord3DPoint) : sizeof(std::uint16_t);
    if (plan.kind != StereoRangeKind::None) {
        const bool sound = part.width && part.height && part.width <= kIntMax && part.height <= kIntMax
            && part.height <= kSizeMax / part.width && part.width * part.height <= kSizeMax / sizeof(float) / 3U
            && part.width <= kSizeMax / elementBytes;
        if (!sound) {
            plan.kind = StereoRangeKind::None;
            because = std::nullopt;
        }
    }
    if (plan.kind == StereoRangeKind::None) {
        plan.raw = planStereoImage(part, report, Reason::MissingRange, because);
        if (plan.raw.present) plan.kind = StereoRangeKind::Raw;
        return plan;
    }
    plan.width = static_cast<int>(part.width); plan.height = static_cast<int>(part.height);
    plan.count = part.width * part.height;
    const auto rowBytes = part.width * elementBytes;
    plan.stride = stereoStride(part, rowBytes);
    if (intensity.present && !intensity.degenerate) {
        const auto imageType = intensityPart.pixelType;
        plan.intensity = imageType == Pylon::PixelType_Mono8 || imageType == Pylon::PixelType_Mono16;
        plan.rgb = imageType == Pylon::PixelType_RGB8packed || imageType == Pylon::PixelType_RGBA8packed;
    }
    diagnoseStereoLayout(report, part, rowBytes, plan.stride, part.height);
    return plan;
}

/** Plans every part; the range part reports first and needs the intensity layout for its channels. */
[[nodiscard]] StereoPlan planStereo(const StereoParts& parts,
    const PylonScene3DProfile& profile, const bool ace, const StereoReport& report)
{
    StereoPlan plan;
    const auto& rangePart = ace ? parts.disparity : parts.range;
    // The first plan of the intensity reports nothing, so that the range part reports first.
    const StereoReport quiet;
    const auto intensity = planStereoImage(parts.intensity, quiet, StereoReport::Reason::MissingData, std::nullopt);
    plan.range = planStereoRange(rangePart, profile, ace, intensity, parts.intensity, report);
    plan.image = planStereoImage(parts.intensity, report, StereoReport::Reason::MissingData, std::nullopt);
    return plan;
}

void fillIntensity(const CameraStereoPartView& part, const std::size_t stride, const int sourceWidth,
                   const int sourceHeight, const int width, const int height, float* out) noexcept
{
    const bool mono8 = part.pixelType == Pylon::PixelType_Mono8;
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x) {
            const auto index = mappedIndex(x, y, width, height, sourceWidth, sourceHeight);
            const auto sx = index % static_cast<std::size_t>(sourceWidth);
            const auto sy = index / static_cast<std::size_t>(sourceWidth);
            out[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x)] = mono8
                ? static_cast<float>(stereoSample<std::uint8_t>(part, stride, sx, sy))
                : static_cast<float>(stereoSample<std::uint16_t>(part, stride, sx, sy));
        }
}

void fillRgb(const CameraStereoPartView& part, const std::size_t stride, const int sourceWidth,
             const int sourceHeight, const int width, const int height, std::uint8_t* out) noexcept
{
    const std::size_t channels = part.pixelType == Pylon::PixelType_RGB8packed ? 3U : 4U;
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x) {
            const auto index = mappedIndex(x, y, width, height, sourceWidth, sourceHeight);
            const auto sx = index % static_cast<std::size_t>(sourceWidth);
            const auto sy = index / static_cast<std::size_t>(sourceWidth);
            const auto target = (static_cast<std::size_t>(y) * static_cast<std::size_t>(width)
                                 + static_cast<std::size_t>(x)) * 3U;
            for (std::size_t c = 0; c < 3U; ++c)
                out[target + c] = stereoSample<std::uint8_t>(part, stride, sx * channels + c, sy);
        }
}

[[nodiscard]] bool canPlaceStereoImageDirect(const StereoImagePlan& plan, const CameraStereoPartView& part) noexcept
{
    return !plan.degenerate && part.data != nullptr && part.bytes != 0U
        && plan.stride >= plan.rowBytes && plan.stride <= kIntMax
        && static_cast<std::size_t>(plan.height) <= kSizeMax / plan.stride;
}

/** Adds one planned image part; in-place sources stay zero-copy inside a fixed buffer. */
[[nodiscard]] GraphicsFrameBuilder::Image addStereoImage(
    GraphicsFrameBuilder& builder, const StereoImagePlan& plan, const CameraStereoPartView& part,
    const char* id, const char* label, const CameraCaptureFacts& capture, const std::uint64_t frameSequence)
{
    auto image = [&]() {
        if (canPlaceStereoImageDirect(plan, part)) {
            const std::size_t extent = plan.stride * static_cast<std::size_t>(plan.height);
            GraphicsImageSource source{
                part.data, plan.width, plan.height, plan.format,
                static_cast<int>(plan.stride), (std::min)(part.bytes, extent),
                GraphicsImageConversion::Copy, 0U};
            return builder.addImage(id, source, label, "primary");
        }
        return builder.addImage(id, plan.width, plan.height, plan.format, label, "primary");
    }();
    image->bitsPerPixel = GraphicsImageValidation::packedBitsPerPixel(plan.format);
    image->sourceFormat = static_cast<int>(part.pixelType);
    image->frameSequence = frameSequence;
    CameraAdapterDetail::applyCapture(image.capture(), capture);
    return image;
}

bool fillStereoImage(GraphicsFrameBuilder::Image& image, const StereoImagePlan& plan,
                     const CameraStereoPartView& part)
{
    if (canPlaceStereoImageDirect(plan, part)) return true;
    std::uint8_t* const destination = image.data();
    if (!destination) return false;
    CameraAdapterDetail::copyPackedRows(destination, plan.rowBytes,
        static_cast<std::size_t>(plan.height), part.data, part.bytes, plan.stride);
    return true;
}

} // namespace

bool PylonGraphicsFrameAdapter::convertImageViewToBuilder(
    const CameraStereoPartView& part,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* rejection,
    const std::atomic<bool>* cancelled) const
{
    ImageEvidenceContext evidence;
    evidence.frameSequence = frameSequence; evidence.width = boundedExtent(part.width);
    evidence.height = boundedExtent(part.height); evidence.readableBytes = part.bytes;
    evidence.pixelFormat = static_cast<std::uint64_t>(part.pixelType); evidence.reportedStride = part.stride;
    if (!part.data || !part.bytes) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::MissingBytes);
        return false;
    }
    if (isCancelled(cancelled)) return false;
    const auto sourceLayout = pylonSourceLayout(part);
    applyFrameId(builder, capture);
    retainPylonSource(builder, sourceLayout, {{part.data, part.bytes}}, capture, part.orientation);
    if (graphicsSourceCanAliasImage(sourceLayout, 0U, part.bytes)
        && part.orientation != Pylon::ImageOrientation_BottomUp) {
        addPylonAlias(builder, part, capture, frameSequence);
        return !isCancelled(cancelled);
    }
    const auto intMax = kIntMax;
    std::size_t imageWidth = part.width, imageHeight = part.height;
    const bool degenerate = !part.width || !part.height || part.width > intMax || part.height > intMax;
    if (degenerate) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::InvalidDimensions);
        if (part.bytes > intMax) {
            return false;
        }
        imageWidth = part.bytes; imageHeight = 1U;
    }
    // A Bayer image carries one raw sample per pixel. Its pattern passes through without a color conversion.
    auto native = degenerate ? NativeFormat{GraphicsImagePixelFormat::Mono8} : nativeFormat(part.pixelType);
    if (native.format == GraphicsImagePixelFormat::Unknown || part.pixelType == Pylon::PixelType_Mono8signed) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::UnsupportedFormat);
        return !isCancelled(cancelled); // retained source, no invented display interpretation
    }
    // The trailing unpaired sample cannot form a 4:2:2 macropixel. Keep the original source stride.
    const bool cropped422 = !degenerate && GraphicsImageValidation::requiresEvenWidth(native.format) && imageWidth % 2U != 0U;
    if (cropped422) --imageWidth;
    const auto rowBytes = GraphicsImageValidation::minimumRowBytes(
        native.format, native.packing, static_cast<int>(imageWidth));
    if (!rowBytes || rowBytes > intMax || imageHeight > kSizeMax / rowBytes) {
        return false;
    }
    std::size_t inputStride = part.hasStride ? part.stride : rowBytes + (cropped422 ? 2U : 0U);
    if (!part.hasStride && part.padding <= kSizeMax - inputStride)
        inputStride += part.padding;
    if (degenerate || inputStride == 0U) inputStride = rowBytes;
    // pylon knows no stride for an image whose rows do not end at a byte.
    const auto rowBits = imageWidth
        * static_cast<std::size_t>(GraphicsImageValidation::storedBitsPerPixel(native.format, native.packing));
    const bool continuousRows = !degenerate && !part.hasStride && part.padding == 0U && rowBits % 8U != 0U;
    const bool truncated = continuousRows
        ? part.bytes < imageHeight * (rowBits / 8U) + (imageHeight * (rowBits % 8U) + 7U) / 8U
        : imageHeight > part.bytes / inputStride;
    if (!degenerate && inputStride < rowBytes)
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::InvalidStride);
    else if (!degenerate && truncated)
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::TruncatedBytes);
    if (isCancelled(cancelled)) return false;
    auto image = builder.addImage("image",
        static_cast<int>(imageWidth), static_cast<int>(imageHeight), native.format, "Image", {}, 0, native.packing);
    image.descriptor().derivedFromSources.push_back({"source-image", 0U});
    image->bitsPerPixel = GraphicsImageValidation::storedBitsPerPixel(native.format, native.packing);
    image->declaredMonoSourceBits = native.monoBits;
    image->sourceFormat = static_cast<int>(part.pixelType);
    image->frameSequence = frameSequence;
    CameraAdapterDetail::applyCapture(image.capture(), capture);
    std::uint8_t* const destination = image.data();
    if (!destination) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::StorageRefused,
            PylonImageRejection::Conversion::Copy, rowBytes, rowBytes, rowBytes * imageHeight);
        return false;
    }
    if (continuousRows)
        copyContinuousRows(destination, static_cast<std::size_t>(image->stride), imageWidth, imageHeight,
                           native, part.data, part.bytes);
    else
        CameraAdapterDetail::copyPackedRows(destination, static_cast<std::size_t>(image->stride),
            imageHeight, part.data, part.bytes, inputStride);
    return !isCancelled(cancelled);
}

bool PylonGraphicsFrameAdapter::supportsDirectFixedBuffer(const Pylon::EPixelType pixelType) noexcept
{
    // Type capability only. Each actual result must still prove its exact
    // extent, row layout and length before it is declared on the builder.
    try {
        CameraStereoPartView sample;
        sample.width = 4U; sample.height = 2U; sample.pixelType = pixelType;
        sample.hasStride = Pylon::ComputeStride(sample.stride, pixelType, 4U);
        sample.bytes = Pylon::ComputeBufferSize(pixelType, 4U, 2U);
        if (!sample.bytes || !sample.hasStride) return false;
        return graphicsSourceCanAliasImage(pylonSourceLayout(sample), 0U, sample.bytes);
    } catch (...) {
        return false;
    }
}

bool PylonGraphicsFrameAdapter::addDirectImageToBuilder(
    const Pylon::CGrabResultPtr& result,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    const std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* rejection,
    const std::atomic<bool>* cancelled) const
{
    if (!result.IsValid() || !result->GrabSucceeded() || isCancelled(cancelled)) return false;
    const auto payloadType = result->GetPayloadType();
    if (payloadType != Pylon::PayloadType_Image && payloadType != Pylon::PayloadType_ChunkData) return false;
    CameraStereoPartView part;
    part.valid = true; part.data = result->GetBuffer(); part.bytes = result->GetImageSize();
    part.width = result->GetWidth(); part.height = result->GetHeight();
    part.pixelType = result->GetPixelType(); part.padding = result->GetPaddingX();
    part.hasStride = result->GetStride(part.stride);
    if (!part.data || !part.bytes || part.bytes > result->GetBufferSize() || !part.width || !part.height)
        return false;
    const auto layout = pylonSourceLayout(part);
    if (!graphicsSourceCanAliasImage(layout, 0U, part.bytes)) return false;
    applyFrameId(builder, capture);
    retainPylonSource(builder, layout, {{part.data, part.bytes}}, capture);
    addPylonAlias(builder, part, capture, frameSequence);
    (void)rejection;
    return !isCancelled(cancelled);
}

bool PylonGraphicsFrameAdapter::convertGraphicsImageToBuilder(
    const Pylon::CPylonImage& image,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* rejection,
    const std::atomic<bool>* cancelled) const
{
    const auto asView = [&]() {
        CameraStereoPartView part;
        part.data = image.GetBuffer(); part.bytes = image.GetImageSize();
        part.width = image.GetWidth(); part.height = image.GetHeight();
        part.pixelType = image.GetPixelType(); part.valid = true;
        part.hasStride = image.GetStride(part.stride); part.padding = image.GetPaddingX();
        part.orientation = image.GetOrientation();
        return convertImageViewToBuilder(part, builder, capture, frameSequence, rejection, cancelled);
    };
    // Only an image with separate color planes needs a conversion; any other keeps the samples of the sensor.
    const auto sourceType = image.GetPixelType();
    if (sourceType != Pylon::PixelType_RGB8planar) return asView();
    ImageEvidenceContext evidence;
    evidence.frameSequence = frameSequence;
    evidence.pixelFormat = static_cast<std::uint64_t>(image.GetPixelType());
    evidence.width = boundedExtent(image.GetWidth());
    evidence.height = boundedExtent(image.GetHeight());
    evidence.readableBytes = image.GetImageSize();
    int reportedStride = 0;
    (void)pylonStride(image, reportedStride, rejection ? &evidence.reportedStride : nullptr);
    if (!image.GetBuffer() || image.GetImageSize() == 0U || image.GetWidth() == 0U
        || image.GetHeight() == 0U
        || image.GetWidth() >= kIntMax
        || image.GetHeight() >= kIntMax)
    {
        return asView();
    }
    if (!Pylon::CImageFormatConverter::IsSupportedInputFormat(sourceType)) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::UnsupportedFormat);
        return asView();
    }
    constexpr auto convertedFormat = GraphicsImagePixelFormat::BGR24;
    const auto rowBytes = GraphicsImageValidation::minimumRowBytes(
        convertedFormat, GraphicsImagePacking::Packed, static_cast<int>(image.GetWidth()));
    Pylon::CImageFormatConverter converter;
    converter.OutputPixelFormat = Pylon::PixelType_BGR8packed;
    std::size_t conversionSize = 0U;
    try {
        conversionSize = converter.GetBufferSizeForConversion(sourceType, image.GetWidth(), image.GetHeight());
    } catch (const Pylon::GenericException&) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::UnsupportedConversion);
        return asView();
    }
    if (!rowBytes || conversionSize == 0U || conversionSize % image.GetHeight() != 0U
        || conversionSize / image.GetHeight() > kIntMax)
    {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::InvalidStride);
        return asView();
    }
    const auto conversionStride = conversionSize / image.GetHeight();
    if (conversionStride < rowBytes) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::StrideBelowMinimum,
            PylonImageRejection::Conversion::Copy, conversionStride, rowBytes,
            rowBytes * evidence.height);
        return asView();
    }
    if (isCancelled(cancelled)) return false;
    applyFrameId(builder, capture);
    CameraStereoPartView original;
    original.data = image.GetBuffer(); original.bytes = image.GetImageSize();
    original.width = image.GetWidth(); original.height = image.GetHeight();
    original.pixelType = sourceType; original.padding = image.GetPaddingX();
    auto layout = pylonSourceLayout(original);
    std::vector<GraphicsSamplePartSource> sourceParts;
    std::vector<GraphicsSamplePartLayout> planeLayouts;
    // CPylonImage::GetPlane creates a reference to the same image buffer.
    std::size_t total = 0U;
    for (std::size_t index = 0; index < Pylon::PlaneCount(sourceType); ++index) {
        auto plane = image.GetPlane(index);
        CameraStereoPartView view;
        view.data = plane.GetBuffer(); view.bytes = plane.GetImageSize();
        view.width = plane.GetWidth(); view.height = plane.GetHeight();
        view.pixelType = plane.GetPixelType(); view.padding = plane.GetPaddingX();
        view.hasStride = plane.GetStride(view.stride);
        if (!view.data || !view.bytes || view.bytes > original.bytes - total
            || view.data != static_cast<const std::uint8_t*>(original.data) + total) break;
        auto planeLayout = pylonSourceLayout(view);
        auto& partLayout = planeLayout.parts.front();
        partLayout.format = planeLayout.format;
        partLayout.standardLayoutFormat = planeLayout.standardLayoutFormat;
        planeLayouts.push_back(std::move(partLayout));
        sourceParts.push_back({view.data, view.bytes});
        total += view.bytes;
    }
    if (total == original.bytes) {
        layout.parts = std::move(planeLayouts);
    } else {
        // No invented plane offsets; retain the entire original readable payload.
        sourceParts = {{original.data, original.bytes}};
    }
    retainPylonSource(builder, layout, sourceParts, capture, image.GetOrientation());
    auto out = builder.addImage("image",
        static_cast<int>(image.GetWidth()), static_cast<int>(image.GetHeight()), convertedFormat, "Image");
    out.descriptor().derivedFromSources.push_back({"source-image", std::nullopt});
    out->bitsPerPixel = GraphicsImageValidation::packedBitsPerPixel(convertedFormat);
    out->sourceFormat = static_cast<int>(image.GetPixelType());
    out->frameSequence = frameSequence;
    CameraAdapterDetail::applyCapture(out.capture(), capture);
    std::uint8_t* const destination = out.data();
    if (!destination) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::StorageRefused,
            PylonImageRejection::Conversion::Copy, rowBytes, rowBytes, rowBytes * evidence.height);
        return false;
    }
    const auto destinationBytes = rowBytes * image.GetHeight();
    try {
        converter.Convert(destination, destinationBytes, image.GetBuffer(), image.GetImageSize(), sourceType,
                          image.GetWidth(), image.GetHeight(), image.GetPaddingX(), image.GetOrientation());
    } catch (const Pylon::GenericException&) {
        // A black image is published instead of half a conversion, and the failure is counted.
        std::memset(destination, 0, destinationBytes);
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::UnsupportedConversion);
    }
    return !isCancelled(cancelled);
}

bool PylonGraphicsFrameAdapter::convertStereoPartsToBuilder(
    const CameraStereoParts& parts,
    const PylonScene3DProfile& profile,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    std::uint64_t frameSequence,
    std::optional<PylonRangeRejection>* rangeRejection,
    const std::atomic<bool>* cancelled,
    PylonFrameAnomalies* anomalies) const
{
    const bool ace = profile.family == PylonScene3DProfile::DeviceFamily::StereoAce;
    if (!ace && profile.family != PylonScene3DProfile::DeviceFamily::StereoMini) {
        return false;
    }
    StereoReport report;
    report.first = rangeRejection; report.list = anomalies; report.sequence = frameSequence;
    const StereoPlan plan = planStereo(parts, profile, ace, report);
    // Nothing is published only when every part is empty.
    if (!plan.image.present && plan.range.kind == StereoRangeKind::None) return false;
    if (isCancelled(cancelled)) return false;
    applyFrameId(builder, capture);
    std::optional<GraphicsFrameBuilder::Image> imageHandle, rawHandle;
    if (plan.image.present) {
        imageHandle = addStereoImage(builder, plan.image, parts.intensity, "image", "Image", capture, frameSequence);
        imageHandle->descriptor().registration = GraphicsImageRegistration::Unregistered;
    }
    const auto& range = plan.range;
    const auto& part = ace ? parts.disparity : parts.range;
    std::optional<GraphicsFrameBuilder::Range> rangeHandle;
    if (range.kind == StereoRangeKind::Raw) {
        rawHandle = addStereoImage(builder, range.raw, part, "range-raw", "Range", capture, frameSequence);
    } else if (range.kind != StereoRangeKind::None) {
        GraphicsRangeChannel channels = GraphicsRangeChannel::XY | GraphicsRangeChannel::ValidMask;
        if (range.intensity) channels |= GraphicsRangeChannel::Intensity;
        if (range.rgb) channels |= GraphicsRangeChannel::Rgb;
        rangeHandle = builder.addRange("range", range.width, range.height, channels, "Range", "primary");
        CameraAdapterDetail::applyCapture(rangeHandle->capture(), capture);
    }
    if (isCancelled(cancelled)) return false;
    bool storageFailed = false;
    if (imageHandle && !fillStereoImage(*imageHandle, plan.image, parts.intensity)) storageFailed = true;
    if (rawHandle && !fillStereoImage(*rawHandle, range.raw, part)) storageFailed = true;
    if (range.kind == StereoRangeKind::Raw) return rawHandle.has_value() && !storageFailed && !isCancelled(cancelled);
    if (range.kind == StereoRangeKind::None) return imageHandle.has_value() && !storageFailed && !isCancelled(cancelled);
    if (storageFailed) return false;
    const bool xyz = range.kind == StereoRangeKind::Xyz;
    float* const xv = rangeHandle->x(); float* const yv = rangeHandle->y(); float* const zv = rangeHandle->z();
    std::uint8_t* const mv = rangeHandle->validMask();
    if (!xv || !yv || !zv) return false;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const auto width = static_cast<std::size_t>(range.width);
    // The principal point of a disparity image counts from the corner of the first pixel, and the point of a
    // pixel lies on the ray through its center.
    const double center = range.kind == StereoRangeKind::Disparity ? 0.5 : 0.0;
    for (std::size_t y = 0; y < static_cast<std::size_t>(range.height); ++y)
        for (std::size_t x = 0; x < width; ++x) {
            const auto index = y * width + x;
            if (xyz) {
                const auto point = stereoSample<Coord3DPoint>(part, range.stride, x, y);
                xv[index] = point.x; yv[index] = point.y; zv[index] = point.z;
                if (mv) mv[index] = std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)
                    && point.z > 0.0F ? 1U : 0U;
                continue;
            }
            const auto raw = stereoSample<std::uint16_t>(part, range.stride, x, y);
            const double scaled = static_cast<double>(raw) * profile.coordinateScale + profile.coordinateOffset;
            const double depth = range.kind == StereoRangeKind::Disparity
                ? 1000.0 * profile.baseline * profile.focalLength / scaled : scaled;
            if (raw == 0U || scaled <= 0.0 || !std::isfinite(depth) || depth <= 0.0) {
                xv[index] = nan; yv[index] = nan; zv[index] = nan;
                if (mv) mv[index] = 0U;
                continue;
            }
            const float z = static_cast<float>(depth);
            xv[index] = static_cast<float>((static_cast<double>(x) + center - profile.principalPointU) * z / profile.focalLength);
            yv[index] = static_cast<float>((static_cast<double>(y) + center - profile.principalPointV) * z / profile.focalLength);
            zv[index] = z;
            if (mv) mv[index] = 1U;
        }
    const auto& intensityPart = parts.intensity;
    const auto sourceWidth = static_cast<int>(intensityPart.width);
    const auto sourceHeight = static_cast<int>(intensityPart.height);
    const auto intensityStride = stereoStride(intensityPart,
        intensityPart.width * stereoElementBytes(intensityPart.pixelType));
    if (range.intensity) {
        fillIntensity(intensityPart, intensityStride, sourceWidth, sourceHeight,
                      range.width, range.height, rangeHandle->intensity());
    }
    if (range.rgb)
        fillRgb(intensityPart, intensityStride, sourceWidth, sourceHeight,
                range.width, range.height, rangeHandle->rgb());
    RangeFrame& frame = **rangeHandle;
    frame.lengthUnit = GraphicsLengthUnit::Millimeter;
    frame.xyCoordinateMode = RangeFrameXYCoordinateMode::ExplicitXY;
    const auto describe = [](MeasurementFieldDescriptor& field, const char* id, const char* name,
                             const char* unit, const MeasurementValueDomain domain, const std::uint8_t bits) {
        field.id.assign(id); field.displayName.assign(name); field.unitSymbol.assign(unit);
        field.domain = domain; field.sampleKind = MeasurementSampleKind::GridSample; field.bitsPerSample = bits;
    };
    if (xyz) describe(frame.rangeField, "basler.xyz.z-coordinate", "Z coordinate", "mm",
                      MeasurementValueDomain::Calibrated, 32U);
    else describe(frame.rangeField, ace ? "basler.stereo-ace.depth" : "basler.depth", "Depth", "mm",
                  MeasurementValueDomain::Calibrated, 16U);
    describe(frame.intensityField, ace ? "basler.stereo-ace.intensity" : "basler.intensity", "Intensity", "",
             MeasurementValueDomain::Native, 0U);
    frame.sensorType.assign(ace ? "Basler Stereo ace" : "Basler Stereo mini");
    frame.intensityBits = 0U;
    if (range.intensity) {
        frame.intensityBits = intensityPart.pixelType == Pylon::PixelType_Mono8 ? 8U : 16U;
        frame.intensityField.bitsPerSample = frame.intensityBits;
    }
    if (!ace) {
        InitialView3D view;
        view.lookDirection = {0.0, 0.0, 1.0};
        view.viewUp = {0.0, -1.0, 0.0};
        view.parallelProjection = false;
        view.distanceScale = 1.15;
        rangeHandle->initialView() = view;
    }
    // Stereo ace computes its range on the pixel grid of its color image.
    const auto imageFormat = graphicsPixelFormat(intensityPart.pixelType);
    const bool colorImage = imageFormat == GraphicsImagePixelFormat::RGB24 || imageFormat == GraphicsImagePixelFormat::BGR24
        || imageFormat == GraphicsImagePixelFormat::RGBA32 || imageFormat == GraphicsImagePixelFormat::BGRA32;
    if (ace && colorImage && plan.image.present && imageHandle) {
        auto& descriptor = imageHandle->descriptor();
        descriptor.registeredResourceId = "range";
        descriptor.registration = GraphicsImageRegistration::RegisteredToRange;
    }
    return !isCancelled(cancelled);
}

bool PylonGraphicsFrameAdapter::convertGraphicsFrameToBuilder(
    const Pylon::CPylonDataContainer& container,
    const PylonScene3DProfile& profile,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* imageRejection,
    std::optional<PylonRangeRejection>* rangeRejection,
    const std::atomic<bool>* cancelled,
    PylonFrameAnomalies* anomalies) const
{
    bool added = false;
    switch (profile.family)
    {
    case PylonScene3DProfile::DeviceFamily::Blaze:
        applyFrameId(builder, capture);
        added = _blazeAdapter.convertGraphicsFrameToBuilder(
            container, builder, &capture, frameSequence, rangeRejection, anomalies);
        break;
    case PylonScene3DProfile::DeviceFamily::StereoMini:
    case PylonScene3DProfile::DeviceFamily::StereoAce:
        added = convertStereoPartsToBuilder(stereoParts(container), profile, builder, capture,
            frameSequence, rangeRejection, cancelled, anomalies);
        break;
    case PylonScene3DProfile::DeviceFamily::Image2D:
        break;
    }

    const auto partCount = boundedExtent(container.GetDataComponentCount());
    const auto annotate = [&](PylonRangeRejection& evidence) {
        evidence.frameRetained = added;
        evidence.imageRetained = false;
        evidence.rangeRetained = false;
        evidence.partCount = partCount;
    };
    (void)added;
    if (rangeRejection && *rangeRejection) annotate(**rangeRejection);
    if (anomalies)
        for (std::size_t i = 0; i < anomalies->count; ++i) annotate(anomalies->entries[i]);
    return added;
}

namespace {

[[nodiscard]] std::optional<GraphicsFrame> publishBuilder(
    GraphicsFrameBuilder& builder, const bool added, const std::atomic<bool>* cancelled,
    GraphicsFrameError* storageError)
{
    if (isCancelled(cancelled)) {
        if (storageError) *storageError = GraphicsFrameError::Disconnected;
        return std::nullopt;
    }
    auto published = builder.publish();
    if (!published) {
        if (storageError) *storageError = published.error();
        return std::nullopt;
    }
    if (!added) {
        if (storageError && *storageError == GraphicsFrameError::None)
            *storageError = GraphicsFrameError::InvalidInput;
        return std::nullopt;
    }
    return std::move(published).value();
}

} // namespace

std::optional<GraphicsFrame> PylonGraphicsFrameAdapter::convertGraphicsImageFrame(
    const Pylon::CPylonImage& image,
    const CameraCaptureFacts& capture,
    GraphicsFrameContextSource& contextSource,
    std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* rejection,
    GraphicsFrameError* storageError,
    const std::atomic<bool>* cancelled) const
{
    GraphicsFrameBuilder builder(contextSource);
    const bool added = convertGraphicsImageToBuilder(image, builder, capture, frameSequence, rejection, cancelled);
    return publishBuilder(builder, added, cancelled, storageError);
}

std::optional<GraphicsFrame> PylonGraphicsFrameAdapter::convertGraphicsFrame(
    const Pylon::CPylonDataContainer& container,
    const CameraCaptureFacts& capture,
    const PylonScene3DProfile& profile,
    GraphicsFrameContextSource& contextSource,
    std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* imageRejection,
    std::optional<PylonRangeRejection>* rangeRejection,
    GraphicsFrameError* storageError,
    const std::atomic<bool>* cancelled,
    PylonFrameAnomalies* anomalies) const
{
    GraphicsFrameBuilder builder(contextSource);
    const bool added = convertGraphicsFrameToBuilder(container, profile, builder, capture,
        frameSequence, imageRejection, rangeRejection, cancelled, anomalies);
    return publishBuilder(builder, added, cancelled, storageError);
}

std::optional<GraphicsFrame> PylonGraphicsFrameAdapter::convertStereoParts(
    const CameraStereoParts& parts,
    const PylonScene3DProfile& profile,
    GraphicsFrameContextSource& contextSource,
    std::uint64_t frameSequence,
    std::optional<PylonRangeRejection>* rangeRejection,
    GraphicsFrameError* storageError,
    const std::atomic<bool>* cancelled,
    PylonFrameAnomalies* anomalies) const
{
    GraphicsFrameBuilder builder(contextSource);
    const bool added = convertStereoPartsToBuilder(parts, profile, builder, {}, frameSequence,
        rangeRejection, cancelled, anomalies);
    return publishBuilder(builder, added, cancelled, storageError);
}

std::optional<GraphicsFrame> PylonGraphicsFrameAdapter::convertImageViewFrame(
    const CameraStereoPartView& part,
    GraphicsFrameContextSource& contextSource,
    std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* rejection,
    GraphicsFrameError* storageError,
    const std::atomic<bool>* cancelled) const
{
    GraphicsFrameBuilder builder(contextSource);
    const bool added = convertImageViewToBuilder(part, builder, {}, frameSequence, rejection, cancelled);
    return publishBuilder(builder, added, cancelled, storageError);
}
