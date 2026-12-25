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

[[nodiscard]] bool shouldConvertToMono16(const Pylon::EPixelType pixelType)
{
    switch (pixelType)
    {
    case Pylon::PixelType_Mono10:
    case Pylon::PixelType_Mono10packed:
    case Pylon::PixelType_Mono10p:
    case Pylon::PixelType_Mono12:
    case Pylon::PixelType_Mono12packed:
    case Pylon::PixelType_Mono12p:
        return true;
    default:
        return false;
    }
}

/** The monochrome type that packs its samples like a packed Bayer type, and the pattern of that type. */
struct PackedBayer
{
    Pylon::EPixelType monoType = Pylon::PixelType_Undefined;
    GraphicsImagePixelFormat format = GraphicsImagePixelFormat::Unknown;
};

[[nodiscard]] std::optional<PackedBayer> packedBayer(const Pylon::EPixelType pixelType) noexcept
{
    using Format = GraphicsImagePixelFormat;
    switch (pixelType)
    {
    case Pylon::PixelType_BayerGR10p: return PackedBayer{Pylon::PixelType_Mono10p, Format::BayerGR10};
    case Pylon::PixelType_BayerRG10p: return PackedBayer{Pylon::PixelType_Mono10p, Format::BayerRG10};
    case Pylon::PixelType_BayerGB10p: return PackedBayer{Pylon::PixelType_Mono10p, Format::BayerGB10};
    case Pylon::PixelType_BayerBG10p: return PackedBayer{Pylon::PixelType_Mono10p, Format::BayerBG10};
    case Pylon::PixelType_BayerGR12p: return PackedBayer{Pylon::PixelType_Mono12p, Format::BayerGR12};
    case Pylon::PixelType_BayerRG12p: return PackedBayer{Pylon::PixelType_Mono12p, Format::BayerRG12};
    case Pylon::PixelType_BayerGB12p: return PackedBayer{Pylon::PixelType_Mono12p, Format::BayerGB12};
    case Pylon::PixelType_BayerBG12p: return PackedBayer{Pylon::PixelType_Mono12p, Format::BayerBG12};
    case Pylon::PixelType_BayerGR12Packed: return PackedBayer{Pylon::PixelType_Mono12packed, Format::BayerGR12};
    case Pylon::PixelType_BayerRG12Packed: return PackedBayer{Pylon::PixelType_Mono12packed, Format::BayerRG12};
    case Pylon::PixelType_BayerGB12Packed: return PackedBayer{Pylon::PixelType_Mono12packed, Format::BayerGB12};
    case Pylon::PixelType_BayerBG12Packed: return PackedBayer{Pylon::PixelType_Mono12packed, Format::BayerBG12};
    default: return std::nullopt;
    }
}

[[nodiscard]] std::uint8_t monoSourceBits(const Pylon::EPixelType pixelType) noexcept
{
    switch (pixelType)
    {
    case Pylon::PixelType_Mono10:
    case Pylon::PixelType_Mono10packed:
    case Pylon::PixelType_Mono10p:
        return 10U;
    case Pylon::PixelType_Mono12:
    case Pylon::PixelType_Mono12packed:
    case Pylon::PixelType_Mono12p:
        return 12U;
    case Pylon::PixelType_Mono16:
        return 16U;
    default:
        return 0U;
    }
}

constexpr std::size_t kIntMax = static_cast<std::size_t>((std::numeric_limits<int>::max)());
constexpr std::size_t kSizeMax = (std::numeric_limits<std::size_t>::max)();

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
    const auto rowBytes = GraphicsImageValidation::minimumRowBytes(format, static_cast<int>(imageWidth));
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
    auto format = degenerate ? GraphicsImagePixelFormat::Mono8 : graphicsPixelFormat(part.pixelType);
    bool wordAlignedBayer = false;
    if (format == GraphicsImagePixelFormat::Unknown) {
        // A 2D Bayer image carries one raw sample per pixel, not monochrome.
        // Pass its CFA through without invoking the pylon color converter.
        switch (part.pixelType) {
        case Pylon::PixelType_BayerGR8: format = GraphicsImagePixelFormat::BayerGR8; break;
        case Pylon::PixelType_BayerRG8: format = GraphicsImagePixelFormat::BayerRG8; break;
        case Pylon::PixelType_BayerGB8: format = GraphicsImagePixelFormat::BayerGB8; break;
        case Pylon::PixelType_BayerBG8: format = GraphicsImagePixelFormat::BayerBG8; break;
        case Pylon::PixelType_BayerGR16: format = GraphicsImagePixelFormat::BayerGR16; break;
        case Pylon::PixelType_BayerRG16: format = GraphicsImagePixelFormat::BayerRG16; break;
        case Pylon::PixelType_BayerGB16: format = GraphicsImagePixelFormat::BayerGB16; break;
        case Pylon::PixelType_BayerBG16: format = GraphicsImagePixelFormat::BayerBG16; break;
        case Pylon::PixelType_BayerGR10: format = GraphicsImagePixelFormat::BayerGR10; wordAlignedBayer = true; break;
        case Pylon::PixelType_BayerRG10: format = GraphicsImagePixelFormat::BayerRG10; wordAlignedBayer = true; break;
        case Pylon::PixelType_BayerGB10: format = GraphicsImagePixelFormat::BayerGB10; wordAlignedBayer = true; break;
        case Pylon::PixelType_BayerBG10: format = GraphicsImagePixelFormat::BayerBG10; wordAlignedBayer = true; break;
        case Pylon::PixelType_BayerGR12: format = GraphicsImagePixelFormat::BayerGR12; wordAlignedBayer = true; break;
        case Pylon::PixelType_BayerRG12: format = GraphicsImagePixelFormat::BayerRG12; wordAlignedBayer = true; break;
        case Pylon::PixelType_BayerGB12: format = GraphicsImagePixelFormat::BayerGB12; wordAlignedBayer = true; break;
        case Pylon::PixelType_BayerBG12: format = GraphicsImagePixelFormat::BayerBG12; wordAlignedBayer = true; break;
        default: {
            std::uint32_t bits = 0U;
            try { bits = Pylon::BitPerPixel(part.pixelType); } catch (const Pylon::GenericException&) {}
            switch (bits) {
            case 16U: format = GraphicsImagePixelFormat::Mono16; break;
            case 24U: format = GraphicsImagePixelFormat::RGB24; break;
            case 32U: format = GraphicsImagePixelFormat::Mono32; break;
            default: format = GraphicsImagePixelFormat::Mono8; break;
            }
            recordImageRejection(rejection, evidence, PylonImageRejection::Reason::UnsupportedFormat);
            break;
        }
        }
    }
    // Non-packed pylon Bayer10/12 stores each sample in a 16-bit little-endian word, wider than
    // the packed row that the builder plans for the CFA format.
    const auto rowBytes = wordAlignedBayer ? 2U * imageWidth
        : GraphicsImageValidation::minimumRowBytes(format, static_cast<int>(imageWidth));
    if (!rowBytes || rowBytes > intMax || imageHeight > kSizeMax / rowBytes) {
        return false;
    }
    std::size_t inputStride = part.hasStride ? part.stride : rowBytes;
    if (!part.hasStride && part.padding <= kSizeMax - rowBytes)
        inputStride += part.padding;
    if (degenerate || inputStride == 0U) inputStride = rowBytes;
    if (!degenerate && inputStride < rowBytes)
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::InvalidStride);
    else if (!degenerate && inputStride && imageHeight > part.bytes / inputStride)
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::TruncatedBytes);
    if (isCancelled(cancelled)) return false;
    applyFrameId(builder, capture);
    auto image = builder.addImage("image",
        static_cast<int>(imageWidth), static_cast<int>(imageHeight), format, "Image", {}, static_cast<int>(rowBytes));
    if (wordAlignedBayer) {
        image->bitsPerPixel = 16;
        image->bitAlignment = GraphicsImageBitAlignment::LeastSignificant;
    } else {
        image->bitsPerPixel = GraphicsImageValidation::packedBitsPerPixel(format);
    }
    image->sourceFormat = static_cast<int>(part.pixelType);
    image->frameSequence = frameSequence;
    CameraAdapterDetail::applyCapture(image.capture(), capture);
    std::uint8_t* const destination = image.data();
    if (!destination) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::StorageRefused,
            PylonImageRejection::Conversion::Copy, rowBytes, rowBytes, rowBytes * imageHeight);
        return false;
    }
    CameraAdapterDetail::copyPackedRows(destination, static_cast<std::size_t>(image->stride),
        imageHeight, part.data, part.bytes, inputStride);
    return !isCancelled(cancelled);
}

bool PylonGraphicsFrameAdapter::supportsDirectFixedBuffer(const Pylon::EPixelType pixelType) noexcept
{
    switch (pixelType)
    {
    case Pylon::PixelType_Mono8:
    case Pylon::PixelType_Mono8signed:
    case Pylon::PixelType_Mono10:
    case Pylon::PixelType_Mono12:
    case Pylon::PixelType_Mono16:
    case Pylon::PixelType_RGB8packed:
    case Pylon::PixelType_BGR8packed:
    case Pylon::PixelType_RGBA8packed:
    case Pylon::PixelType_BGRA8packed:
    case Pylon::PixelType_BayerGR8:
    case Pylon::PixelType_BayerRG8:
    case Pylon::PixelType_BayerGB8:
    case Pylon::PixelType_BayerBG8:
    case Pylon::PixelType_BayerGR16:
    case Pylon::PixelType_BayerRG16:
    case Pylon::PixelType_BayerGB16:
    case Pylon::PixelType_BayerBG16:
        return true;
    default:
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
    const auto pixelType = result->GetPixelType();
    if (!supportsDirectFixedBuffer(pixelType)) return false;

    const void* const buffer = result->GetBuffer();
    const std::uint32_t width = result->GetWidth();
    const std::uint32_t height = result->GetHeight();
    const std::size_t imageBytes = result->GetImageSize();
    if (!buffer || width == 0U || height == 0U || imageBytes == 0U
        || width > kIntMax || height > kIntMax)
    {
        return false;
    }

    GraphicsImagePixelFormat format = graphicsPixelFormat(pixelType);
    bool wordAlignedLsb = false;
    std::uint8_t sampleBits = 0U;
    if (format == GraphicsImagePixelFormat::Unknown)
    {
        switch (pixelType)
        {
        case Pylon::PixelType_Mono10: format = GraphicsImagePixelFormat::Mono16; wordAlignedLsb = true; sampleBits = 10U; break;
        case Pylon::PixelType_Mono12: format = GraphicsImagePixelFormat::Mono16; wordAlignedLsb = true; sampleBits = 12U; break;
        case Pylon::PixelType_BayerGR8: format = GraphicsImagePixelFormat::BayerGR8; break;
        case Pylon::PixelType_BayerRG8: format = GraphicsImagePixelFormat::BayerRG8; break;
        case Pylon::PixelType_BayerGB8: format = GraphicsImagePixelFormat::BayerGB8; break;
        case Pylon::PixelType_BayerBG8: format = GraphicsImagePixelFormat::BayerBG8; break;
        case Pylon::PixelType_BayerGR16: format = GraphicsImagePixelFormat::BayerGR16; break;
        case Pylon::PixelType_BayerRG16: format = GraphicsImagePixelFormat::BayerRG16; break;
        case Pylon::PixelType_BayerGB16: format = GraphicsImagePixelFormat::BayerGB16; break;
        case Pylon::PixelType_BayerBG16: format = GraphicsImagePixelFormat::BayerBG16; break;
        default: return false;
        }
    }
    else if (pixelType == Pylon::PixelType_Mono16)
    {
        sampleBits = 16U;
    }

    const std::size_t rowBytes = GraphicsImageValidation::minimumRowBytes(format, static_cast<int>(width));
    if (rowBytes == 0U || rowBytes > kIntMax) return false;

    std::size_t stride = rowBytes;
    if (!result->GetStride(stride))
    {
        const std::size_t padX = result->GetPaddingX();
        if (padX > kSizeMax - rowBytes) return false;
        stride = rowBytes + padX;
    }
    if (stride < rowBytes || stride > kIntMax) return false;
    if (static_cast<std::size_t>(height) > kSizeMax / stride) return false;
    const std::size_t extentBytes = stride * static_cast<std::size_t>(height);
    if (extentBytes > result->GetBufferSize()) return false;

    applyFrameId(builder, capture);
    // GraphicsFrameBuilder places this in-place (zero copy) and clears any short-payload tail or row padding.
    GraphicsImageSource source{
        buffer, static_cast<int>(width), static_cast<int>(height), format,
        static_cast<int>(stride), (std::min)(imageBytes, extentBytes),
        GraphicsImageConversion::Copy, sampleBits};
    auto image = builder.addImage("image", source, "Image");
    if (wordAlignedLsb)
    {
        image->bitsPerPixel = 16;
        image->bitAlignment = GraphicsImageBitAlignment::LeastSignificant;
    }
    else
    {
        image->bitsPerPixel = GraphicsImageValidation::packedBitsPerPixel(format);
    }
    if (sampleBits != 0U) image->declaredMonoSourceBits = sampleBits;
    image->sourceFormat = static_cast<int>(pixelType);
    image->frameSequence = frameSequence;
    CameraAdapterDetail::applyCapture(image.capture(), capture);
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
        part.hasStride = image.GetStride(part.stride);
        return convertImageViewToBuilder(part, builder, capture, frameSequence, rejection, cancelled);
    };
    const auto directFormat = graphicsPixelFormat(image.GetPixelType());
    // A color conversion would interpolate the pattern away. Read as monochrome of the same
    // packing, the samples of a Bayer image are unpacked and stay the codes of the sensor.
    const auto bayer = packedBayer(image.GetPixelType());
    const auto sourceType = bayer ? bayer->monoType : image.GetPixelType();
    if (directFormat != GraphicsImagePixelFormat::Unknown
        || (!shouldConvertToMono16(sourceType)
            && image.GetPixelType() != Pylon::PixelType_RGB8planar)) {
        return asView();
    }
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
    const bool mono = shouldConvertToMono16(sourceType);
    const auto convertedFormat = mono ? GraphicsImagePixelFormat::Mono16 : GraphicsImagePixelFormat::BGR24;
    const auto sampleBits = mono ? monoSourceBits(sourceType) : std::uint8_t{0U};
    const auto rowBytes = GraphicsImageValidation::minimumRowBytes(convertedFormat, static_cast<int>(image.GetWidth()));
    Pylon::CImageFormatConverter converter;
    converter.OutputBitAlignment = Pylon::OutputBitAlignment_MsbAligned;
    converter.OutputPixelFormat = mono ? Pylon::PixelType_Mono16 : Pylon::PixelType_BGR8packed;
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
    auto out = builder.addImage("image",
        static_cast<int>(image.GetWidth()), static_cast<int>(image.GetHeight()),
        bayer ? bayer->format : convertedFormat, "Image", {}, static_cast<int>(rowBytes));
    out->bitsPerPixel = GraphicsImageValidation::packedBitsPerPixel(convertedFormat);
    if (bayer) out->bitAlignment = GraphicsImageBitAlignment::LeastSignificant;
    else out->declaredMonoSourceBits = sampleBits;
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
    if (sampleBits > 0U && sampleBits < 16U)
    {
        const int shift = 16 - sampleBits;
        for (std::size_t offset = 0; offset + 1U < destinationBytes; offset += 2U)
        {
            std::uint16_t value;
            std::memcpy(&value, destination + offset, sizeof(value));
            value = static_cast<std::uint16_t>(value >> shift);
            std::memcpy(destination + offset, &value, sizeof(value));
        }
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
