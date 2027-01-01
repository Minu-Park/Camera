#include "PylonGraphicsFrameAdapter.h"
#include "CaptureInfo.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace {

struct Coord3DPoint
{
    float x;
    float y;
    float z;
};

using StereoParts = CameraStereoParts;
using CameraAdapterDetail::pylonSourceLayout;
using CameraAdapterDetail::retainPylonSource;
using CameraAdapterDetail::retainPylonPart;
using CameraAdapterDetail::pylonPartView;
using CameraAdapterDetail::pylonPartId;

constexpr std::size_t kIntMax = static_cast<std::size_t>((std::numeric_limits<int>::max)());
constexpr std::size_t kSizeMax = (std::numeric_limits<std::size_t>::max)();

[[nodiscard]] StereoParts stereoParts(const Pylon::CPylonDataContainer& container)
{
    StereoParts parts;
    for (std::size_t i = 0; i < container.GetDataComponentCount(); ++i) {
        auto part = container.GetDataComponent(i);
        if (!part.IsValid()) continue;
        auto view = pylonPartView(part, static_cast<std::uint32_t>(i));
        if (view.data && view.bytes) parts.originals.push_back(view);
        switch (part.GetComponentType()) {
        case Pylon::ComponentType_Intensity: if (!parts.intensity.IsValid()) parts.intensity = view; break;
        case Pylon::ComponentType_Range: if (!parts.range.IsValid()) parts.range = view; break;
        case Pylon::ComponentType_Disparity: if (!parts.disparity.IsValid()) parts.disparity = view; break;
        default: break;
        }
    }
    return parts;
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
    const PylonImageRejection::Reason reason)
{
    if (!rejection || *rejection) return;
    PylonImageRejection evidence;
    evidence.reason = reason;
    evidence.width = context.width;
    evidence.height = context.height;
    evidence.frameSequence = context.frameSequence;
    evidence.pixelFormat = context.pixelFormat;
    evidence.reportedStride = context.reportedStride;
    evidence.readableBytes = context.readableBytes;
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

/** Bytes needed to hold every row at its effective stride; saturates on overflow. */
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

[[nodiscard]] bool readablePart(const CameraStereoPartView& part) noexcept
{
    return part.IsValid() && part.data && part.bytes != 0U;
}

[[nodiscard]] bool degenerateExtent(const std::size_t width, const std::size_t height) noexcept
{
    return !width || !height || width > kIntMax || height > kIntMax;
}

[[nodiscard]] bool validCanvas(const std::size_t width, const std::size_t height) noexcept
{
    return width && height && width <= kIntMax && height <= kIntMax && height <= kIntMax / width;
}

[[nodiscard]] std::optional<std::uint16_t> readLittleU16(
    const CameraStereoPartView& part, const std::size_t stride,
    const std::size_t x, const std::size_t y) noexcept
{
    if (!part.data || !stride || y > kSizeMax / stride || x > kSizeMax / 2U) return std::nullopt;
    const auto row = y * stride;
    const auto column = x * 2U;
    if (column > stride || stride - column < 2U || row > kSizeMax - column) return std::nullopt;
    const auto offset = row + column;
    if (offset >= part.bytes || part.bytes - offset < 2U) return std::nullopt;
    const auto* const bytes = static_cast<const std::uint8_t*>(part.data) + offset;
    return static_cast<std::uint16_t>(bytes[0] | static_cast<std::uint16_t>(bytes[1]) << 8U);
}

[[nodiscard]] std::optional<float> readLittleFloat32(
    const CameraStereoPartView& part, const std::size_t stride,
    const std::size_t x, const std::size_t y, const std::size_t componentOffset) noexcept
{
    constexpr std::size_t elementBytes = sizeof(Coord3DPoint);
    if (!part.data || !stride || y > kSizeMax / stride || x > kSizeMax / elementBytes) return std::nullopt;
    const auto row = y * stride;
    const auto columns = x * elementBytes + componentOffset;
    if (columns > stride || stride - columns < 4U || row > kSizeMax - columns) return std::nullopt;
    const auto offset = row + columns;
    if (offset >= part.bytes || part.bytes - offset < 4U) return std::nullopt;
    const auto* const bytes = static_cast<const std::uint8_t*>(part.data) + offset;
    const std::uint32_t code = static_cast<std::uint32_t>(bytes[0])
        | static_cast<std::uint32_t>(bytes[1]) << 8U
        | static_cast<std::uint32_t>(bytes[2]) << 16U
        | static_cast<std::uint32_t>(bytes[3]) << 24U;
    float value = 0.0F;
    std::memcpy(&value, &code, sizeof(value));
    return value;
}

void describeRangeField(MeasurementFieldDescriptor& field, const char* id, const char* name,
                        const char* unit, const MeasurementValueDomain domain, const std::uint8_t bits)
{
    field.id.assign(id);
    field.displayName.assign(name);
    field.unitSymbol.assign(unit);
    field.domain = domain;
    field.sampleKind = MeasurementSampleKind::GridSample;
    field.bitsPerSample = bits;
}

[[nodiscard]] std::uint8_t scalarChannelBits(const Pylon::EPixelType pixelType) noexcept
{
    switch (pixelType) {
    case Pylon::PixelType_Mono8:
    case Pylon::PixelType_Mono8signed:
    case Pylon::PixelType_Confidence8:
    case Pylon::PixelType_Coord3D_C8:
        return 8U;
    case Pylon::PixelType_Mono16:
    case Pylon::PixelType_Confidence16:
    case Pylon::PixelType_Coord3D_C16:
        return 16U;
    default:
        return 0U;
    }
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

struct PylonRowSizes { std::size_t rowBytes = 0U, stride = 0U, required = 0U; };

/** Bytes that the reported size, format and stride of a part need. For planar formats, of one plane. */
[[nodiscard]] std::optional<PylonRowSizes> pylonRowSizes(const CameraStereoPartView& part) noexcept
{
    const auto rowBits = CameraAdapterDetail::pylonRowBits(part.width, part.pixelType);
    if (!rowBits) return std::nullopt;
    PylonRowSizes sizes;
    sizes.rowBytes = *rowBits / 8U + (*rowBits % 8U != 0U ? 1U : 0U);
    sizes.stride = stereoStride(part, sizes.rowBytes);
    if (!part.hasStride && !part.padding && *rowBits % 8U != 0U) {
        // pylon knows no stride for an image whose rows do not end at a byte.
        if (part.height && *rowBits > (kSizeMax - 7U) / part.height) sizes.required = kSizeMax;
        else sizes.required = (*rowBits * part.height + 7U) / 8U;
    } else {
        sizes.required = stereoRequiredBytes(sizes.rowBytes, sizes.stride, part.height);
    }
    return sizes;
}

/** Whether every sample of the reported grid was received. */
[[nodiscard]] bool completePart(const CameraStereoPartView& part) noexcept
{
    const auto sizes = pylonRowSizes(part);
    return sizes && sizes->stride >= sizes->rowBytes && part.bytes >= sizes->required;
}

/** Copies the nearest pixel of a complete part, @p copied of its @p stored numbers, to each pixel of a grid. */
template <typename T>
[[nodiscard]] bool copyNearest(const CameraStereoPartView& part, const std::size_t stored, const std::size_t copied,
                               const GraphicsFrameBuilder::Samples<T>& target, const int width, const int height)
{
    const auto stride = stereoStride(part, part.width * stored * sizeof(T));
    for (int y = 0; y < height; ++y) {
        T* const row = target.row(y);
        if (!row) return false;
        const auto sourceY = static_cast<std::uint64_t>(y) * part.height / static_cast<std::uint64_t>(height);
        const auto* const source = static_cast<const std::uint8_t*>(part.data) + static_cast<std::size_t>(sourceY) * stride;
        for (int x = 0; x < width; ++x) {
            const auto sourceX = static_cast<std::uint64_t>(x) * part.width / static_cast<std::uint64_t>(width);
            std::memcpy(row + static_cast<std::size_t>(x) * copied,
                        source + static_cast<std::size_t>(sourceX) * stored * sizeof(T), copied * sizeof(T));
        }
    }
    return true;
}

void diagnoseStereoLayout(const StereoReport& report, const CameraStereoPartView& part)
{
    const auto sizes = pylonRowSizes(part);
    if (!sizes) return;
    if (sizes->stride < sizes->rowBytes)
        report.add(part, StereoReport::Reason::StrideBelowMinimum, sizes->rowBytes, sizes->stride, sizes->required);
    if (part.bytes < sizes->required)
        report.add(part, StereoReport::Reason::TruncatedData, sizes->rowBytes, sizes->stride, sizes->required);
}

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

enum class StereoRangeKind { None, Xyz, Depth, Disparity };

struct StereoRangeChoice
{
    StereoRangeKind kind = StereoRangeKind::None;
    bool rawImage = false;
};

/** Plans the selected Stereo range part and records its layout diagnostics. */
[[nodiscard]] StereoRangeChoice planStereoRange(const CameraStereoPartView& part,
    const PylonScene3DProfile& profile, const bool ace, const StereoReport& report)
{
    using Reason = StereoReport::Reason;
    StereoRangeChoice choice;
    if (!part.IsValid()) { report.add(part, Reason::MissingRange); return choice; }
    if (!part.data || !part.bytes) { report.add(part, Reason::MissingData); return choice; }
    if (degenerateExtent(part.width, part.height)) {
        report.add(part, Reason::InvalidDimensions);
        if (part.bytes > kIntMax) report.add(part, Reason::SizeLimitExceeded);
        return choice;
    }
    const auto type = part.pixelType;
    std::optional<Reason> because;
    if (type == Pylon::PixelType_Coord3D_ABC32f) {
        choice.kind = StereoRangeKind::Xyz;
        if (ace) report.add(part, Reason::UnsupportedFormat);
    } else if (type == Pylon::PixelType_Coord3D_C16) {
        if (ace) {
            if (profile.hasDisparityCalibration()) choice.kind = StereoRangeKind::Disparity;
            else because = calibrationReason(profile);
        } else {
            if (depthCalibrated(profile)) choice.kind = StereoRangeKind::Depth;
            else because = calibrationReason(profile);
        }
    } else {
        because = Reason::UnsupportedFormat;
    }
    const bool imageFormat = CameraAdapterDetail::pylonImageFormat(type);
    if (choice.kind != StereoRangeKind::None) {
        const auto elements = static_cast<std::size_t>(part.width) * static_cast<std::size_t>(part.height);
        const std::size_t floatChannels = choice.kind == StereoRangeKind::Disparity ? 3U
            : choice.kind == StereoRangeKind::Depth ? 2U : 0U;
        const bool sound = validCanvas(part.width, part.height)
            && (floatChannels == 0U || elements <= kSizeMax / sizeof(float) / floatChannels);
        if (!sound) {
            if (!validCanvas(part.width, part.height) && (part.width > kIntMax || part.height > kIntMax))
                report.add(part, Reason::InvalidDimensions);
            else
                report.add(part, Reason::SizeLimitExceeded);
            choice.kind = StereoRangeKind::None;
            return choice;
        }
        diagnoseStereoLayout(report, part);
        return choice;
    }
    if (because) report.add(part, *because);
    if (imageFormat) {
        if (!validCanvas(part.width, part.height)) return choice;
        choice.rawImage = true;
        diagnoseStereoLayout(report, part);
    } else if (!because) {
        report.add(part, Reason::UnsupportedFormat);
    }
    return choice;
}

/** Plans the reported intensity image and records its diagnostics. */
[[nodiscard]] bool planStereoIntensityImage(const CameraStereoPartView& part, const StereoReport& report)
{
    using Reason = StereoReport::Reason;
    if (!part.IsValid()) { report.add(part, Reason::MissingData); return false; }
    if (!part.data || !part.bytes) { report.add(part, Reason::MissingData); return false; }
    if (degenerateExtent(part.width, part.height)) {
        report.add(part, Reason::InvalidDimensions);
        if (part.bytes > kIntMax) report.add(part, Reason::SizeLimitExceeded);
        return false;
    }
    if (!CameraAdapterDetail::pylonImageFormat(part.pixelType)) {
        report.add(part, Reason::UnsupportedFormat);
        return false;
    }
    diagnoseStereoLayout(report, part);
    return true;
}

/** Every declared planar slot, including a missing plane with no readable bytes. */
[[nodiscard]] bool describePlanes(const CameraStereoPartView& part, GraphicsSampleComponentLayout& layout,
                                  std::vector<GraphicsSamplePartSource>& parts)
{
    const auto planes = Pylon::PlaneCount(part.pixelType);
    const auto rowBytes = CameraAdapterDetail::pylonRowBytes(part.width, part.pixelType);
    if (!planes || !rowBytes) return false;
    const auto stride = stereoStride(part, *rowBytes);
    if (part.height > kSizeMax / stride || planes > kSizeMax / (stride * part.height)) return false;
    const auto planeBytes = stride * part.height;
    std::vector<GraphicsSamplePartLayout> layouts;
    std::vector<GraphicsSamplePartSource> sources;
    layouts.reserve(planes);
    sources.reserve(planes);
    for (std::size_t index = 0; index < planes; ++index) {
        CameraStereoPartView plane = part;
        const auto offset = index * planeBytes;
        const auto available = offset < part.bytes ? part.bytes - offset : 0U;
        // Keep all received bytes, including reported padding following the last plane.
        // Do not even form a pointer outside the received span for a missing plane.
        plane.bytes = index + 1U == planes ? available : (std::min)(planeBytes, available);
        plane.data = plane.bytes ? static_cast<const std::uint8_t*>(part.data) + offset : nullptr;
        plane.pixelType = Pylon::GetPlanePixelType(part.pixelType);
        plane.stride = stride;
        plane.hasStride = true;
        plane.index = (std::numeric_limits<std::uint32_t>::max)();
        plane.componentType.reset();
        auto described = pylonSourceLayout(plane);
        auto& planeLayout = described.parts.front();
        planeLayout.format = std::move(described.format);
        planeLayout.standardLayoutFormat = std::move(described.standardLayoutFormat);
        layouts.push_back(std::move(planeLayout));
        sources.push_back({plane.data, plane.bytes});
    }
    layout.parts = std::move(layouts);
    parts = std::move(sources);
    return true;
}

struct Source2D
{
    GraphicsFrameBuilder::SourceComponent component;
    /** Whether the samples can be located, so that an image can refer to them. */
    bool located = true;
};

/** Bytes of a 2D image that arrived; an incomplete image has fewer than its buffer. */
[[nodiscard]] std::size_t receivedBytes(const std::size_t bytes, const CameraCaptureFacts& capture) noexcept
{
    if (!capture.incomplete) return bytes;
    return static_cast<std::size_t>((std::min<std::uint64_t>)(bytes, capture.incomplete->receivedBytes));
}

/** Retains the received bytes of a 2D image with the layout that pylon reports. */
[[nodiscard]] Source2D retain2DSource(
    GraphicsFrameBuilder& builder, const CameraStereoPartView& part,
    const CameraAdapterDetail::PylonSourceLayoutScratch& scratch,
    const CameraCaptureFacts& capture)
{
    const bool image = CameraAdapterDetail::pylonImageFormat(part.pixelType)
        && !degenerateExtent(part.width, part.height);
    const bool planar = image && Pylon::IsPlanar(part.pixelType);
    const bool bottomUp = image && part.orientation == Pylon::ImageOrientation_BottomUp;
    if (!planar && !bottomUp) {
        std::optional<GraphicsFrameBuilder::SourceComponent> source;
        scratch.with(part, [&](const auto& layout) {
            source.emplace(retainPylonSource(builder, layout, {{part.data, part.bytes}}, capture, part.orientation));
        });
        return {*source, image};
    }
    auto layout = pylonSourceLayout(part);
    std::vector<GraphicsSamplePartSource> parts{{part.data, part.bytes}};
    bool located = !planar || describePlanes(part, layout, parts);
    if (located && bottomUp) located = CameraAdapterDetail::describeBottomUpRows(layout);
    return {retainPylonSource(builder, layout, parts, capture, part.orientation), located};
}

/** Converts one 2D pylon part view into a retained source component and, when possible, an image referring to it. */
[[nodiscard]] bool convert2DPartToBuilder(
    const CameraStereoPartView& part,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    const std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* rejection,
    const std::atomic<bool>* cancelled,
    const CameraAdapterDetail::PylonSourceLayoutScratch& scratch)
{
    ImageEvidenceContext evidence;
    evidence.frameSequence = frameSequence;
    evidence.width = boundedExtent(part.width);
    evidence.height = boundedExtent(part.height);
    evidence.readableBytes = part.bytes;
    evidence.pixelFormat = static_cast<std::uint64_t>(part.pixelType);
    evidence.reportedStride = part.stride;
    if (!part.data || !part.bytes) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::MissingBytes);
        return false;
    }
    if (isCancelled(cancelled)) return false;
    applyFrameId(builder, capture);
    if (degenerateExtent(part.width, part.height)) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::InvalidDimensions);
        if (part.bytes > kIntMax) return false;
        (void)retain2DSource(builder, part, scratch, capture);
        return !isCancelled(cancelled);
    }
    const auto source = retain2DSource(builder, part, scratch, capture);
    if (!CameraAdapterDetail::pylonImageFormat(part.pixelType)) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::UnsupportedFormat);
        return !isCancelled(cancelled);
    }
    if (const auto sizes = pylonRowSizes(part)) {
        const auto planes = Pylon::IsPlanar(part.pixelType) ? Pylon::PlaneCount(part.pixelType) : 1U;
        if (sizes->stride < sizes->rowBytes)
            recordImageRejection(rejection, evidence, PylonImageRejection::Reason::InvalidStride);
        else if (!capture.incomplete && (sizes->required > kSizeMax / planes || part.bytes < sizes->required * planes))
            recordImageRejection(rejection, evidence, PylonImageRejection::Reason::TruncatedBytes);
    }
    if (!source.located) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::UnsupportedFormat);
        return !isCancelled(cancelled);
    }
    auto image = builder.addImage("image", source.component, "Image");
    CameraAdapterDetail::applyCapture(image.capture(), capture);
    image.capture().content = source.component.capture().content;
    return !isCancelled(cancelled);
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
    return convert2DPartToBuilder(part, builder, capture, frameSequence, rejection, cancelled, _sourceLayout);
}

bool PylonGraphicsFrameAdapter::addDirectImageToBuilder(
    const Pylon::CGrabResultPtr& result,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    const std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* rejection,
    const std::atomic<bool>* cancelled) const
{
    if (!result.IsValid() || (!result->GrabSucceeded() && !capture.incomplete) || isCancelled(cancelled)) return false;
    const auto payloadType = result->GetPayloadType();
    if (payloadType != Pylon::PayloadType_Image && payloadType != Pylon::PayloadType_ChunkData) return false;
    CameraStereoPartView part;
    part.valid = true; part.data = result->GetBuffer(); part.bytes = result->GetImageSize();
    part.width = result->GetWidth(); part.height = result->GetHeight();
    part.pixelType = result->GetPixelType(); part.padding = result->GetPaddingX();
    part.hasStride = result->GetStride(part.stride); part.paddingReported = true;
    if (!part.data || !part.bytes || part.bytes > result->GetBufferSize() || !part.width || !part.height)
        return false;
    part.bytes = receivedBytes(part.bytes, capture);
    part.orientation = static_cast<const Pylon::IImage&>(result).GetOrientation();
    return convert2DPartToBuilder(part, builder, capture, frameSequence, rejection, cancelled, _sourceLayout);
}

bool PylonGraphicsFrameAdapter::addDirectImageViewToBuilder(
    const CameraStereoPartView& part,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    const std::uint64_t frameSequence,
    const std::atomic<bool>* cancelled) const
{
    if (!part.valid || !part.data || !part.bytes || !part.width || !part.height
        || isCancelled(cancelled)) return false;
    return convert2DPartToBuilder(part, builder, capture, frameSequence, nullptr, cancelled, _sourceLayout);
}

bool PylonGraphicsFrameAdapter::convertGraphicsImageToBuilder(
    const Pylon::CPylonImage& image,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts& capture,
    std::uint64_t frameSequence,
    std::optional<PylonImageRejection>* rejection,
    const std::atomic<bool>* cancelled) const
{
    CameraStereoPartView part;
    part.data = image.GetBuffer(); part.bytes = receivedBytes(image.GetImageSize(), capture);
    part.width = image.GetWidth(); part.height = image.GetHeight();
    part.pixelType = image.GetPixelType(); part.valid = true;
    part.hasStride = image.GetStride(part.stride); part.padding = image.GetPaddingX(); part.paddingReported = true;
    part.orientation = image.GetOrientation();
    return convert2DPartToBuilder(part, builder, capture, frameSequence, rejection, cancelled, _sourceLayout);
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
    if (isCancelled(cancelled)) return false;
    const auto& selectedRangePart = ace ? parts.disparity : parts.range;
    const auto isDiagnostic = [](const CameraStereoPartView& part) {
        const auto role = CameraAdapterDetail::pylonContentKind(part.componentType);
        return role == GraphicsContentKind::Confidence || role == GraphicsContentKind::DisparityError;
    };
    const bool hasDiagnostic = ace && std::any_of(parts.originals.begin(), parts.originals.end(),
        [&](const auto& part) { return readablePart(part) && isDiagnostic(part); });
    if (!readablePart(parts.intensity) && !readablePart(selectedRangePart) && !hasDiagnostic) {
        if (!selectedRangePart.IsValid()) report.add(selectedRangePart, StereoReport::Reason::MissingRange);
        else report.add(selectedRangePart, StereoReport::Reason::MissingData);
        report.add(parts.intensity, StereoReport::Reason::MissingData);
        return false;
    }
    applyFrameId(builder, capture);
    bool retained = false;
    std::optional<GraphicsFrameBuilder::SourceComponent> intensityComp, rangeComp, disparityComp;
    // Extra Stereo ace maps are independent raster resources. Keep their
    // original component handles, without additional payload copies.
    std::vector<GraphicsFrameBuilder::SourceComponent> diagnostics;
    const auto isPart = [](const CameraStereoPartView& selected, const CameraStereoPartView& original) {
        return selected.IsValid() && selected.index == original.index;
    };
    for (const auto& original : parts.originals) {
        const auto component = retainPylonPart(builder, original, _sourceLayout, capture, "component");
        if (!component) continue;
        retained = true;
        if (isPart(parts.intensity, original)) intensityComp = component;
        if (isPart(parts.range, original)) rangeComp = component;
        if (isPart(parts.disparity, original)) disparityComp = component;
        if (ace && isDiagnostic(original)) {
            const auto role = component->capture().content;
            const auto type = original.pixelType;
            const bool known = role == GraphicsContentKind::Confidence
                ? (type == Pylon::PixelType_Confidence8 || type == Pylon::PixelType_Mono8
                    || type == Pylon::PixelType_Confidence16 || type == Pylon::PixelType_Mono16)
                : type == Pylon::PixelType_Error8;
            if (!known) {
                report.add(original, StereoReport::Reason::UnsupportedFormat);
                continue;
            }
            if (degenerateExtent(original.width, original.height)) {
                report.add(original, StereoReport::Reason::InvalidDimensions);
                continue;
            }
            // Do not construct an image when no trustworthy samples can be
            // located. The original remains readable as an opaque byte span.
            bool located = false;
            _sourceLayout.with(original, [&](const auto& layout) {
                const auto channels = graphicsChannelLayout(layout);
                located = !channels.problem && channels.channels.size() == 1U
                    && channels.channels.front().position.has_value();
            });
            if (!located) {
                report.add(original, StereoReport::Reason::UnsupportedFormat);
                continue;
            }
            diagnoseStereoLayout(report, original);
            diagnostics.push_back(*component);
        }
    }
    const auto retainSelected = [&](std::optional<GraphicsFrameBuilder::SourceComponent>& component,
                                    const CameraStereoPartView& part, const std::string_view role) {
        if (!component && readablePart(part)) component = retainPylonPart(builder, part, _sourceLayout, capture, role);
        retained = retained || component.has_value();
    };
    retainSelected(intensityComp, parts.intensity, "intensity");
    retainSelected(rangeComp, parts.range, "range");
    retainSelected(disparityComp, parts.disparity, "disparity");
    // A reported readable diagnostic is a valid Stereo ace acquisition on
    // its own. Optional primary components that were not reported are not
    // missing samples in that acquisition. Keep diagnostics for any primary
    // component that was actually reported but is malformed, and preserve
    // the existing missing-primary policy when no diagnostics were delivered.
    const auto choice = hasDiagnostic && !selectedRangePart.IsValid()
        ? StereoRangeChoice{} : planStereoRange(selectedRangePart, profile, ace, report);
    const bool intensityImage = !(hasDiagnostic && !parts.intensity.IsValid())
        && planStereoIntensityImage(parts.intensity, report);
    const auto& selectedRangeComp = ace ? disparityComp : rangeComp;
    const auto rangeSourceId = pylonPartId(selectedRangePart, ace ? "disparity" : "range");
    const auto& intensityPart = parts.intensity;
    // An intensity image of another size gives each pixel of the range its nearest sample.
    const bool sameGrid = intensityPart.width == selectedRangePart.width && intensityPart.height == selectedRangePart.height;
    const bool intensityUsable = intensityImage && intensityComp && (sameGrid || completePart(intensityPart));
    const bool rangeIntensity = intensityUsable
        && (intensityPart.pixelType == Pylon::PixelType_Mono8 || intensityPart.pixelType == Pylon::PixelType_Mono16);
    const bool rangeRgb = intensityUsable
        && (intensityPart.pixelType == Pylon::PixelType_RGB8packed || intensityPart.pixelType == Pylon::PixelType_RGBA8packed);
    std::optional<GraphicsFrameBuilder::Image> imageHandle, rawHandle;
    if (intensityImage && intensityComp) {
        imageHandle = builder.addImage("image", *intensityComp, "Image", "primary");
        imageHandle->descriptor().registration = GraphicsImageRegistration::Unregistered;
        CameraAdapterDetail::applyCapture(imageHandle->capture(), capture);
        imageHandle->capture().content = intensityComp->capture().content;
    }
    std::optional<GraphicsFrameBuilder::Range> rangeHandle;
    if (choice.kind == StereoRangeKind::None) {
        if (choice.rawImage && selectedRangeComp) {
            rawHandle = builder.addImage("range-raw", *selectedRangeComp, "Range", "primary");
            CameraAdapterDetail::applyCapture(rawHandle->capture(), capture);
            rawHandle->capture().content = selectedRangeComp->capture().content;
        }
    } else if (selectedRangeComp) {
        rangeHandle = builder.addRange("range", static_cast<int>(selectedRangePart.width),
            static_cast<int>(selectedRangePart.height), "Range", "primary");
        CameraAdapterDetail::applyCapture(rangeHandle->capture(), capture);
    }
    std::size_t confidenceCount = 0U, errorCount = 0U;
    for (const auto& component : diagnostics) {
        const auto role = component.capture().content;
        const bool confidence = role == GraphicsContentKind::Confidence;
        std::size_t& count = confidence ? confidenceCount : errorCount;
        std::string id = confidence ? "confidence" : "disparity-error";
        if (++count > 1U) id += "-" + std::to_string(count);
        auto image = builder.addImage(id, component, confidence ? "Confidence" : "Disparity Error", "primary");
        CameraAdapterDetail::applyCapture(image.capture(), capture);
        image.capture().content = role;
        image.descriptor().registration = GraphicsImageRegistration::Unregistered;
        // Equal raster dimensions alone establish neither physical
        // registration nor an applicable metric error conversion.
    }
    if (isCancelled(cancelled)) return false;
    if (choice.kind == StereoRangeKind::None) {
        if (choice.rawImage) return rawHandle.has_value() && !isCancelled(cancelled);
        if (imageHandle) return !isCancelled(cancelled);
        return retained;
    }
    if (!rangeHandle || !selectedRangeComp) return false;
    auto& frame = **rangeHandle;
    frame.lengthUnit = GraphicsLengthUnit::Millimeter;
    frame.sensorType.assign(ace ? "Basler Stereo ace" : "Basler Stereo mini");
    const bool xyz = choice.kind == StereoRangeKind::Xyz;
    const bool disparity = choice.kind == StereoRangeKind::Disparity;
    if (xyz) {
        describeRangeField(frame.rangeField, "basler.xyz.z-coordinate", "Z coordinate", "mm",
                           MeasurementValueDomain::Calibrated, 32U);
    } else if (disparity) {
        describeRangeField(frame.rangeField, "basler.stereo-ace.depth", "Depth", "mm",
                           MeasurementValueDomain::Calibrated, 32U);
    } else {
        describeRangeField(frame.rangeField, "basler.depth", "Depth", "mm",
                           MeasurementValueDomain::Calibrated, 16U);
    }
    describeRangeField(frame.intensityField, ace ? "basler.stereo-ace.intensity" : "basler.intensity",
                       "Intensity", "", MeasurementValueDomain::Native,
                       rangeIntensity ? scalarChannelBits(parts.intensity.pixelType) : 0U);
    const int width = frame.width;
    const int height = frame.height;
    const auto rangeStride = stereoStride(selectedRangePart,
        CameraAdapterDetail::pylonRowBytes(selectedRangePart.width, selectedRangePart.pixelType).value_or(0U));
    // The stored value of a C16 pixel in the unit of the calibration. Zero marks a pixel without a measurement.
    const auto calibrated = [&](const int x, const int y) -> std::optional<double> {
        const auto raw = readLittleU16(selectedRangePart, rangeStride, static_cast<std::size_t>(x), static_cast<std::size_t>(y));
        if (!raw || *raw == 0U) return std::nullopt;
        return static_cast<double>(*raw) * profile.coordinateScale + profile.coordinateOffset;
    };
    // Only a depth above zero is a measurement. Samples that are missing or not finite are invalid by themselves.
    const auto withoutDepth = [&](const int x, const int y) {
        if (xyz) {
            const auto z = readLittleFloat32(selectedRangePart, rangeStride, static_cast<std::size_t>(x),
                                             static_cast<std::size_t>(y), offsetof(Coord3DPoint, z));
            return z && *z <= 0.0F;
        }
        const auto depth = calibrated(x, y);
        return depth && *depth <= 0.0;
    };
    const auto anyWithoutDepth = [&] {
        if (disparity || (!xyz && profile.coordinateOffset >= 0.0)) return false;
        for (int y = 0; y < height; ++y)
            for (int x = 0; x < width; ++x)
                if (withoutDepth(x, y)) return true;
        return false;
    };

    // The fields refer to the received samples. What pylon does not deliver is computed into samples of the frame.
    std::optional<GraphicsFrameBuilder::Samples<float>> xSamples, ySamples, zSamples;
    std::optional<GraphicsFrameBuilder::Samples<std::uint8_t>> validity;
    if (xyz) {
        frame.x.samples = selectedRangeComp->channel(0U);
        frame.y.samples = selectedRangeComp->channel(1U);
        frame.z.samples = selectedRangeComp->channel(2U);
        frame.xyCoordinateMode = RangeFrameXYCoordinateMode::ExplicitXY;
    } else {
        xSamples = rangeHandle->addX<float>();
        ySamples = rangeHandle->addY<float>();
        if (disparity) {
            zSamples = rangeHandle->addZ<float>();
        } else {
            frame.z.samples = selectedRangeComp->channel(0U);
            frame.z.scale = profile.coordinateScale;
            frame.z.offset = profile.coordinateOffset;
            frame.z.invalidValue = 0.0;
        }
    }
    if (anyWithoutDepth()) validity = rangeHandle->addValidity(frame.z);
    auto& derivedFrom = rangeHandle->descriptor().derivedFromSources;
    if (xSamples || validity) derivedFrom.push_back({rangeSourceId, 0U});

    std::optional<GraphicsFrameBuilder::Samples<std::uint8_t>> intensity8, color;
    std::optional<GraphicsFrameBuilder::Samples<std::uint16_t>> intensity16;
    if (sameGrid) {
        if (rangeIntensity) frame.intensity.samples = intensityComp->channel(0U);
        if (rangeRgb) {
            frame.color.red = intensityComp->channel(0U);
            frame.color.green = intensityComp->channel(1U);
            frame.color.blue = intensityComp->channel(2U);
        }
    } else if (rangeIntensity || rangeRgb) {
        if (rangeRgb) color = rangeHandle->addColor<std::uint8_t>();
        else if (intensityPart.pixelType == Pylon::PixelType_Mono8) intensity8 = rangeHandle->addIntensity<std::uint8_t>();
        else intensity16 = rangeHandle->addIntensity<std::uint16_t>();
        derivedFrom.push_back({pylonPartId(intensityPart, "intensity"), 0U});
    }

    if (validity) {
        auto* const target = validity->data();
        if (!target) return false;
        for (int y = 0; y < height; ++y)
            for (int x = 0; x < width; ++x)
                target[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x)]
                    = withoutDepth(x, y) ? 0U : 1U;
    }
    if (xSamples) {
        // The principal point of a disparity image counts from the corner of the first pixel, and the point of a
        // pixel lies on the ray through its center.
        const double center = disparity ? 0.5 : 0.0;
        for (int y = 0; y < height; ++y) {
            auto* const xRow = xSamples->row(y);
            auto* const yRow = ySamples->row(y);
            auto* const zRow = zSamples ? zSamples->row(y) : nullptr;
            if (!xRow || !yRow || (zSamples && !zRow)) return false;
            for (int x = 0; x < width; ++x) {
                auto depth = calibrated(x, y);
                if (depth && *depth > 0.0 && disparity) depth = 1000.0 * profile.baseline * profile.focalLength / *depth;
                const double z = depth && *depth > 0.0 && std::isfinite(*depth)
                    ? *depth : std::numeric_limits<double>::quiet_NaN();
                xRow[x] = static_cast<float>((x + center - profile.principalPointU) * z / profile.focalLength);
                yRow[x] = static_cast<float>((y + center - profile.principalPointV) * z / profile.focalLength);
                if (zRow) zRow[x] = static_cast<float>(z);
            }
        }
    }
    if (color && !copyNearest(intensityPart, intensityPart.pixelType == Pylon::PixelType_RGB8packed ? 3U : 4U, 3U,
                              *color, width, height)) return false;
    if (intensity8 && !copyNearest(intensityPart, 1U, 1U, *intensity8, width, height)) return false;
    if (intensity16 && !copyNearest(intensityPart, 1U, 1U, *intensity16, width, height)) return false;
    if (!ace) {
        InitialView3D view;
        view.lookDirection = {0.0, 0.0, 1.0};
        view.viewUp = {0.0, -1.0, 0.0};
        view.parallelProjection = false;
        view.distanceScale = 1.15;
        rangeHandle->initialView() = view;
    }
    const auto intensityType = parts.intensity.pixelType;
    const bool colorImage = intensityType == Pylon::PixelType_RGB8packed
        || intensityType == Pylon::PixelType_BGR8packed
        || intensityType == Pylon::PixelType_RGBA8packed
        || intensityType == Pylon::PixelType_BGRA8packed;
    if (ace && colorImage && imageHandle) {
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
            container, builder, &capture, frameSequence, rangeRejection, anomalies, profile.blazeInvalidTuple);
        break;
    case PylonScene3DProfile::DeviceFamily::StereoMini:
    case PylonScene3DProfile::DeviceFamily::StereoAce:
        added = convertStereoPartsToBuilder(stereoParts(container), profile, builder, capture,
            frameSequence, rangeRejection, cancelled, anomalies);
        break;
    case PylonScene3DProfile::DeviceFamily::Image2D:
        break;
    }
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
    if (isCancelled(cancelled)) {
        if (storageError) *storageError = GraphicsFrameError::Disconnected;
        return std::nullopt;
    }
    if (!published) {
        if (storageError) *storageError = published.error();
        return std::nullopt;
    }
    if (!added) {
        if (storageError && *storageError == GraphicsFrameError::NoError)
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
    std::optional<PylonRangeRejection>* rangeRejection,
    GraphicsFrameError* storageError,
    const std::atomic<bool>* cancelled,
    PylonFrameAnomalies* anomalies) const
{
    GraphicsFrameBuilder builder(contextSource);
    const bool added = convertGraphicsFrameToBuilder(container, profile, builder, capture,
        frameSequence, rangeRejection, cancelled, anomalies);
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
