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

[[nodiscard]] bool readCoordZForMask(
    const CameraStereoPartView& part, const std::size_t stride,
    const std::size_t x, const std::size_t y, float& out) noexcept
{
    const auto z = readLittleFloat32(part, stride, x, y, 8U);
    if (!z) return false;
    out = *z;
    return true;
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

void diagnoseStereoLayout(const StereoReport& report, const CameraStereoPartView& part)
{
    const auto rowBits = CameraAdapterDetail::pylonRowBits(part.width, part.pixelType);
    if (!rowBits) return;
    const auto rowBytes = (*rowBits + 7U) / 8U;
    const auto stride = stereoStride(part, rowBytes);
    const bool continuousPacked = !part.hasStride && !part.padding
        && Pylon::IsPacked(part.pixelType) && *rowBits % 8U != 0U;
    std::size_t required = 0U;
    if (continuousPacked) {
        if (part.height && *rowBits > kSizeMax / part.height) required = kSizeMax;
        else {
            const auto bits = *rowBits * part.height;
            required = bits > kSizeMax - 7U ? kSizeMax : (bits + 7U) / 8U;
        }
    } else {
        required = stereoRequiredBytes(rowBytes, stride, part.height);
    }
    if (part.hasStride && part.stride < rowBytes)
        report.add(part, StereoReport::Reason::StrideBelowMinimum, rowBytes, stride, required);
    if (part.bytes < required)
        report.add(part, StereoReport::Reason::TruncatedData, rowBytes, stride, required);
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

/** Applies the shared pylon part layout and retains the source component. */
[[nodiscard]] std::optional<GraphicsFrameBuilder::SourceComponent> retain2DSource(
    GraphicsFrameBuilder& builder, const CameraStereoPartView& part,
    const CameraAdapterDetail::PylonSourceLayoutScratch& scratch,
    const CameraCaptureFacts& capture)
{
    const auto standard = CameraAdapterDetail::standardPylonLayout(part.pixelType);
    if (!Pylon::IsPlanar(part.pixelType) || !standard
        || !part.width || !part.height || part.width > kIntMax || part.height > kIntMax)
    {
        std::optional<GraphicsFrameBuilder::SourceComponent> source;
        scratch.with(part, [&](const auto& layout) {
            source.emplace(retainPylonSource(builder, layout, {{part.data, part.bytes}}, capture, part.orientation));
        });
        return source;
    }
    const auto planes = Pylon::PlaneCount(part.pixelType);
    const auto planeRowBits = CameraAdapterDetail::pylonRowBits(part.width, part.pixelType);
    if (!planes || !planeRowBits || !part.width || !part.height) return std::nullopt;
    const auto planeRowBytes = (*planeRowBits + 7U) / 8U;
    const auto planeStride = (part.hasStride && part.stride) ? part.stride
        : (part.padding <= kSizeMax - planeRowBytes ? planeRowBytes + part.padding : planeRowBytes);
    if (!planeStride || part.height > kSizeMax / planeStride) return std::nullopt;
    const auto planeSize = planeStride * part.height;
    std::vector<GraphicsSamplePartSource> parts;
    parts.reserve(planes);
    auto layout = pylonSourceLayout(part);
    std::vector<GraphicsSamplePartLayout> planeLayouts;
    planeLayouts.reserve(planes);
    const auto planeType = Pylon::GetPlanePixelType(part.pixelType);
    for (std::size_t index = 0; index < planes; ++index) {
        if (index > kSizeMax / (planeSize ? planeSize : 1U)) break;
        const auto offset = index * planeSize;
        if (offset >= part.bytes) break;
        const auto bytes = (std::min)(planeSize, part.bytes - offset);
        if (!bytes) break;
        CameraStereoPartView planeView = part;
        planeView.data = static_cast<const std::uint8_t*>(part.data) + offset;
        planeView.bytes = bytes;
        planeView.pixelType = planeType;
        planeView.stride = planeStride;
        planeView.hasStride = true;
        planeView.index = (std::numeric_limits<std::uint32_t>::max)();
        planeView.componentType.reset();
        auto planeLayout = pylonSourceLayout(planeView);
        auto partLayout = planeLayout.parts.front();
        partLayout.format = planeLayout.format;
        partLayout.standardLayoutFormat = planeLayout.standardLayoutFormat;
        planeLayouts.push_back(std::move(partLayout));
        parts.push_back({planeView.data, bytes});
    }
    if (parts.size() == planes) {
        layout.parts = std::move(planeLayouts);
    } else {
        parts.clear();
        parts.push_back({part.data, part.bytes});
    }
    return retainPylonSource(builder, layout, parts, capture, part.orientation);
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
    const bool degenerate = degenerateExtent(part.width, part.height);
    if (degenerate) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::InvalidDimensions);
        if (part.bytes > kIntMax) return false;
        auto source = retain2DSource(builder, part, scratch, capture);
        return source.has_value() ? !isCancelled(cancelled) : false;
    }
    const bool planar = Pylon::IsPlanar(part.pixelType) && CameraAdapterDetail::standardPylonLayout(part.pixelType).has_value();
    auto source = retain2DSource(builder, part, scratch, capture);
    if (!source) return false;
    const bool imageFormat = CameraAdapterDetail::pylonImageFormat(part.pixelType);
    if (!imageFormat) {
        recordImageRejection(rejection, evidence, PylonImageRejection::Reason::UnsupportedFormat);
        return !isCancelled(cancelled);
    }
    if (!planar) {
        const auto rowBits = CameraAdapterDetail::pylonRowBits(part.width, part.pixelType);
        if (rowBits) {
            const auto rowBytes = (*rowBits + 7U) / 8U;
            std::size_t inputStride = part.hasStride ? part.stride : rowBytes;
            if (!part.hasStride && part.padding <= kSizeMax - inputStride) inputStride += part.padding;
            if (!inputStride) inputStride = rowBytes;
            const bool continuousRows = !part.hasStride && !part.padding && *rowBits % 8U != 0U;
            bool truncated = false;
            if (continuousRows) {
                if (part.height && *rowBits > kSizeMax / part.height) truncated = true;
                else {
                    const auto totalBits = *rowBits * part.height;
                    const auto totalBytes = totalBits > kSizeMax - 7U ? kSizeMax : (totalBits + 7U) / 8U;
                    truncated = part.bytes < totalBytes;
                }
            } else {
                truncated = part.bytes < stereoRequiredBytes(rowBytes, inputStride, part.height);
            }
            if (inputStride < rowBytes)
                recordImageRejection(rejection, evidence, PylonImageRejection::Reason::InvalidStride);
            else if (truncated)
                recordImageRejection(rejection, evidence, PylonImageRejection::Reason::TruncatedBytes);
        }
    }
    auto image = builder.addImage("image", *source, "Image");
    CameraAdapterDetail::applyCapture(image.capture(), capture);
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
    if (!result.IsValid() || !result->GrabSucceeded() || isCancelled(cancelled)) return false;
    const auto payloadType = result->GetPayloadType();
    if (payloadType != Pylon::PayloadType_Image && payloadType != Pylon::PayloadType_ChunkData) return false;
    CameraStereoPartView part;
    part.valid = true; part.data = result->GetBuffer(); part.bytes = result->GetImageSize();
    part.width = result->GetWidth(); part.height = result->GetHeight();
    part.pixelType = result->GetPixelType(); part.padding = result->GetPaddingX();
    part.hasStride = result->GetStride(part.stride); part.paddingReported = true;
    if (!part.data || !part.bytes || part.bytes > result->GetBufferSize() || !part.width || !part.height)
        return false;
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
    part.data = image.GetBuffer(); part.bytes = image.GetImageSize();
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
    if (!readablePart(parts.intensity) && !readablePart(selectedRangePart)) {
        if (!selectedRangePart.IsValid()) report.add(selectedRangePart, StereoReport::Reason::MissingRange);
        else report.add(selectedRangePart, StereoReport::Reason::MissingData);
        if (!parts.intensity.IsValid()) report.add(parts.intensity, StereoReport::Reason::MissingData);
        else report.add(parts.intensity, StereoReport::Reason::MissingData);
        return false;
    }
    applyFrameId(builder, capture);
    bool retained = false;
    std::optional<GraphicsFrameBuilder::SourceComponent> intensityComp, rangeComp, disparityComp;
    if (!parts.originals.empty()) {
        for (const auto& original : parts.originals) {
            auto comp = retainPylonPart(builder, original, _sourceLayout, capture, "component");
            if (!comp) continue;
            retained = true;
            if (parts.intensity.IsValid() && original.index == parts.intensity.index) intensityComp = comp;
            if (parts.range.IsValid() && original.index == parts.range.index) rangeComp = comp;
            if (parts.disparity.IsValid() && original.index == parts.disparity.index) disparityComp = comp;
        }
        if (!intensityComp && readablePart(parts.intensity)) {
            auto comp = retainPylonPart(builder, parts.intensity, _sourceLayout, capture, "intensity");
            if (comp) { intensityComp = comp; retained = true; }
        }
        if (!rangeComp && readablePart(parts.range)) {
            auto comp = retainPylonPart(builder, parts.range, _sourceLayout, capture, "range");
            if (comp) { rangeComp = comp; retained = true; }
        }
        if (!disparityComp && readablePart(parts.disparity)) {
            auto comp = retainPylonPart(builder, parts.disparity, _sourceLayout, capture, "disparity");
            if (comp) { disparityComp = comp; retained = true; }
        }
    } else {
        if (auto comp = retainPylonPart(builder, parts.intensity, _sourceLayout, capture, "intensity")) {
            intensityComp = comp; retained = true;
        }
        if (auto comp = retainPylonPart(builder, parts.range, _sourceLayout, capture, "range")) {
            rangeComp = comp; retained = true;
        }
        if (auto comp = retainPylonPart(builder, parts.disparity, _sourceLayout, capture, "disparity")) {
            disparityComp = comp; retained = true;
        }
    }
    const auto choice = planStereoRange(selectedRangePart, profile, ace, report);
    const bool intensityImage = planStereoIntensityImage(parts.intensity, report);
    const auto& selectedRangeComp = ace ? disparityComp : rangeComp;
    const auto rangeSourceId = pylonPartId(selectedRangePart, ace ? "disparity" : "range");
    const bool intensitySame = readablePart(parts.intensity)
        && parts.intensity.width == selectedRangePart.width
        && parts.intensity.height == selectedRangePart.height;
    const bool rangeIntensity = intensityImage && intensitySame && intensityComp
        && (parts.intensity.pixelType == Pylon::PixelType_Mono8 || parts.intensity.pixelType == Pylon::PixelType_Mono16);
    const bool rangeRgb = intensityImage && intensitySame && intensityComp
        && (parts.intensity.pixelType == Pylon::PixelType_RGB8packed
            || parts.intensity.pixelType == Pylon::PixelType_RGBA8packed);
    std::optional<GraphicsFrameBuilder::Image> imageHandle, rawHandle;
    if (intensityImage && intensityComp) {
        imageHandle = builder.addImage("image", *intensityComp, "Image", "primary");
        imageHandle->descriptor().registration = GraphicsImageRegistration::Unregistered;
        CameraAdapterDetail::applyCapture(imageHandle->capture(), capture);
    }
    std::optional<GraphicsFrameBuilder::Range> rangeHandle;
    if (choice.kind == StereoRangeKind::None) {
        if (choice.rawImage && selectedRangeComp) {
            rawHandle = builder.addImage("range-raw", *selectedRangeComp, "Range", "primary");
            CameraAdapterDetail::applyCapture(rawHandle->capture(), capture);
        }
    } else if (selectedRangeComp) {
        rangeHandle = builder.addRange("range", static_cast<int>(selectedRangePart.width),
            static_cast<int>(selectedRangePart.height), "Range", "primary");
        CameraAdapterDetail::applyCapture(rangeHandle->capture(), capture);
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
    if (rangeIntensity && intensityComp) {
        frame.intensity.samples = intensityComp->channel(0U);
        frame.intensity.scale = 1.0;
        frame.intensity.offset = 0.0;
    }
    if (rangeRgb && intensityComp) {
        frame.color.red = intensityComp->channel(0U);
        frame.color.green = intensityComp->channel(1U);
        frame.color.blue = intensityComp->channel(2U);
    }
    const auto selectedStride = stereoStride(selectedRangePart,
        CameraAdapterDetail::pylonRowBytes(selectedRangePart.width, selectedRangePart.pixelType).value_or(0U));
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto writeFloat = [](float& target, const double value) noexcept {
        target = static_cast<float>(value);
    };
    if (xyz) {
        frame.x.samples = selectedRangeComp->channel(0U);
        frame.y.samples = selectedRangeComp->channel(1U);
        frame.z.samples = selectedRangeComp->channel(2U);
        frame.xyCoordinateMode = RangeFrameXYCoordinateMode::ExplicitXY;
        bool needsValidity = false;
        for (std::size_t y = 0; y < selectedRangePart.height && !needsValidity; ++y)
            for (std::size_t x = 0; x < selectedRangePart.width; ++x) {
                float z = 0.0F;
                if (readCoordZForMask(selectedRangePart, selectedStride, x, y, z) && z <= 0.0F) {
                    needsValidity = true;
                    break;
                }
            }
        if (needsValidity) {
            auto mask = rangeHandle->addValidity(frame.z);
            rangeHandle->descriptor().derivedFromSources.push_back({rangeSourceId, 0U});
            for (int y = 0; y < static_cast<int>(selectedRangePart.height); ++y) {
                auto* const maskRow = mask.row(y);
                if (!maskRow) return false;
                for (int x = 0; x < static_cast<int>(selectedRangePart.width); ++x) {
                    float z = 0.0F;
                    const bool readable = readCoordZForMask(selectedRangePart, selectedStride,
                        static_cast<std::size_t>(x), static_cast<std::size_t>(y), z);
                    maskRow[x] = readable && z > 0.0F ? 1U : 0U;
                }
            }
        }
    } else if (disparity) {
        auto xSamples = rangeHandle->addX<float>();
        auto ySamples = rangeHandle->addY<float>();
        auto zSamples = rangeHandle->addZ<float>();
        rangeHandle->descriptor().derivedFromSources.push_back({rangeSourceId, 0U});
        for (int y = 0; y < static_cast<int>(selectedRangePart.height); ++y) {
            auto* const xRow = xSamples.row(y);
            auto* const yRow = ySamples.row(y);
            auto* const zRow = zSamples.row(y);
            if (!xRow || !yRow || !zRow) return false;
            for (int x = 0; x < static_cast<int>(selectedRangePart.width); ++x) {
                const auto raw = readLittleU16(selectedRangePart, selectedStride,
                    static_cast<std::size_t>(x), static_cast<std::size_t>(y));
                const double scaled = raw ? static_cast<double>(*raw) * profile.coordinateScale
                    + profile.coordinateOffset : nan;
                const double depth = raw && *raw != 0U && scaled > 0.0
                    ? 1000.0 * profile.baseline * profile.focalLength / scaled : nan;
                const bool valid = raw && *raw != 0U && scaled > 0.0
                    && std::isfinite(depth) && depth > 0.0;
                if (!valid) {
                    writeFloat(xRow[x], nan);
                    writeFloat(yRow[x], nan);
                    writeFloat(zRow[x], nan);
                    continue;
                }
                const double z = depth;
                writeFloat(xRow[x], (static_cast<double>(x) + 0.5 - profile.principalPointU) * z / profile.focalLength);
                writeFloat(yRow[x], (static_cast<double>(y) + 0.5 - profile.principalPointV) * z / profile.focalLength);
                writeFloat(zRow[x], z);
            }
        }
    } else {
        frame.z.samples = selectedRangeComp->channel(0U);
        frame.z.scale = profile.coordinateScale;
        frame.z.offset = profile.coordinateOffset;
        frame.z.invalidValue = 0.0;
        auto xSamples = rangeHandle->addX<float>();
        auto ySamples = rangeHandle->addY<float>();
        rangeHandle->descriptor().derivedFromSources.push_back({rangeSourceId, 0U});
        for (int y = 0; y < static_cast<int>(selectedRangePart.height); ++y) {
            auto* const xRow = xSamples.row(y);
            auto* const yRow = ySamples.row(y);
            if (!xRow || !yRow) return false;
            for (int x = 0; x < static_cast<int>(selectedRangePart.width); ++x) {
                const auto raw = readLittleU16(selectedRangePart, selectedStride,
                    static_cast<std::size_t>(x), static_cast<std::size_t>(y));
                const double scaled = raw ? static_cast<double>(*raw) * profile.coordinateScale
                    + profile.coordinateOffset : nan;
                const bool valid = raw && *raw != 0U && scaled > 0.0 && std::isfinite(scaled);
                if (!valid) {
                    writeFloat(xRow[x], nan);
                    writeFloat(yRow[x], nan);
                    continue;
                }
                writeFloat(xRow[x], (static_cast<double>(x) - profile.principalPointU) * scaled / profile.focalLength);
                writeFloat(yRow[x], (static_cast<double>(y) - profile.principalPointV) * scaled / profile.focalLength);
            }
        }
    }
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
    (void)imageRejection;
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
    if (isCancelled(cancelled)) {
        if (storageError) *storageError = GraphicsFrameError::Disconnected;
        return std::nullopt;
    }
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
