#include "BlazeGraphicsFrameAdapter.h"
#include "Camera.h"
#include "CaptureInfo.h"
#include "PackedImageRows.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

namespace {
#define GRAPHICSENGINE_OMP_PARALLEL_FOR _Pragma("omp parallel for")

// Forward declare struct coordinates for blaze 3D
struct Coord3DPoint
{
    float x;
    float y;
    float z;
};

[[nodiscard]] std::size_t bytesPerPixel(const Pylon::EPixelType pixelType) noexcept
{
    switch (pixelType)
    {
    case Pylon::PixelType_Mono8:
    case Pylon::PixelType_Coord3D_C8:
    case Pylon::PixelType_Confidence8:
        return 1U;
    case Pylon::PixelType_Mono16:
    case Pylon::PixelType_Coord3D_C16:
    case Pylon::PixelType_Confidence16:
        return 2U;
    default: return 0U; // not a known unsigned scalar interpretation
    }
}

[[nodiscard]] bool componentStride(const Pylon::CPylonDataComponent& component,
                                   const std::size_t fallbackBytesPerPixel,
                                   std::size_t& stride)
{
    const std::size_t width = static_cast<std::size_t>(component.GetWidth());
    if (component.GetStride(stride))
    {
        return stride > 0U;
    }

    if (fallbackBytesPerPixel == 0U)
    {
        return false;
    }

    if (width != 0U && fallbackBytesPerPixel > (std::numeric_limits<std::size_t>::max)() / width)
    {
        return false;
    }
    const std::size_t packedStride = width * fallbackBytesPerPixel;
    const std::size_t padding = component.GetPaddingX();
    if (packedStride > (std::numeric_limits<std::size_t>::max)() - padding)
    {
        return false;
    }
    stride = packedStride + padding;
    return stride > 0U;
}

[[nodiscard]] std::uint16_t boundedScalar(const BlazeScalarSource& source,
                                                std::size_t x, std::size_t y) noexcept
{
    const auto knownBytes = bytesPerPixel(source.pixelType);
    const auto bytes = knownBytes ? knownBytes : 1U;
    const auto max = (std::numeric_limits<std::size_t>::max)();
    if (!source.data || !source.stride || !bytes || y > max / source.stride || x > max / bytes) return 0U;
    const auto row = y * source.stride;
    const auto column = x * bytes;
    if (column >= source.stride || row > max - column) return 0U;
    const auto offset = row + column;
    if (offset >= source.readableBytes) return 0U;
    std::uint16_t value = 0U;
    std::memcpy(&value, source.data + offset,
                (std::min)({bytes, sizeof(value), source.stride - column, source.readableBytes - offset}));
    return value;
}

[[nodiscard]] std::uint8_t scalarBits(const Pylon::EPixelType pixelType) noexcept
{
    switch (pixelType)
    {
    case Pylon::PixelType_Mono8:
    case Pylon::PixelType_Confidence8:
        return 8U;
    case Pylon::PixelType_Mono16:
    case Pylon::PixelType_Confidence16:
        return 16U;
    default:
        return 0U;
    }
}

void writeScalarComponent(const BlazeScalarSource& component,
                          const std::size_t width,
                          const std::size_t height,
                          float* values)
{
    if (values == nullptr || component.data == nullptr || component.stride == 0U)
    {
        return;
    }

    GRAPHICSENGINE_OMP_PARALLEL_FOR
    for (std::ptrdiff_t ySigned = 0; ySigned < static_cast<std::ptrdiff_t>(height); ++ySigned)
    {
        const auto y = static_cast<std::size_t>(ySigned);
        for (std::size_t x = 0; x < width; ++x)
        {
            values[y * width + x] =
                static_cast<float>(boundedScalar(component, x, y));
        }
    }
}

[[nodiscard]] std::optional<BlazeScalarSource> scalarComponentSource(
    const Pylon::CPylonDataComponent& component,
    const std::size_t width,
    const std::size_t height)
{
    if (!component.IsValid()) return std::nullopt;
    auto pixelType = component.GetPixelType();
    const std::size_t pixelBytes = bytesPerPixel(pixelType) == 2U ? 2U : 1U;
    const auto intMax = static_cast<std::size_t>((std::numeric_limits<int>::max)());

    BlazeScalarSource source;
    source.data = static_cast<const std::uint8_t*>(component.GetData());
    source.pixelType = pixelType;
    source.readableBytes = source.data ? component.GetDataSize() : 0U;
    if (!component.GetWidth() || !component.GetHeight() || component.GetWidth() > intMax
        || component.GetHeight() > intMax)
    {
        // Unusable declared extents: the held bytes are one raw row; the extent mismatch is counted.
        if (source.readableBytes > intMax) return std::nullopt;
        source.pixelType = Pylon::PixelType_Mono8;
        source.width = static_cast<int>(source.readableBytes);
        source.height = 1;
        source.stride = source.readableBytes;
        return source;
    }
    source.width = static_cast<int>(component.GetWidth());
    source.height = static_cast<int>(component.GetHeight());
    std::size_t stride = 0;
    if (!component.GetStride(stride) || stride == 0U)
    {
        // A missing or zero SDK stride reads packed rows plus any padding.
        if (!componentStride(component, pixelBytes, stride)) stride = component.GetWidth() * pixelBytes;
    }
    source.stride = stride;
    return source;
}

[[nodiscard]] bool isFinitePoint(const Coord3DPoint& point) noexcept
{
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

[[nodiscard]] PylonRangeRejection rangeEvidence(
    const BlazeRangeSource& source,
    const std::uint64_t frameSequence,
    const PylonRangeRejection::Reason reason,
    const std::uint64_t minimumRowBytes = 0U,
    const std::uint64_t effectiveStride = 0U,
    const std::uint64_t requestedStorageBytes = 0U)
{
    PylonRangeRejection evidence;
    evidence.reason = reason;
    evidence.width = source.width > 0 ? static_cast<std::uint32_t>(source.width) : 0U;
    evidence.height = source.height > 0 ? static_cast<std::uint32_t>(source.height) : 0U;
    evidence.frameSequence = frameSequence;
    evidence.pixelFormat = static_cast<std::uint64_t>(source.rangePixelType);
    evidence.reportedStride = static_cast<std::uint64_t>(source.reportedCoordinateStride);
    evidence.effectiveStride = effectiveStride;
    evidence.minimumRowBytes = minimumRowBytes;
    evidence.readableBytes = static_cast<std::uint64_t>(source.coordinateReadableBytes);
    const auto requiredStride = std::max(effectiveStride, minimumRowBytes);
    if (requiredStride != 0U && evidence.height != 0U
        && evidence.height <= (std::numeric_limits<std::uint64_t>::max)() / requiredStride)
    {
        evidence.requiredBytes = requiredStride * evidence.height;
    }
    evidence.requestedStorageBytes = requestedStorageBytes;
    return evidence;
}

void recordRangeRejection(std::optional<PylonRangeRejection>* rejection,
                          const PylonRangeRejection& evidence)
{
    if (rejection && !*rejection)
    {
        *rejection = evidence;
    }
}

[[nodiscard]] Coord3DPoint boundedPoint(const BlazeRangeSource& source,
                                         std::size_t x, std::size_t y) noexcept
{
    Coord3DPoint point{};
    const auto max = (std::numeric_limits<std::size_t>::max)();
    if (!source.coordinates || !source.coordinateStride || y > max / source.coordinateStride
        || x > max / sizeof(Coord3DPoint)) return point;
    const auto row = y * source.coordinateStride;
    const auto column = x * sizeof(Coord3DPoint);
    if (column >= source.coordinateStride || row > max - column) return point;
    const auto offset = row + column;
    if (offset >= source.coordinateReadableBytes) return point;
    const auto available = (std::min)({sizeof(point), source.coordinateStride - column,
                                        source.coordinateReadableBytes - offset});
    std::memcpy(&point, source.coordinates + offset, available);
    return point;
}

[[nodiscard]] bool hasInvalidPoint(const BlazeRangeSource& source,
                                   std::size_t width, std::size_t height) noexcept
{
    for (std::size_t y = 0; y < height; ++y)
        for (std::size_t x = 0; x < width; ++x)
            if (!isFinitePoint(boundedPoint(source, x, y))) return true;
    return false;
}

struct BlazeImagePlan
{
    bool present = false;
    int width = 0, height = 0;
    GraphicsImagePixelFormat format = GraphicsImagePixelFormat::Mono8;
    std::size_t rowBytes = 0;
};

[[nodiscard]] bool planScalarImage(const BlazeScalarSource& scalar, const BlazeRangeSource& source,
                                   BlazeImagePlan& plan) noexcept
{
    plan.width = scalar.width > 0 ? scalar.width : source.width;
    plan.height = scalar.height > 0 ? scalar.height : source.height;
    const auto imageHeight = static_cast<std::size_t>(plan.height);
    const auto bpp = bytesPerPixel(scalar.pixelType);
    plan.format = bpp == 2U ? GraphicsImagePixelFormat::Mono16
        : bpp == 3U ? GraphicsImagePixelFormat::RGB24
        : bpp == 4U ? GraphicsImagePixelFormat::Mono32 : GraphicsImagePixelFormat::Mono8;
    plan.rowBytes = GraphicsImageValidation::minimumRowBytes(plan.format, GraphicsImagePacking::Packed, plan.width);
    if (!plan.rowBytes || plan.rowBytes > static_cast<std::size_t>((std::numeric_limits<int>::max)())
        || imageHeight > (std::numeric_limits<std::size_t>::max)() / plan.rowBytes) return false;
    plan.present = true;
    return true;
}

bool buildBlazeToBuilder(
    const BlazeRangeSource& source,
    GraphicsFrameBuilder& builder,
    const CameraAdapterDetail::PylonSourceLayoutScratch& scratch,
    const CameraCaptureFacts* capture,
    const std::uint64_t frameSequence,
    std::optional<PylonRangeRejection>* rejection,
    PylonFrameAnomalies* anomalies)
{
    const auto record = [&](PylonRangeRejection evidence, std::uint32_t part = (std::numeric_limits<std::uint32_t>::max)()) {
        evidence.affectedPart = part == (std::numeric_limits<std::uint32_t>::max)() ? source.rangePartIndex : part;
        if (anomalies) anomalies->add(evidence);
        recordRangeRejection(rejection, evidence);
    };
    // The pylon container path supplies every readable component in actual
    // order, not only the components picked by the calibrated view planner.
    // Synthetic callers use the same selected-source descriptor contract.
    const CameraCaptureFacts emptyCapture{};
    const auto& facts = capture ? *capture : emptyCapture;
    const auto scalarPart = [&](const BlazeScalarSource& scalar, const std::uint32_t ordinal) {
        CameraStereoPartView part;
        part.valid = scalar.data && scalar.readableBytes;
        part.data = scalar.data; part.bytes = scalar.readableBytes;
        part.width = scalar.width > 0 ? scalar.width : source.width;
        part.height = scalar.height > 0 ? scalar.height : source.height;
        part.stride = scalar.stride; part.hasStride = scalar.stride != 0U;
        part.index = ordinal; part.pixelType = scalar.pixelType;
        return part;
    };
    const auto originalPart = [&](CameraStereoPartView fallback) {
        for (const auto& original : source.originalParts)
            if (original.index == fallback.index) return original;
        return fallback;
    };
    CameraStereoPartView coordinate;
    coordinate.valid = source.coordinates && source.coordinateReadableBytes;
    coordinate.data = source.coordinates; coordinate.bytes = source.coordinateReadableBytes;
    coordinate.width = source.width > 0 ? source.width : 0U;
    coordinate.height = source.height > 0 ? source.height : 0U;
    coordinate.stride = source.coordinateStride;
    coordinate.hasStride = source.reportedCoordinateStride != 0U || source.originalParts.empty();
    coordinate.pixelType = source.rangePixelType; coordinate.index = source.rangePartIndex;
    if (source.rangeAsImage && source.rawRange.data && source.rawRange.readableBytes
        && source.originalParts.empty())
        coordinate = scalarPart(source.rawRange, source.rangePartIndex);
    const auto rangeOriginal = originalPart(coordinate);
    const auto intensityOriginal = originalPart(scalarPart(source.intensity, source.intensity.partIndex));
    const auto confidenceOriginal = originalPart(scalarPart(source.confidence, source.confidence.partIndex));
    const auto rangeSourceId = CameraAdapterDetail::pylonPartId(rangeOriginal, "range");
    const auto intensitySourceId = CameraAdapterDetail::pylonPartId(intensityOriginal, "intensity");
    const auto confidenceSourceId = CameraAdapterDetail::pylonPartId(confidenceOriginal, "confidence");
    // The documented native blaze Coord3D_ABC32f format supplies Cartesian XYZ
    // in millimeters. This describes the selected original's fixed meaning,
    // not a capture-time query of the SFNC settings or invalid-data marker.
    const auto geometryFor = [&](const CameraStereoPartView& part) {
        return !source.rangeAsImage && rangeOriginal.valid
            && part.index == rangeOriginal.index
            && source.rangePixelType == Pylon::PixelType_Coord3D_ABC32f
            && part.pixelType == Pylon::PixelType_Coord3D_ABC32f
            ? CameraAdapterDetail::PylonOriginalGeometry::BlazeCartesianMillimeter
            : CameraAdapterDetail::PylonOriginalGeometry::Unspecified;
    };
    bool retained = false;
    bool rangeAlias = false, intensityAlias = false, confidenceAlias = false;
    if (!source.originalParts.empty()) {
        for (const auto& part : source.originalParts) {
            bool exactImageView = false;
            retained = CameraAdapterDetail::retainPylonPart(builder, part, scratch, facts, "component",
                &exactImageView, geometryFor(part)) || retained;
            if (rangeOriginal.valid && part.index == rangeOriginal.index) rangeAlias = exactImageView;
            if (intensityOriginal.valid && part.index == intensityOriginal.index) intensityAlias = exactImageView;
            if (confidenceOriginal.valid && part.index == confidenceOriginal.index) confidenceAlias = exactImageView;
        }
    } else {
        retained = CameraAdapterDetail::retainPylonPart(builder, rangeOriginal, scratch, facts, "range",
            &rangeAlias, geometryFor(rangeOriginal)) || retained;
        retained = CameraAdapterDetail::retainPylonPart(builder, intensityOriginal, scratch, facts, "intensity", &intensityAlias) || retained;
        retained = CameraAdapterDetail::retainPylonPart(builder, confidenceOriginal, scratch, facts, "confidence", &confidenceAlias) || retained;
    }
    const bool hasRange = source.coordinates && source.coordinateReadableBytes != 0U && !source.rangeAsImage;
    const bool rawRangeImage = source.rangeAsImage && source.rawRange.data && source.rawRange.readableBytes
        && bytesPerPixel(source.rawRange.pixelType);
    const bool intensityPresent = source.hasIntensity && source.intensity.data && source.intensity.readableBytes
        && bytesPerPixel(source.intensity.pixelType);
    const bool confidencePresent = source.hasConfidence && source.confidence.data && source.confidence.readableBytes
        && bytesPerPixel(source.confidence.pixelType);
    const auto intensityPartIndex = source.intensity.partIndex == (std::numeric_limits<std::uint32_t>::max)()
        ? 1U : source.intensity.partIndex;
    const auto confidencePartIndex = source.confidence.partIndex == (std::numeric_limits<std::uint32_t>::max)()
        ? 2U : source.confidence.partIndex;
    if (source.hasIntensity && !intensityPresent)
        record(rangeEvidence(source, frameSequence, source.intensity.data && source.intensity.readableBytes
            ? PylonRangeRejection::Reason::UnsupportedFormat : PylonRangeRejection::Reason::MissingData), intensityPartIndex);
    if (source.hasConfidence && !confidencePresent)
        record(rangeEvidence(source, frameSequence, source.confidence.data && source.confidence.readableBytes
            ? PylonRangeRejection::Reason::UnsupportedFormat : PylonRangeRejection::Reason::MissingData), confidencePartIndex);
    if (source.rangeAsImage && source.rawRange.data && source.rawRange.readableBytes && !rawRangeImage)
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::UnsupportedFormat));
    const auto sameExtent = [&](const BlazeScalarSource& scalar) {
        return (scalar.width <= 0 || scalar.width == source.width)
            && (scalar.height <= 0 || scalar.height == source.height);
    };
    const bool intensitySame = sameExtent(source.intensity);
    const bool confidenceSame = sameExtent(source.confidence);
    const bool confidenceImage = confidencePresent && (!hasRange || !confidenceSame);
    if (!hasRange && !intensityPresent && !confidenceImage && !rawRangeImage)
    {
        record(rangeEvidence(source, frameSequence,
            source.coordinates ? PylonRangeRejection::Reason::MissingRange : PylonRangeRejection::Reason::MissingData));
        return retained;
    }
    const auto minimumRowBytes = source.width > 0
        && static_cast<std::uint64_t>(source.width)
            <= (std::numeric_limits<std::uint64_t>::max)() / sizeof(Coord3DPoint)
        ? static_cast<std::uint64_t>(source.width) * sizeof(Coord3DPoint) : 0U;
    if (source.width <= 0 || source.height <= 0) {
        record(rangeEvidence(source, frameSequence,
            PylonRangeRejection::Reason::InvalidDimensions, minimumRowBytes));
        return false;
    }
    if (!hasRange && !rawRangeImage)
        record(rangeEvidence(source, frameSequence,
            PylonRangeRejection::Reason::MissingRange, minimumRowBytes));
    else if (rawRangeImage)
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::UnsupportedFormat));
    if (hasRange && source.coordinateStride < minimumRowBytes)
        record(rangeEvidence(source, frameSequence,
            PylonRangeRejection::Reason::StrideBelowMinimum, minimumRowBytes, source.coordinateStride));
    if (hasRange && source.coordinateStride != 0U && static_cast<std::size_t>(source.height)
             > source.coordinateReadableBytes / source.coordinateStride)
        record(rangeEvidence(source, frameSequence,
            PylonRangeRejection::Reason::TruncatedData, minimumRowBytes, source.coordinateStride));

    const std::size_t width = static_cast<std::size_t>(source.width);
    const std::size_t height = static_cast<std::size_t>(source.height);
    const auto diagnoseScalar = [&](const BlazeScalarSource& scalar, bool present, std::uint32_t part) {
        if (!present) return;
        const auto bytes = bytesPerPixel(scalar.pixelType);
        const auto scalarWidth = static_cast<std::size_t>(scalar.width > 0 ? scalar.width : source.width);
        const auto scalarHeight = static_cast<std::size_t>(scalar.height > 0 ? scalar.height : source.height);
        const auto scalarEvidence = [&](PylonRangeRejection::Reason reason) {
            auto result = rangeEvidence(source, frameSequence, reason);
            result.width = static_cast<std::uint32_t>(scalarWidth);
            result.height = static_cast<std::uint32_t>(scalarHeight);
            result.pixelFormat = static_cast<std::uint64_t>(scalar.pixelType);
            result.reportedStride = scalar.stride;
            result.effectiveStride = scalar.stride;
            result.readableBytes = scalar.readableBytes;
            return result;
        };
        if (scalar.pixelType != Pylon::PixelType_Mono8 && scalar.pixelType != Pylon::PixelType_Mono16
            && scalar.pixelType != Pylon::PixelType_Confidence8 && scalar.pixelType != Pylon::PixelType_Confidence16)
            record(scalarEvidence(PylonRangeRejection::Reason::UnsupportedFormat), part);
        if (bytes && (!scalar.stride || scalarWidth > (std::numeric_limits<std::size_t>::max)() / bytes
                      || scalar.stride < scalarWidth * bytes))
            record(scalarEvidence(PylonRangeRejection::Reason::StrideBelowMinimum), part);
        if (scalar.stride && scalarHeight > scalar.readableBytes / scalar.stride)
            record(scalarEvidence(PylonRangeRejection::Reason::TruncatedData), part);
    };
    const auto intensityPart = intensityPartIndex;
    const auto confidencePart = confidencePartIndex;
    diagnoseScalar(source.intensity, intensityPresent, intensityPart);
    diagnoseScalar(source.confidence, confidencePresent, confidencePart);
    if (intensityPresent && !intensitySame)
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::InvalidDimensions), intensityPart);
    if (confidencePresent && !confidenceSame)
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::InvalidDimensions), confidencePart);
    const bool allValid = !hasRange || !hasInvalidPoint(source, width, height);
    // The consumer derives the point cloud from the range; the RGB channel gives its points
    // the grayscale colours of the intensity.
    const bool includeIntensity = intensityPresent && intensitySame;
    const bool includeConfidence = confidencePresent && confidenceSame;

    GraphicsRangeChannel channels = GraphicsRangeChannel::XY;
    if (!allValid) channels |= GraphicsRangeChannel::ValidMask;
    if (includeIntensity) channels |= GraphicsRangeChannel::Intensity | GraphicsRangeChannel::Rgb;
    if (includeConfidence) channels |= GraphicsRangeChannel::Confidence;

    // The builder obtains all samples in one block, so every part is added before any
    // sample is accessed. A range the builder cannot lay out is reported before adding.
    const auto count = width * height;
    const std::size_t rangeBytesPerSample = sizeof(float) * 3U + (!allValid ? 1U : 0U)
        + (includeIntensity ? sizeof(float) + 3U : 0U) + (includeConfidence ? sizeof(float) : 0U);
    if (hasRange && (count > (std::numeric_limits<std::size_t>::max)() / rangeBytesPerSample
            || count > static_cast<std::size_t>((std::numeric_limits<int>::max)()))) {
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::SizeLimitExceeded,
            minimumRowBytes, source.coordinateStride));
        return false;
    }
    BlazeImagePlan intensityLayout, confidenceLayout, rawRangeLayout;
    if ((intensityPresent && !planScalarImage(source.intensity, source, intensityLayout))
        || (confidenceImage && !planScalarImage(source.confidence, source, confidenceLayout))
        || (rawRangeImage && !planScalarImage(source.rawRange, source, rawRangeLayout))) {
        return false;
    }
    std::size_t requestedBytes = 0U;
    const auto addBytes = [&](const BlazeImagePlan& plan) {
        if (plan.present) requestedBytes += plan.rowBytes * static_cast<std::size_t>(plan.height);
    };
    if (intensityPresent) addBytes(intensityLayout);
    if (confidenceImage) addBytes(confidenceLayout);
    if (rawRangeImage) addBytes(rawRangeLayout);
    if (hasRange) requestedBytes += count * rangeBytesPerSample;

    auto addScalarImage = [&](const BlazeScalarSource& scalar, const BlazeImagePlan& plan,
                              const CameraStereoPartView& original, const std::string_view sourceId,
                              const bool exactImageView, const char* id, const char* label) {
        const bool alias = original.width == static_cast<std::size_t>(plan.width)
            && original.height == static_cast<std::size_t>(plan.height)
            && exactImageView;
        auto image = alias ? builder.addSourceImageView(id, sourceId, 0U, label, "primary")
            : builder.addImage(id, plan.width, plan.height, plan.format, label, "primary");
        if (!alias) image.descriptor().derivedFromSources.push_back({std::string(sourceId), 0U});
        image->bitsPerPixel = GraphicsImageValidation::storedBitsPerPixel(image->pixelFormat, image->packing);
        image->sourceFormat = static_cast<int>(scalar.pixelType);
        image->frameSequence = frameSequence;
        if (capture) CameraAdapterDetail::applyCapture(image.capture(), *capture);
        return image;
    };
    std::optional<GraphicsFrameBuilder::Image> intensityHandle, confidenceHandle, rawHandle;
    if (intensityPresent) intensityHandle = addScalarImage(source.intensity, intensityLayout, intensityOriginal,
        intensitySourceId, intensityAlias, "image", "Intensity");
    if (confidenceImage) confidenceHandle = addScalarImage(source.confidence, confidenceLayout, confidenceOriginal,
        confidenceSourceId, confidenceAlias, "confidence", "Confidence");
    if (rawRangeImage) rawHandle = addScalarImage(source.rawRange, rawRangeLayout, rangeOriginal,
        rangeSourceId, rangeAlias, "range-raw", "Range");
    std::optional<GraphicsFrameBuilder::Range> rangeHandle;
    if (hasRange) {
        rangeHandle = builder.addRange("range", source.width, source.height, channels, "Range", "primary");
        rangeHandle->descriptor().derivedFromSources.push_back({rangeSourceId, 0U});
        if (includeIntensity) rangeHandle->descriptor().derivedFromSources.push_back({intensitySourceId, 0U});
        if (includeConfidence) rangeHandle->descriptor().derivedFromSources.push_back({confidenceSourceId, 0U});
        if (capture) CameraAdapterDetail::applyCapture(rangeHandle->capture(), *capture);
    }
    bool storageFailed = false;
    const auto recordStorage = [&]() {
        if (storageFailed) return;
        storageFailed = true;
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::StorageRefused,
            minimumRowBytes, source.coordinateStride, requestedBytes));
    };
    const auto fillScalarImage = [&](const BlazeScalarSource& scalar, const BlazeImagePlan& plan,
                                     std::optional<GraphicsFrameBuilder::Image>& handle) {
        if (!handle) return;
        if (handle->descriptor().sampleAliases.empty()) {
            std::uint8_t* const destination = handle->data();
            if (!destination) { recordStorage(); return; }
            CameraAdapterDetail::copyPackedRows(destination, plan.rowBytes,
                static_cast<std::size_t>(plan.height), scalar.data, scalar.readableBytes, scalar.stride);
        }
        if (hasRange && plan.width == source.width && plan.height == source.height) {
            auto& descriptor = handle->descriptor();
            descriptor.registration = GraphicsImageRegistration::RegisteredToRange;
            descriptor.registeredResourceId = "range";
        }
    };
    if (intensityPresent) fillScalarImage(source.intensity, intensityLayout, intensityHandle);
    if (confidenceImage) fillScalarImage(source.confidence, confidenceLayout, confidenceHandle);
    if (rawRangeImage) fillScalarImage(source.rawRange, rawRangeLayout, rawHandle);
    if (storageFailed) return false;
    if (!hasRange) return intensityPresent || confidenceImage || rawRangeImage;

    float* const xValues = rangeHandle->x();
    float* const yValues = rangeHandle->y();
    float* const zValues = rangeHandle->z();
    std::uint8_t* const mask = rangeHandle->validMask();
    std::uint8_t* const rgb = rangeHandle->rgb();
    if (!xValues || !yValues || !zValues) { recordStorage(); return false; }
    for (std::size_t y = 0; y < height; ++y)
    {
        for (std::size_t x = 0; x < width; ++x)
        {
            const std::size_t index = y * width + x;
            const Coord3DPoint point = boundedPoint(source, x, y);
            const bool valid = isFinitePoint(point);

            xValues[index] = point.x;
            yValues[index] = point.y;
            zValues[index] = point.z;
            if (mask != nullptr)
            {
                mask[index] = valid ? 1U : 0U;
            }
            if (rgb != nullptr)
            {
                const auto scalar = boundedScalar(source.intensity, x, y);
                const std::uint8_t gray = static_cast<std::uint8_t>(
                    scalarBits(source.intensity.pixelType) == 16U ? scalar >> 8U : scalar);
                const std::size_t colorOffset = index * 3U;
                rgb[colorOffset] = gray;
                rgb[colorOffset + 1U] = gray;
                rgb[colorOffset + 2U] = gray;
            }
        }
    }

    if (includeIntensity)
    {
        writeScalarComponent(source.intensity, width, height, rangeHandle->intensity());
    }
    if (includeConfidence)
    {
        writeScalarComponent(source.confidence, width, height, rangeHandle->confidence());
    }

    RangeFrame& frame = **rangeHandle;
    frame.lengthUnit = GraphicsLengthUnit::Millimeter;
    frame.xyCoordinateMode = RangeFrameXYCoordinateMode::ExplicitXY;
    const auto describe = [](MeasurementFieldDescriptor& field, const char* id, const char* name,
                             const char* unit, const MeasurementValueDomain domain, const std::uint8_t bits) {
        field.id.assign(id); field.displayName.assign(name); field.unitSymbol.assign(unit);
        field.domain = domain; field.sampleKind = MeasurementSampleKind::GridSample; field.bitsPerSample = bits;
    };
    frame.intensityBits = includeIntensity ? scalarBits(source.intensity.pixelType) : 0U;
    frame.confidenceBits = includeConfidence ? scalarBits(source.confidence.pixelType) : 0U;
    describe(frame.rangeField, "basler.blaze.z-coordinate", "Z coordinate", "mm",
             MeasurementValueDomain::Calibrated, 32U);
    describe(frame.intensityField, "basler.blaze.intensity", "Intensity", "",
             MeasurementValueDomain::Native, frame.intensityBits);
    describe(frame.confidenceField, "basler.blaze.confidence", "Confidence", "",
             MeasurementValueDomain::Native, frame.confidenceBits);
    frame.sensorType.assign("Basler blaze");
    InitialView3D view;
    view.lookDirection = {0.0, 0.0, 1.0};
    view.viewUp = {0.0, -1.0, 0.0};
    view.parallelProjection = false;
    view.distanceScale = 1.0;
    rangeHandle->initialView() = view;
    return true;
}

} // namespace

bool BlazeGraphicsFrameAdapter::convertSourceToBuilder(
    const BlazeRangeSource& source,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts* capture,
    std::uint64_t frameSequence,
    std::optional<PylonRangeRejection>* rejection,
    PylonFrameAnomalies* anomalies) const
{
    return buildBlazeToBuilder(source, builder, _sourceLayout, capture, frameSequence, rejection, anomalies);
}

std::optional<GraphicsFrame> BlazeGraphicsFrameAdapter::convertSource(
    const BlazeRangeSource& source,
    GraphicsFrameContextSource& contextSource,
    std::uint64_t frameSequence,
    std::optional<PylonRangeRejection>* rejection,
    PylonFrameAnomalies* anomalies,
    const CameraCaptureFacts* capture) const
{
    GraphicsFrameBuilder builder(contextSource);
    if (!convertSourceToBuilder(source, builder, capture, frameSequence, rejection, anomalies))
        return std::nullopt;
    auto published = builder.publish();
    if (!published) return std::nullopt;
    return std::move(published).value();
}

bool BlazeGraphicsFrameAdapter::convertGraphicsFrameToBuilder(
    const Pylon::CPylonDataContainer& container,
    GraphicsFrameBuilder& builder,
    const CameraCaptureFacts* capture,
    std::uint64_t frameSequence,
    std::optional<PylonRangeRejection>* rejection,
    PylonFrameAnomalies* anomalies) const
{
    struct Parts {
        Pylon::CPylonDataComponent range, intensity, confidence;
        std::uint32_t rangeIndex = (std::numeric_limits<std::uint32_t>::max)();
        std::uint32_t intensityIndex = (std::numeric_limits<std::uint32_t>::max)();
        std::uint32_t confidenceIndex = (std::numeric_limits<std::uint32_t>::max)();
    } parts;
    std::vector<CameraStereoPartView> originalParts;
    for (std::size_t i = 0; i < container.GetDataComponentCount(); ++i) {
        auto part = container.GetDataComponent(i);
        if (!part.IsValid()) continue;
        auto original = CameraAdapterDetail::pylonPartView(part, static_cast<std::uint32_t>(i));
        if (original.data && original.bytes) originalParts.push_back(original);
        switch (part.GetComponentType()) {
        case Pylon::ComponentType_Range: if (!parts.range.IsValid()) { parts.range = part; parts.rangeIndex = static_cast<std::uint32_t>(i); } break;
        case Pylon::ComponentType_Intensity: if (!parts.intensity.IsValid()) { parts.intensity = part; parts.intensityIndex = static_cast<std::uint32_t>(i); } break;
        case Pylon::ComponentType_Confidence: if (!parts.confidence.IsValid()) { parts.confidence = part; parts.confidenceIndex = static_cast<std::uint32_t>(i); } break;
        default: break;
        }
    }
    const auto& range = parts.range;
    const auto hasData = [](const Pylon::CPylonDataComponent& part) {
        return part.IsValid() && part.GetData() && part.GetDataSize() != 0U;
    };
    const auto& reference = hasData(range) ? range : hasData(parts.intensity) ? parts.intensity : parts.confidence;
    if (!hasData(reference)) {
        recordRangeRejection(rejection, rangeEvidence({}, frameSequence, PylonRangeRejection::Reason::MissingRange));
        bool retained = false;
        const CameraCaptureFacts emptyCapture{};
        for (const auto& original : originalParts)
            retained = CameraAdapterDetail::retainPylonPart(builder, original, _sourceLayout,
                capture ? *capture : emptyCapture, "component") || retained;
        return retained;
    }
    auto width = static_cast<std::size_t>(reference.GetWidth());
    auto height = static_cast<std::size_t>(reference.GetHeight());
    const auto intMax = static_cast<std::size_t>((std::numeric_limits<int>::max)());
    BlazeRangeSource source;
    source.originalParts = std::move(originalParts);
    source.rangePartIndex = parts.rangeIndex;
    const bool degenerate = !width || !height || width > intMax || height > intMax;
    if (degenerate) {
        // Unusable declared extents: the reference part is published as one raw row and counted.
        if (reference.GetDataSize() > intMax) {
            return false;
        }
        width = reference.GetDataSize(); height = 1U;
        auto evidence = rangeEvidence({}, frameSequence, PylonRangeRejection::Reason::InvalidDimensions);
        evidence.affectedPart = hasData(range) ? parts.rangeIndex
            : hasData(parts.intensity) ? parts.intensityIndex : parts.confidenceIndex;
        evidence.readableBytes = reference.GetDataSize();
        if (anomalies) anomalies->add(evidence);
        recordRangeRejection(rejection, evidence);
    }
    source.width = static_cast<int>(width); source.height = static_cast<int>(height);
    if (hasData(range)) {
        source.coordinates = static_cast<const std::uint8_t*>(range.GetData());
        source.coordinateReadableBytes = range.GetDataSize();
        source.rangePixelType = range.GetPixelType();
        if (range.GetStride(source.reportedCoordinateStride)) source.coordinateStride = source.reportedCoordinateStride;
        if (source.coordinateStride == 0U && !componentStride(range, sizeof(Coord3DPoint), source.coordinateStride))
            source.coordinateStride = width * sizeof(Coord3DPoint);
        if (degenerate) {
            source.rangeAsImage = true;
            source.rangePixelType = Pylon::PixelType_Mono8;
            source.coordinateStride = width;
            source.rawRange = {source.coordinates, width, Pylon::PixelType_Mono8, source.coordinateReadableBytes};
        } else if (source.rangePixelType != Pylon::PixelType_Coord3D_ABC32f) {
            source.rangeAsImage = true;
            source.rawRange = {source.coordinates, source.coordinateStride, source.rangePixelType, source.coordinateReadableBytes};
        }
    } else {
        recordRangeRejection(rejection, rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::MissingRange));
    }
    if (const auto intensity = scalarComponentSource(parts.intensity, width, height)) {
        source.intensity = *intensity; source.intensity.partIndex = parts.intensityIndex; source.hasIntensity = true;
    }
    if (const auto confidence = scalarComponentSource(parts.confidence, width, height)) {
        source.confidence = *confidence; source.confidence.partIndex = parts.confidenceIndex; source.hasConfidence = true;
    }
    return buildBlazeToBuilder(source, builder, _sourceLayout, capture, frameSequence, rejection, anomalies);
}
