#include "BlazeGraphicsFrameAdapter.h"
#include "Camera.h"
#include "CaptureInfo.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

namespace {

struct Coord3DPoint
{
    float x;
    float y;
    float z;
};

[[nodiscard]] std::size_t scalarBytesPerPixel(const Pylon::EPixelType pixelType) noexcept
{
    switch (pixelType)
    {
    case Pylon::PixelType_Mono8:
    case Pylon::PixelType_Mono8signed:
    case Pylon::PixelType_Coord3D_C8:
    case Pylon::PixelType_Confidence8:
        return 1U;
    case Pylon::PixelType_Mono16:
    case Pylon::PixelType_Coord3D_C16:
    case Pylon::PixelType_Confidence16:
        return 2U;
    default:
        return 0U;
    }
}

[[nodiscard]] std::uint8_t scalarBits(const Pylon::EPixelType pixelType) noexcept
{
    const auto bytes = scalarBytesPerPixel(pixelType);
    return bytes ? static_cast<std::uint8_t>(bytes * 8U) : 0U;
}

[[nodiscard]] bool scalarImageFormat(const Pylon::EPixelType pixelType) noexcept
{
    return scalarBytesPerPixel(pixelType) != 0U
        && CameraAdapterDetail::standardPylonLayout(pixelType).has_value();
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

[[nodiscard]] PylonRangeRejection rangeEvidence(
    const BlazeRangeSource& source,
    const std::uint64_t frameSequence,
    const PylonRangeRejection::Reason reason,
    const std::uint64_t minimumRowBytes = 0U,
    const std::uint64_t effectiveStride = 0U)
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

[[nodiscard]] std::optional<BlazeScalarSource> scalarComponentSource(
    const Pylon::CPylonDataComponent& component)
{
    if (!component.IsValid()) return std::nullopt;
    auto pixelType = component.GetPixelType();
    const std::size_t pixelBytes = scalarBytesPerPixel(pixelType) == 2U ? 2U : 1U;
    const auto intMax = static_cast<std::size_t>((std::numeric_limits<int>::max)());

    BlazeScalarSource source;
    source.data = static_cast<const std::uint8_t*>(component.GetData());
    source.pixelType = pixelType;
    source.readableBytes = source.data ? component.GetDataSize() : 0U;
    if (!component.GetWidth() || !component.GetHeight() || component.GetWidth() > intMax
        || component.GetHeight() > intMax)
    {
        // Keep the reported format; the unsupported extent still makes the part unusable.
        source.width = 0;
        source.height = 0;
        source.stride = 0U;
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
    std::optional<GraphicsFrameBuilder::SourceComponent> rangeComp, intensityComp, confidenceComp;
    if (!source.originalParts.empty()) {
        for (const auto& part : source.originalParts) {
            auto comp = CameraAdapterDetail::retainPylonPart(builder, part, scratch, facts, "component",
                geometryFor(part));
            if (!comp) continue;
            retained = true;
            if (rangeOriginal.valid && part.index == rangeOriginal.index) rangeComp = comp;
            if (intensityOriginal.valid && part.index == intensityOriginal.index) intensityComp = comp;
            if (confidenceOriginal.valid && part.index == confidenceOriginal.index) confidenceComp = comp;
        }
    } else {
        if (auto comp = CameraAdapterDetail::retainPylonPart(builder, rangeOriginal, scratch, facts, "range",
                geometryFor(rangeOriginal))) { rangeComp = comp; retained = true; }
        if (auto comp = CameraAdapterDetail::retainPylonPart(builder, intensityOriginal, scratch, facts, "intensity")) {
            intensityComp = comp; retained = true;
        }
        if (auto comp = CameraAdapterDetail::retainPylonPart(builder, confidenceOriginal, scratch, facts, "confidence")) {
            confidenceComp = comp; retained = true;
        }
    }
    const bool hasRange = source.coordinates && source.coordinateReadableBytes != 0U && !source.rangeAsImage
        && source.rangePixelType == Pylon::PixelType_Coord3D_ABC32f && rangeComp.has_value();
    const bool rawRangePossible = source.rangeAsImage && source.rawRange.data && source.rawRange.readableBytes
        && scalarImageFormat(source.rawRange.pixelType);
    const bool rawRangeImage = rawRangePossible && rangeComp.has_value();
    const bool intensityPossible = source.hasIntensity && source.intensity.data && source.intensity.readableBytes
        && scalarImageFormat(source.intensity.pixelType);
    const bool confidencePossible = source.hasConfidence && source.confidence.data && source.confidence.readableBytes
        && scalarImageFormat(source.confidence.pixelType);
    const bool intensityPresent = intensityPossible && intensityComp.has_value();
    const bool confidencePresent = confidencePossible && confidenceComp.has_value();
    const auto intensityPartIndex = source.intensity.partIndex == (std::numeric_limits<std::uint32_t>::max)()
        ? 1U : source.intensity.partIndex;
    const auto confidencePartIndex = source.confidence.partIndex == (std::numeric_limits<std::uint32_t>::max)()
        ? 2U : source.confidence.partIndex;
    if (source.hasIntensity && !intensityPossible)
        record(rangeEvidence(source, frameSequence, source.intensity.data && source.intensity.readableBytes
            ? PylonRangeRejection::Reason::UnsupportedFormat : PylonRangeRejection::Reason::MissingData), intensityPartIndex);
    if (source.hasConfidence && !confidencePossible)
        record(rangeEvidence(source, frameSequence, source.confidence.data && source.confidence.readableBytes
            ? PylonRangeRejection::Reason::UnsupportedFormat : PylonRangeRejection::Reason::MissingData), confidencePartIndex);
    if (source.rangeAsImage && source.rawRange.data && source.rawRange.readableBytes && !rawRangePossible)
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

    const auto diagnoseScalar = [&](const BlazeScalarSource& scalar, bool present, std::uint32_t part) {
        if (!present) return;
        const auto bytes = scalarBytesPerPixel(scalar.pixelType);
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
        if (!scalarImageFormat(scalar.pixelType))
            record(scalarEvidence(PylonRangeRejection::Reason::UnsupportedFormat), part);
        if (bytes && (!scalar.stride || scalarWidth > (std::numeric_limits<std::size_t>::max)() / bytes
                      || scalar.stride < scalarWidth * bytes))
            record(scalarEvidence(PylonRangeRejection::Reason::StrideBelowMinimum), part);
        if (scalar.stride && scalarHeight > scalar.readableBytes / scalar.stride)
            record(scalarEvidence(PylonRangeRejection::Reason::TruncatedData), part);
    };
    diagnoseScalar(source.intensity, intensityPossible, intensityPartIndex);
    diagnoseScalar(source.confidence, confidencePossible, confidencePartIndex);
    if (intensityPresent && !intensitySame)
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::InvalidDimensions), intensityPartIndex);
    if (confidencePresent && !confidenceSame)
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::InvalidDimensions), confidencePartIndex);
    const bool includeIntensity = intensityPresent && intensitySame;
    const bool includeConfidence = confidencePresent && confidenceSame;

    if (hasRange && static_cast<std::size_t>(source.height)
            > (std::numeric_limits<std::size_t>::max)() / static_cast<std::size_t>(source.width)) {
        record(rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::SizeLimitExceeded,
            minimumRowBytes, source.coordinateStride));
        return false;
    }

    const auto addScalarImage = [&](const BlazeScalarSource& scalar,
                                    const std::optional<GraphicsFrameBuilder::SourceComponent>& comp,
                                    const char* id, const char* label) -> std::optional<GraphicsFrameBuilder::Image> {
        if (!comp) return std::nullopt;
        auto image = builder.addImage(id, *comp, label, "primary");
        if (capture) CameraAdapterDetail::applyCapture(image.capture(), *capture);
        image.capture().content = comp->capture().content;
        const auto imageWidth = scalar.width > 0 ? scalar.width : source.width;
        const auto imageHeight = scalar.height > 0 ? scalar.height : source.height;
        if (hasRange && imageWidth == source.width && imageHeight == source.height) {
            auto& descriptor = image.descriptor();
            descriptor.registration = GraphicsImageRegistration::RegisteredToRange;
            descriptor.registeredResourceId = "range";
        }
        return image;
    };
    std::optional<GraphicsFrameBuilder::Image> intensityHandle, confidenceHandle, rawHandle;
    if (intensityPresent) intensityHandle = addScalarImage(source.intensity, intensityComp, "image", "Intensity");
    if (confidenceImage) confidenceHandle = addScalarImage(source.confidence, confidenceComp, "confidence", "Confidence");
    if (rawRangeImage) rawHandle = addScalarImage(source.rawRange, rangeComp, "range-raw", "Range");
    std::optional<GraphicsFrameBuilder::Range> rangeHandle;
    if (hasRange) {
        rangeHandle = builder.addRange("range", source.width, source.height, "Range", "primary");
        if (capture) CameraAdapterDetail::applyCapture(rangeHandle->capture(), *capture);
    }
    if (!hasRange) return intensityPresent || confidenceImage || rawRangeImage;
    if (!rangeHandle || !rangeComp) return false;
    auto& frame = **rangeHandle;
    frame.lengthUnit = GraphicsLengthUnit::Millimeter;
    frame.xyCoordinateMode = RangeFrameXYCoordinateMode::ExplicitXY;
    frame.x.samples = rangeComp->channel(0U);
    frame.y.samples = rangeComp->channel(1U);
    frame.z.samples = rangeComp->channel(2U);
    if (source.invalidTuple) {
        const auto addMarkerFacts = [&](GraphicsCaptureInfo& info) {
            info.attributes.setBoolean("Scan3dInvalidDataFlag", true);
            const std::array<const char*, 3> names{"Scan3dInvalidDataValue[CoordinateA]",
                "Scan3dInvalidDataValue[CoordinateB]", "Scan3dInvalidDataValue[CoordinateC]"};
            for (std::size_t i = 0; i < names.size(); ++i) {
                const double value = (*source.invalidTuple)[i];
                if (std::isfinite(value)) info.attributes.setReal(names[i], value, "mm");
                else if (std::isnan(value)) info.attributes.setText(names[i], "NaN");
                else info.attributes.setText(names[i], value > 0.0 ? "+Inf" : "-Inf");
            }
        };
        addMarkerFacts(rangeComp->capture());
        addMarkerFacts(rangeHandle->capture());
    }
    // A reported finite sentinel is meaningful for the complete point, not
    // for an individual coordinate (a real center pixel can have X=Y=0).
    if (source.invalidTuple && std::any_of(source.invalidTuple->begin(), source.invalidTuple->end(),
            [](double value) { return std::isfinite(value); })) {
        const auto match = [&](std::size_t x, std::size_t y) {
            if (source.coordinateStride < sizeof(Coord3DPoint)
                || x >= source.coordinateStride / sizeof(Coord3DPoint)
                || y > (std::numeric_limits<std::size_t>::max)() / source.coordinateStride) return false;
            const auto row = y * source.coordinateStride;
            const auto offset = x * sizeof(Coord3DPoint);
            if (row > source.coordinateReadableBytes || offset > source.coordinateReadableBytes - row
                || sizeof(Coord3DPoint) > source.coordinateReadableBytes - row - offset) return false;
            for (std::size_t i = 0; i < 3U; ++i) {
                const auto* data = source.coordinates + row + offset + i * sizeof(float);
                const std::uint32_t bits = static_cast<std::uint32_t>(data[0])
                    | static_cast<std::uint32_t>(data[1]) << 8U
                    | static_cast<std::uint32_t>(data[2]) << 16U
                    | static_cast<std::uint32_t>(data[3]) << 24U;
                float value;
                std::memcpy(&value, &bits, sizeof(value));
                const float marker = static_cast<float>((*source.invalidTuple)[i]);
                if (std::isnan(marker) ? !std::isnan(value) : value != marker) return false;
            }
            return true;
        };
        bool found = false;
        for (int y = 0; y < source.height && !found; ++y)
            for (int x = 0; x < source.width && !found; ++x) found = match(x, y);
        if (found) {
            auto validity = rangeHandle->addValidity(frame.z);
            frame.x.validity = frame.y.validity = frame.z.validity;
            for (int y = 0; y < source.height; ++y) {
                auto* row = validity.row(y);
                if (!row) return false;
                for (int x = 0; x < source.width; ++x) row[x] = match(x, y) ? 0U : 1U;
            }
            rangeHandle->descriptor().derivedFromSources.push_back({CameraAdapterDetail::pylonPartId(rangeOriginal, "range"), 0U});
        }
    }

    describeRangeField(frame.rangeField, "basler.blaze.z-coordinate", "Z coordinate", "mm",
                       MeasurementValueDomain::Calibrated, 32U);
    describeRangeField(frame.intensityField, "basler.blaze.intensity", "Intensity", "",
                       MeasurementValueDomain::Native, includeIntensity ? scalarBits(source.intensity.pixelType) : 0U);
    describeRangeField(frame.confidenceField, "basler.blaze.confidence", "Confidence", "",
                       MeasurementValueDomain::Native, includeConfidence ? scalarBits(source.confidence.pixelType) : 0U);
    if (includeIntensity && intensityComp) {
        const auto channel = intensityComp->channel(0U);
        frame.intensity.samples = channel;
        frame.color.red = channel;
        frame.color.green = channel;
        frame.color.blue = channel;
    }
    if (includeConfidence && confidenceComp) {
        frame.confidence.samples = confidenceComp->channel(0U);
    }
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
    PylonFrameAnomalies* anomalies,
    const std::optional<std::array<double, 3>>& invalidTuple) const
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
                capture ? *capture : emptyCapture, "component").has_value() || retained;
        return retained;
    }
    const auto width = static_cast<std::size_t>(reference.GetWidth());
    const auto height = static_cast<std::size_t>(reference.GetHeight());
    const auto intMax = static_cast<std::size_t>((std::numeric_limits<int>::max)());
    BlazeRangeSource source;
    source.originalParts = std::move(originalParts);
    source.rangePartIndex = parts.rangeIndex;
    if (!width || !height || width > intMax || height > intMax) {
        auto evidence = rangeEvidence({}, frameSequence, PylonRangeRejection::Reason::InvalidDimensions);
        evidence.affectedPart = hasData(range) ? parts.rangeIndex
            : hasData(parts.intensity) ? parts.intensityIndex : parts.confidenceIndex;
        evidence.readableBytes = reference.GetDataSize();
        if (anomalies) anomalies->add(evidence);
        recordRangeRejection(rejection, evidence);
        bool retained = false;
        const CameraCaptureFacts emptyCapture{};
        for (const auto& original : source.originalParts)
            retained = CameraAdapterDetail::retainPylonPart(builder, original, _sourceLayout,
                capture ? *capture : emptyCapture, "component").has_value() || retained;
        return retained;
    }
    source.width = static_cast<int>(width); source.height = static_cast<int>(height);
    source.invalidTuple = invalidTuple;
    if (hasData(range)) {
        source.coordinates = static_cast<const std::uint8_t*>(range.GetData());
        source.coordinateReadableBytes = range.GetDataSize();
        source.rangePixelType = range.GetPixelType();
        if (range.GetStride(source.reportedCoordinateStride)) source.coordinateStride = source.reportedCoordinateStride;
        if (source.coordinateStride == 0U && !componentStride(range, sizeof(Coord3DPoint), source.coordinateStride))
            source.coordinateStride = width * sizeof(Coord3DPoint);
        if (source.rangePixelType != Pylon::PixelType_Coord3D_ABC32f) {
            source.rangeAsImage = true;
            source.rawRange = {source.coordinates, source.coordinateStride, source.rangePixelType, source.coordinateReadableBytes};
        }
    } else {
        recordRangeRejection(rejection, rangeEvidence(source, frameSequence, PylonRangeRejection::Reason::MissingRange));
    }
    if (const auto intensity = scalarComponentSource(parts.intensity)) {
        source.intensity = *intensity; source.intensity.partIndex = parts.intensityIndex; source.hasIntensity = true;
    }
    if (const auto confidence = scalarComponentSource(parts.confidence)) {
        source.confidence = *confidence; source.confidence.partIndex = parts.confidenceIndex; source.hasConfidence = true;
    }
    return buildBlazeToBuilder(source, builder, _sourceLayout, capture, frameSequence, rejection, anomalies);
}
