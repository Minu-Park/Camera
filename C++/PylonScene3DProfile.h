#pragma once

/**
 * @file PylonScene3DProfile.h
 * @brief Stream configuration facts required to decode pylon 3D frames.
 *
 * The family and geometry are set while connecting; the calibration values are read by every
 * capture start.
 */

#include <cmath>
#include <array>
#include <optional>

struct PylonScene3DProfile
{
    enum class DeviceFamily
    {
        Image2D,
        Blaze,
        StereoAce,
        StereoMini
    };

    enum class GeometryKind
    {
        None,
        DirectXyzRange,
        DisparityReconstruction
    };

    DeviceFamily family = DeviceFamily::Image2D;
    GeometryKind geometry = GeometryKind::None;
    double coordinateScale = 0.0;
    double coordinateOffset = 0.0;
    double baseline = 0.0;
    double focalLength = 0.0;
    double principalPointU = 0.0;
    double principalPointV = 0.0;
    // A complete, enabled, capture-reported XYZ invalid tuple; absent if unknown.
    std::optional<std::array<double, 3>> blazeInvalidTuple;

    [[nodiscard]] bool hasDisparityCalibration() const noexcept
    {
        return geometry == GeometryKind::DisparityReconstruction
            && std::isfinite(coordinateScale) && coordinateScale > 0.0
            && std::isfinite(coordinateOffset)
            && std::isfinite(baseline) && baseline > 0.0
            && std::isfinite(focalLength) && focalLength > 0.0
            && std::isfinite(principalPointU) && std::isfinite(principalPointV);
    }
};
