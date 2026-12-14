#pragma once

#include <optional>
#include <GeographicLib/LocalCartesian.hpp>
#include <GeographicLib/Geocentric.hpp>

#include <plugins/gimbal/gimbal.hpp>
#include <plugins/telemetry/telemetry.hpp>

#include <Drishti/geotag/sampler.hpp>
#include <Drishti/utility/utility.hpp>
#include <Drishti/utility/euler.hpp>

using namespace GeographicLib;

struct GeoTarget {
    double lat;
    double lon;
    double altitude_msl;
    double slant_range_m;
    double ground_dist_m;
};

std::optional<double> ray_march_dem(
    const Eigen::Vector3f& dir_ned, const LocalCartesian& local_proj, const DemDataset& dem,
    double drone_alt_msl, double step_size_m, double max_range_m
);

std::optional<GeoTarget> locate_survivor_geolib(
    const BoundingBox& bbox, const Telemetry::Position& drone_pos, const Gimbal::EulerAngle& forward_gimbal,
    const Telemetry& telemetry, const DemDataset& dem, const CamParams& cam,
    double step_size_m, double max_range_m
);
