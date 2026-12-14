#include <Drishti/geotag/locate.hpp>

std::optional<double> ray_march_dem(
    const Eigen::Vector3f& dir_ned, const LocalCartesian& local_proj, const DemDataset& dem,
    double drone_alt_msl, double step_size_m = 5.0, double max_range_m = 3000.0
) {
    double s = 0.0;
    double prev_s = 0.0;

    auto eval_h_diff = [&](double range_s) -> double {
        const double east  = range_s * dir_ned.y();
        const double north = range_s * dir_ned.x();
        const double up    = -(range_s * dir_ned.z());

        double lat, lon, h_ellipsoid;
        local_proj.Reverse(east, north, up, lat, lon, h_ellipsoid);

        const double alt_ray = drone_alt_msl - (range_s * dir_ned.z());
        const double alt_dem = dem_sample_elevation(dem, lat, lon);

        return alt_ray - alt_dem;
    };

    while (s <= max_range_m) {
        const double h_diff = eval_h_diff(s);

        if (s > 0.0 && h_diff <= 0.0) {
            double s_lo = prev_s;
            double s_hi = s;

            for (int iter = 0; iter < 8; ++iter) {
                const double s_mid = 0.5 * (s_lo + s_hi);
                const double h_mid = eval_h_diff(s_mid);

                if (h_mid <= 0.0) {
                    s_hi = s_mid;
                } else {
                    s_lo = s_mid;
                }
            }

            return 0.5 * (s_lo + s_hi);
        }

        prev_s = s;
        s += step_size_m;
    }

    return std::nullopt;
}

std::optional<GeoTarget> locate_survivor_geolib(
    const BoundingBox& bbox, const Telemetry::Position& drone_pos, const Gimbal::EulerAngle& forward_gimbal,
    const Telemetry& telemetry, const DemDataset& dem, const CamParams& cam = CamParams{},
    double step_size_m = 5.0, double max_range_m = 3000.0
) {
    Eigen::Vector3f ray_g = bbox_to_gimbal_ray(bbox, cam);

    std::optional<Eigen::Vector3f> dir_ned = gimbal_to_ned_ray(ray_g, forward_gimbal, telemetry);
    if (!dir_ned.has_value()) return std::nullopt;

    const double drone_lat     = drone_pos.latitude_deg;
    const double drone_lon     = drone_pos.longitude_deg;
    const double drone_alt_msl = drone_pos.absolute_altitude_m;

    GeographicLib::LocalCartesian local_proj(
        drone_lat,
        drone_lon,
        drone_alt_msl,
        Geocentric::WGS84()
    );

    std::optional<double> s_hit = ray_march_dem(*dir_ned, local_proj, dem, drone_alt_msl, step_size_m, max_range_m);
    if (!s_hit.has_value()) return std::nullopt;

    const double s = *s_hit;
    const double hit_east  = s * dir_ned->y();
    const double hit_north = s * dir_ned->x();
    const double hit_up    = - (s * dir_ned->z());

    double targ_lat, targ_lon, targ_h;
    local_proj.Reverse(hit_east, hit_north, hit_up, targ_lat, targ_lon, targ_h);

    return GeoTarget{
        .lat           = targ_lat,
        .lon           = targ_lon,
        .altitude_msl  = drone_alt_msl - (s * dir_ned->z()),
        .slant_range_m = s,
        .ground_dist_m = std::hypot(hit_north, hit_east)
    };
}
