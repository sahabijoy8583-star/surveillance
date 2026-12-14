#include <Drishti/planner/fence.hpp>

Geofence::GeofenceData create_fence(const std::vector<Waypt>& bound) {
    std::vector<Geofence::Point> fence_pts;
    fence_pts.reserve(bound.size());

    for (const auto& point : bound) {
        Geofence::Point pt = {
            .latitude_deg = point.lat_deg,
            .longitude_deg = point.lon_deg
        };

        fence_pts.push_back(pt);
    }

    Geofence::Polygon fence_poly = {
        .points = std::move(fence_pts),
        .fence_type = Geofence::FenceType::Inclusion,
    };

    Geofence::GeofenceData fence_data;
    fence_data.polygons.push_back(std::move(fence_poly));
    return fence_data;
}

Geofence::Result upload_fence(Geofence& fence, const std::vector<Waypt>& bound) {
    std::cout << "upload_fence: uploading geofence....\n";
    Geofence::GeofenceData data = create_fence(bound);

    Geofence::Result upd_res = fence.upload_geofence(data);
    if (upd_res != Geofence::Result::Success) {
        std::cerr << "upload_fence: geofence upload failed\n";
        return upd_res;
    }

    return Geofence::Result::Success;
}

std::vector<std::pair<Point2D, Point2D>> sweep_fence(
    const std::vector<Point2D>& poly, const double coord, const SweepAxis axis
) {
    if (poly.size() < 3) return {};

    struct UV { double u, v; };
    const bool horiz = (axis == SweepAxis::Horizontal);
    auto get_uv = [horiz](const Point2D& p) noexcept -> UV {
        return horiz ? UV{p.y, p.x} : UV{p.x, p.y};
    };

    const std::size_t n = poly.size();
    std::vector<double> inters;
    inters.reserve(8);

    for (std::size_t i = 0; i < n; ++i) {
        auto [u1, v1] = get_uv(poly[i]);
        auto [u2, v2] = get_uv(poly[(i + 1) % n]);

        if ((u1 <= coord && u2 > coord) || (u2 <= coord && u1 > coord)) {
            const double du = u2 - u1;
            if (std::fabs(du) > 1e-12) {
                inters.push_back(v1 + (coord - u1) / du * (v2 - v1));
            }
        }
    }

    std::sort(inters.begin(), inters.end());

    std::vector<std::pair<Point2D, Point2D>> segs;
    segs.reserve(inters.size() / 2);

    for (std::size_t i = 0; i + 1 < inters.size(); i += 2) {
        if (inters[i + 1] - inters[i] > 1e-3) {
            Point2D p1 = horiz ? Point2D{inters[i], coord} : Point2D{coord, inters[i]};
            Point2D p2 = horiz ? Point2D{inters[i + 1], coord} : Point2D{coord, inters[i + 1]};
            segs.push_back({p1, p2});
        }
    }

    return segs;
}
