#include <Drishti/geometry/bound.hpp>

std::vector<Point2D> densify_polyline(const std::vector<Point2D>& path, double step_dist) {
    if (path.size() < 2) return path;

    if (path.size() == 2) {
        const double total = path[0].dist_to(path[1]);
        std::vector<Point2D> out;
        if (step_dist > 0.0) out.reserve(static_cast<std::size_t>(total / step_dist) + 2);
        if (total > 1e-12 && step_dist > 0.0) {
            const double dx = path[1].x - path[0].x;
            const double dy = path[1].y - path[0].y;
            for (double d = 0.0; d < total; d += step_dist) {
                const double t = d / total;
                out.push_back({path[0].x + t * dx, path[0].y + t * dy});
            }
        }
        if (out.empty() || out.back().dist_to(path.back()) > 1e-3) {
            out.push_back(path.back());
        }
        return out;
    }

    std::vector<double> cum(path.size(), 0.0);
    for (std::size_t i = 1; i < path.size(); ++i) {
        cum[i] = cum[i - 1] + path[i - 1].dist_to(path[i]);
    }
    const double total = cum.back();

    std::vector<Point2D> out;
    if (step_dist > 0.0) out.reserve(path.size() + static_cast<std::size_t>(total / step_dist) + 1);

    std::size_t seg = 0;
    for (double d = 0.0; d < total; d += step_dist) {
        while (seg + 2 < path.size() && cum[seg + 1] <= d) ++seg;
        const double d0 = cum[seg], d1 = cum[seg + 1];
        const double t = (d1 > d0) ? std::clamp((d - d0) / (d1 - d0), 0.0, 1.0) : 0.0;

        out.push_back({path[seg].x + t * (path[seg + 1].x - path[seg].x),
                       path[seg].y + t * (path[seg + 1].y - path[seg].y)});
    }

    if (out.empty() || out.back().dist_to(path.back()) > 1e-3) {
        out.push_back(path.back());
    }
    return out;
}

std::vector<Point2D> route_along_boundary(const RingIndex& ring, double d1, double d2, double step_dist, const Point2D& pt2) {
    const double l = ring.total_length;
    if (std::fabs(d1 - d2) < 1e-3 || std::fabs(d1 - d2) > l - 1e-3) {
        return {pt2};
    }

    const double d_fwd = (d1 <= d2) ? (d2 - d1) : ((l - d1) + d2);
    const double d_bwd = (d1 <= d2) ? (d1 + (l - d2)) : (d1 - d2);

    std::vector<Point2D> coords;
    if (d_fwd <= d_bwd) {
        coords = forward_arc(ring, d1, d2);
    } else {
        coords = forward_arc(ring, d2, d1);
        std::reverse(coords.begin(), coords.end());
    }
    return coords.empty() ? std::vector<Point2D>{} : densify_polyline(coords, step_dist);
}

std::vector<Point2D> route_along_boundary(const RingIndex& ring, const Point2D& pt1, const Point2D& pt2, double step_dist) {
    const double d1 = project_point_on_ring(ring, pt1);
    const double d2 = project_point_on_ring(ring, pt2);
    return route_along_boundary(ring, d1, d2, step_dist, pt2);
}
