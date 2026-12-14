#include <Drishti/geometry/spline.hpp>

RingIndex build_ring_index(const std::vector<Point2D>& pts) {
    RingIndex ring {
        .pts = pts,
        .cum = std::vector<double>(pts.size()),
        .total_length = 0.0,
    };

    double acc = 0.0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        ring.cum[i] = acc;
        acc += pts[i].dist_to(pts[(i + 1) % pts.size()]);
    }

    ring.total_length = acc;
    return ring;
}

double project_point_on_ring(const RingIndex& ring, const Point2D& p) {
    double best_d = 0.0, best_dist = std::numeric_limits<double>::max();
    const std::size_t n = ring.pts.size();

    for (std::size_t i = 0; i < n; ++i) {
        const Point2D& a = ring.pts[i];
        const Point2D& b = ring.pts[(i + 1) % n];

        const double dx = b.x - a.x, dy = b.y - a.y;
        const double len = dx * dx + dy * dy;
        const double t = len > 1e-12 ?
            std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / len, 0.0, 1.0) : 0.0;
        const double cx = a.x + t * dx, cy = a.y + t * dy;

        const double dist = (p.x - cx) * (p.x - cx) + (p.y - cy) * (p.y - cy);
        if (dist < best_dist) {
            best_dist = dist;
            best_d = ring.cum[i] + t * std::sqrt(len);
        }
    }

    return best_d >= ring.total_length ? best_d - ring.total_length : best_d;
}

Point2D point_at_arclength(const RingIndex& ring, double dist) {
    const double len = ring.total_length;
    if (len <= 1e-12 || ring.pts.empty()) return ring.pts.empty() ? Point2D{0.0, 0.0} : ring.pts[0];
    dist = std::fmod(std::fmod(dist, len) + len, len);
    const std::size_t n = ring.pts.size();

    auto it = std::upper_bound(ring.cum.begin(), ring.cum.end(), dist);
    std::size_t i = (it == ring.cum.begin()) ? 0 : static_cast<std::size_t>(std::distance(ring.cum.begin(), it) - 1);
    if (i >= n) i = n - 1;

    const double d0 = ring.cum[i];
    const double d1 = (i + 1 < n) ? ring.cum[i + 1] : len;
    const double seg_len = d1 - d0;
    const double t = seg_len > 1e-12 ? std::clamp((dist - d0) / seg_len, 0.0, 1.0) : 0.0;

    const Point2D& a = ring.pts[i];
    const Point2D& b = ring.pts[(i + 1) % n];
    return {
        .x = a.x + t * (b.x - a.x),
        .y = a.y + t * (b.y - a.y)
    };
}

double ring_arclength_diff(double d1, double d2, double total_len) {
    const double diff = std::fabs(d1 - d2);
    return std::min(diff, total_len - diff);
}

std::vector<Point2D> forward_arc(const RingIndex& ring, double from_d, double to_d) {
    const std::size_t n = ring.pts.size();
    std::vector<Point2D> out;
    out.reserve(n + 2);
    out.push_back(point_at_arclength(ring, from_d));

    auto add_pts = [&](double start, double end) {
        for (std::size_t i = 0; i < n; ++i) {
            if (ring.cum[i] > start + 1e-9 && ring.cum[i] < end - 1e-9) {
                out.push_back(ring.pts[i]);
            }
        }
    };

    if (from_d <= to_d) add_pts(from_d, to_d);
    else {
        add_pts(from_d, ring.total_length + 1.0);
        add_pts(-1.0, to_d);
    }

    const Point2D endp = point_at_arclength(ring, to_d);
    if (out.empty() || out.back().dist_to(endp) > 1e-9) out.push_back(endp);
    return out;
}
