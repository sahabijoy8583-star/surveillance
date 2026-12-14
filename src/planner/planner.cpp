#include <Drishti/planner/planner.hpp>
#include <Drishti/planner/fence.hpp>

static std::vector<Point2D> sample_segment_with_intermediates(const Point2D& p1, const Point2D& p2, int num_intermediates = 5) {
    if (p1.dist_to(p2) < 1e-3) return {p1};
    if (num_intermediates <= 0) return {p1, p2};
    std::vector<Point2D> out;
    out.reserve(num_intermediates + 2);
    out.push_back(p1);
    const double dx = p2.x - p1.x;
    const double dy = p2.y - p1.y;
    for (int i = 1; i <= num_intermediates; ++i) {
        const double t = static_cast<double>(i) / (num_intermediates + 1);
        out.push_back({p1.x + t * dx, p1.y + t * dy});
    }
    out.push_back(p2);
    return out;
}

std::vector<Point2D> compute_lawnmower_path(
    const std::vector<Point2D>& inner_poly, double line_spacing, double point_spacing, const Point2D& home_utm
) {
    if (inner_poly.size() < 3) return {};
    const RingIndex ring = build_ring_index(inner_poly);

    double minx = inner_poly[0].x, maxx = inner_poly[0].x;
    double miny = inner_poly[0].y, maxy = inner_poly[0].y;
    for (const auto& p : inner_poly) {
        minx = std::min(minx, p.x); maxx = std::max(maxx, p.x);
        miny = std::min(miny, p.y); maxy = std::max(maxy, p.y);
    }

    const double home_d = project_point_on_ring(ring, home_utm);
    const Point2D start_pt = point_at_arclength(ring, home_d);
    const SweepAxis axis = ((maxx - minx) >= (maxy - miny)) ? SweepAxis::Horizontal : SweepAxis::Vertical;

    const double span_min = (axis == SweepAxis::Horizontal) ? miny : minx;
    const double span_max = (axis == SweepAxis::Horizontal) ? maxy : maxx;
    const double total_span = span_max - span_min;

    std::vector<double> sweep_vals;
    if (total_span <= line_spacing) {
        sweep_vals.push_back((span_min + span_max) / 2.0);
    } else {
        const int num_lines = std::max(2, static_cast<int>(std::ceil(total_span / line_spacing)) + 1);
        sweep_vals.reserve(static_cast<std::size_t>(num_lines));
        const double actual_spacing = total_span / (num_lines - 1);
        for (int i = 0; i < num_lines; ++i) {
            sweep_vals.push_back(span_min + i * actual_spacing);
        }
    }

    const double entry_coord = (axis == SweepAxis::Horizontal) ? start_pt.y : start_pt.x;
    if (std::fabs(entry_coord - span_max) < std::fabs(entry_coord - span_min)) {
        std::sort(sweep_vals.rbegin(), sweep_vals.rend());
    } else {
        std::sort(sweep_vals.begin(), sweep_vals.end());
    }

    std::vector<SweepTrack> all_tracks;
    all_tracks.reserve(sweep_vals.size());
    for (double coord : sweep_vals) {
        auto raw_segs = sweep_fence(inner_poly, coord, axis);
        for (const auto& s : raw_segs) {
            if (s.first.dist_to(s.second) > 1e-3) {
                SweepTrack trk;
                trk.p1 = s.first;
                trk.p2 = s.second;
                trk.d1 = project_point_on_ring(ring, trk.p1);
                trk.d2 = project_point_on_ring(ring, trk.p2);
                all_tracks.push_back(trk);
            }
        }
    }
    if (all_tracks.empty()) return {};

    std::vector<Point2D> mission_track = sample_segment_with_intermediates(home_utm, start_pt, 5);
    Point2D current_pt = start_pt;
    double current_d = home_d;

    while (!all_tracks.empty()) {
        double best_cost = std::numeric_limits<double>::max();
        std::size_t best_idx = 0;
        bool reverse_best = false;

        for (std::size_t i = 0; i < all_tracks.size(); ++i) {
            const double cost_p1 = ring_arclength_diff(current_d, all_tracks[i].d1, ring.total_length);
            const double cost_p2 = ring_arclength_diff(current_d, all_tracks[i].d2, ring.total_length);

            if (cost_p1 < best_cost) {
                best_cost = cost_p1;
                best_idx = i;
                reverse_best = false;
            }
            if (cost_p2 < best_cost) {
                best_cost = cost_p2;
                best_idx = i;
                reverse_best = true;
            }
        }

        const auto chosen = all_tracks[best_idx];
        std::swap(all_tracks[best_idx], all_tracks.back());
        all_tracks.pop_back();

        const Point2D seg_start   = reverse_best ? chosen.p2 : chosen.p1;
        const Point2D seg_end     = reverse_best ? chosen.p1 : chosen.p2;
        const double  seg_start_d = reverse_best ? chosen.d2 : chosen.d1;
        const double  seg_end_d   = reverse_best ? chosen.d1 : chosen.d2;

        const auto transit = route_along_boundary(ring, current_d, seg_start_d, point_spacing, seg_start);
        const auto dense_line = sample_segment_with_intermediates(seg_start, seg_end, 5);

        if (!transit.empty()) {
            mission_track.insert(mission_track.end(), transit.begin(), transit.end() - (transit.size() > 1 ? 1 : 0));
        }
        mission_track.insert(mission_track.end(), dense_line.begin(), dense_line.end());

        current_pt = dense_line.back();
        current_d = seg_end_d;
    }

    deduplicate_consecutive(mission_track);
    return mission_track;
}

std::vector<Waypt> generate_lawnmower_mission(Geofence& fence, const char* file_path, const Shapes fence_shape,
                                               const Waypt& home_point,
                                               double altitude_m, double fov_path_deg,
                                               double fov_cov_deg, double overlap,
                                               double acceptance_radius_m) {
    (void)fov_cov_deg;
    std::vector<Waypt> geofence_polygon = parse_kml(file_path, fence_shape);
    if (geofence_polygon.size() < 3) return {};

    const double radius_x_path = altitude_m * std::tan((fov_path_deg * kRadPerDeg) / 2.0);
    const double forward_spacing = 2.0 * radius_x_path;
    const double line_spacing = (2.0 * radius_x_path * (1.0 - overlap)) - acceptance_radius_m;
    const double fence_offset = acceptance_radius_m + 0.25 * line_spacing;
    const int utm_zone = compute_utm_zone(home_point.lon_deg);

    if (line_spacing <= 0.0) {
        throw std::invalid_argument("Calculated rail spacing is <= 0. Adjust altitude or overlap.");
    }

    std::vector<Point2D> poly_utm;
    poly_utm.reserve(geofence_polygon.size());
    for (const auto& w : geofence_polygon) {
        poly_utm.push_back(latlon_to_utm(w.lat_deg, w.lon_deg, utm_zone));
    }
    ensure_ccw(poly_utm);

    const Point2D home_utm = latlon_to_utm(home_point.lat_deg, home_point.lon_deg, utm_zone);
    const std::vector<Point2D> inner_poly = inward_poly(poly_utm, fence_offset);
    if (inner_poly.empty()) return {};

    std::vector<Point2D> planned_path = compute_lawnmower_path(inner_poly, line_spacing, forward_spacing, home_utm);
    if (planned_path.empty()) return {};

    if (planned_path.front().dist_to(home_utm) > 1e-3) planned_path.insert(planned_path.begin(), home_utm);
    if (planned_path.back().dist_to(home_utm) > 1e-3) planned_path.push_back(home_utm);
    deduplicate_consecutive(planned_path);

    std::vector<Waypt> result;
    result.reserve(planned_path.size());
    for (const auto& pt : planned_path) {
        Waypt w{};
        utm_to_latlon(pt.x, pt.y, utm_zone, w.lat_deg, w.lon_deg);
        w.rel_alt = static_cast<float>(altitude_m);
        result.push_back(w);
    }

    upload_fence(fence, geofence_polygon);
    return result;
}
