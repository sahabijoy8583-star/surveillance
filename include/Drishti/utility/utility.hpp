#pragma once

#include <cmath>
#include <string>
#include <vector>
#include <algorithm>
#include <geos_c.h>
#include <proj.h>
#include <unordered_map>

struct Waypt {
    double lat_deg{0.0};
    double lon_deg{0.0};
    float rel_alt{0.0f};

    bool is_hold{false};
    float hold_time{0.0f};
};

struct Point2D {
    double x{0.0};
    double y{0.0};

    inline double dist_to(const Point2D& o) const {
        return std::hypot(x - o.x, y - o.y);
    }
};

struct RingIndex {
    std::vector<Point2D> pts;
    std::vector<double> cum;
    double total_length{0.0};
};

enum class SweepAxis { Horizontal, Vertical };

double dist_waypt(const Waypt& waypt1, const Waypt& waypt2);
void ensure_ccw(std::vector<Point2D>& pts);
void deduplicate_consecutive(std::vector<Point2D>& pts);

Point2D latlon_to_utm(double lat_deg, double lon_deg, int zone);
void utm_to_latlon(double x, double y, int zone, double& lat_deg, double& lon_deg, bool north = true);
int compute_utm_zone(double lon_deg);
