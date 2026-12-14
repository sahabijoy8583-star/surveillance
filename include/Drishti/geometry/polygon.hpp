#pragma once

#include <geos_c.h>
#include <vector>
#include <algorithm>

#include <Drishti/utility/utility.hpp>

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadPerDeg = kPi / 180.0;

struct GEOSContextGuard {
    GEOSContextGuard() { initGEOS(nullptr, nullptr); }
    ~GEOSContextGuard() { finishGEOS(); }
};

bool point_in_polygon(const Point2D& pt, const std::vector<Point2D>& poly);
bool polygon_is_simple(const std::vector<Point2D>& poly);

GEOSGeometry* create_geos_polygon(const std::vector<Point2D>& pts);
GEOSGeometry* create_geos_point(const Point2D& p);
std::vector<Point2D> geos_ring_to_vector(const GEOSGeometry* ring);
