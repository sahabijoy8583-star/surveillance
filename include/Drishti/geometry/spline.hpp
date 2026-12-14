#pragma once

#include <geos_c.h>
#include <vector>
#include <algorithm>

#include <Drishti/utility/utility.hpp>

RingIndex build_ring_index(const std::vector<Point2D>& pts);
double project_point_on_ring(const RingIndex& ring, const Point2D& p);
Point2D point_at_arclength(const RingIndex& ring, double d);
double ring_arclength_diff(double d1, double d2, double total_len);
std::vector<Point2D> forward_arc(const RingIndex& ring, double from_d, double to_d);
