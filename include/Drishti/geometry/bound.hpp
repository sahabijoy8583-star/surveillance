#pragma once

#include <vector>

#include <Drishti/geometry/spline.hpp>
#include <Drishti/utility/utility.hpp>

std::vector<Point2D> densify_polyline(const std::vector<Point2D>& path, double step_dist);

std::vector<Point2D> route_along_boundary(const RingIndex& ring, const Point2D& pt1,
                                           const Point2D& pt2, double step_dist);
std::vector<Point2D> route_along_boundary(const RingIndex& ring, double d1, double d2,
                                           double step_dist, const Point2D& pt2);
