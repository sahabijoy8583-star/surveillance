#pragma once

#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

#include <Drishti/planner/parser.hpp>
#include <Drishti/geometry/bound.hpp>
#include <Drishti/planner/fence.hpp>

std::vector<std::pair<Point2D, Point2D>> sweep_intersections(
    const std::vector<Point2D>& poly, double coord, SweepAxis axis);

std::vector<Point2D> compute_lawnmower_path(const std::vector<Point2D>& inner_poly,
                                             double line_spacing, double point_spacing,
                                             const Point2D& home_utm);

std::vector<Waypt> generate_lawnmower_mission(Geofence& fence,
    const char* file_path, const Shapes fence_shape, const Waypt& home_point,
    double altitude_m = 13.716, double fov_path_deg = 63.0, double fov_cov_deg = 81.0,
    double overlap = 0.2, double acceptance_radius_m = 2.0);
