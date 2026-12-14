#pragma once

#include <vector>
#include <iostream>
#include <string>
#include <sstream>
#include <algorithm>
#include <geos_c.h>
#include <stdexcept>
#include <cstdlib>
#include <cctype>

#include "pugixml.hpp"
#include <Drishti/geometry/polygon.hpp>
#include <Drishti/utility/utility.hpp>

enum class Shapes {
    Polygon,
    LineString,
    Rectangle,
};

std::vector<Waypt> parse_kml(const char* file_path, const Shapes shape);
std::vector<Point2D> inward_poly(const std::vector<Point2D>& fence, double offset_dist = 2.0);
