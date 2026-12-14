#pragma once

#include <vector>
#include <iostream>

#include <plugins/geofence/geofence.hpp>
#include <Drishti/utility/utility.hpp>
#include <Drishti/geometry/polygon.hpp>

using namespace mavsdk;

struct SweepTrack {
    Point2D p1;
    Point2D p2;
    double d1{0.0};
    double d2{0.0};
};

Geofence::GeofenceData create_fence(const std::vector<Waypt>& bound);
Geofence::Result upload_fence(Geofence& fence, const std::vector<Waypt>& bound);

std::vector<std::pair<Point2D, Point2D>> sweep_fence(
    const std::vector<Point2D>& poly, double coord, SweepAxis axis
);
