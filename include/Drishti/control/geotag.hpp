#pragma once

#include <cmath>
#include <utility>
#include <iostream>
#include <chrono>
#include <thread>

#include <plugins/action/action.hpp>
#include <plugins/telemetry/telemetry.hpp>

#include <Drishti/utility/utility.hpp>

using namespace mavsdk;

std::pair<Waypt, Action::Result> goto_survivor(Action& action, Telemetry& telemetry, const Waypt& location);
Action::Result reto_mission(Action& action, Telemetry& telemetry, const Waypt& break_point);
