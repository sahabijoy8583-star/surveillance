#pragma once

#include <vector>
#include <system.hpp>
#include <iostream>

#include <mavsdk.hpp>
#include <plugins/mission/mission.hpp>
#include <plugins/action/action.hpp>

#include <Drishti/utility/utility.hpp>

using namespace mavsdk;

Mission::MissionPlan create_mission_plan(const std::vector<Waypt>& waypts);
Mission::Result init_mission(Mission& mission, Action& action, const Mission::MissionPlan& mission_plan);
Mission::Result pause_mission(Mission& mission);
Mission::Result resume_mission(Mission& mission);
