#pragma once

#include <plugins/mission/mission.hpp>

using namespace mavsdk;

Mission::MissionProgress fetch_mission_progress(const Mission& mission);
