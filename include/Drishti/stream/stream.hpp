#pragma once

#include <memory>
#include <string>
#include <mavsdk.hpp>
#include <plugins/telemetry/telemetry.hpp>
#include <opencv2/core/mat.hpp>
#include <Drishti/stream/packet.hpp>
#include <Drishti/geotag/locate.hpp>

using namespace mavsdk;

struct StreamConfig {
    std::string remote_ip = "127.0.0.1";
    uint16_t camera_port  = 1455;
    uint16_t telem_port   = 1456;
    uint16_t geopos_port  = 1457;
    int jpeg_quality      = 80;
};

bool start_stream(std::shared_ptr<System> system, const StreamConfig& config = {});
void stop_stream();

void publish_camera_frame(const cv::Mat& frame, const Telemetry::Position& pos, uint64_t timestamp_ns);
void register_survivor(const GeoTarget& target, float confidence = 1.0f, uint16_t class_id = 0);
