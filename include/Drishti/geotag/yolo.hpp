#pragma once

#include <vector>
#include <iostream>
#include <string>

#include <opencv2/core/mat.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/opencv.hpp>

#include <yolos/tasks/detection.hpp>
#include <plugins/telemetry/telemetry.hpp>

using namespace cv;
using namespace yolos::det;
using namespace mavsdk;

struct Stream {
    YOLODetector model;
    VideoCapture stream;

    Stream(const std::string& model_path, const std::string& labels_path, const std::string& stream_url);

    Stream(const Stream&) = delete;
    Stream& operator=(const Stream&) = delete;
    Stream(Stream&&) noexcept = default;
    Stream& operator=(Stream&&) noexcept = default;
};

struct Frame {
    Mat frame;

    std::vector<Detection> detections;
    Telemetry::Position position;
};

Stream capture_stream(const char* stream_path, const char* model_path);
Frame infer_frame(Mat& frame, const Telemetry& telemetry);
bool annote_frame(const Stream& stream, Frame& frame);
