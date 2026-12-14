#include <Drishti/geotag/yolo.hpp>
static thread_local YOLODetector* g_active_detector = nullptr;

Stream::Stream(
    const std::string& model_path, const std::string& labels_path, const std::string& stream_url
) : model(model_path, labels_path) {

    g_active_detector = &model;

    std::string gst_pipeline =
        "rtspsrc location=" + stream_url + " latency=0 buffer-mode=auto ! "
        "rtph264depay ! h264parse ! nvv4l2decoder ! "
        "nvvidconv ! video/x-raw, format=BGRx ! "
        "videoconvert ! video/x-raw, format=BGR ! appsink drop=1";

    stream.open(gst_pipeline, CAP_GSTREAMER);
    if (!stream.isOpened()) {
        std::cerr << "[Stream] GStreamer pipeline failed. Falling back to FFmpeg backend for: "
                  << stream_url << std::endl;
        stream.open(stream_url, CAP_FFMPEG);
    }

    if (!stream.isOpened()) {
        std::cerr << "[Stream] Failed to open video stream at: " << stream_url << std::endl;
    }
}

Stream capture_stream(const char* stream_path, const char* model_path) {
    const std::string s_url   = stream_path ? stream_path : "";
    const std::string m_path  = model_path  ? model_path  : "";
    const std::string lbl_path = "models/coco.names";

    return Stream(m_path, lbl_path, s_url);
}

Frame infer_frame(Mat& frame, const Telemetry& telemetry) {
    Frame out;
    out.frame = frame;
    out.position = telemetry.position();

    if (g_active_detector != nullptr && !frame.empty()) {
        out.detections = g_active_detector->detect(frame);
    }
    return out;
}

bool annote_frame(const Stream& stream, Frame& frame) {
    if (frame.frame.empty()) return false;
    if(frame.detections.empty()) return false;

    auto& detector = const_cast<YOLODetector&>(stream.model);
    detector.drawDetections(frame.frame, frame.detections);

    char geo_tag[64];
    std::snprintf(geo_tag, sizeof(geo_tag), "LAT: %.6f | LON: %.6f",
                  frame.position.latitude_deg, frame.position.longitude_deg);

    putText(frame.frame, geo_tag, Point(20, 35), FONT_HERSHEY_SIMPLEX, 0.65, Scalar(0, 255, 0), 2, LINE_AA);

    return true;
}
