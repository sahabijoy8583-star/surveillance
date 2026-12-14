#include <Drishti/stream/internal.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

using namespace mavsdk;

void publish_camera_frame(const cv::Mat& frame, const Telemetry::Position& pos, uint64_t timestamp_ns) {
    if (frame.empty()) return;
    auto& ctx = get_stream_context();
    if (!udp_is_open(ctx.camera_sock)) return;

    cv::Mat to_send = frame;
    if (to_send.cols > 1280) {
        double scale = 1280.0 / to_send.cols;
        cv::resize(frame, to_send, cv::Size(), scale, scale, cv::INTER_AREA);
    }

    std::vector<uchar> jpeg_buf;
    std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, ctx.config.jpeg_quality};
    cv::imencode(".jpg", to_send, jpeg_buf, params);

    if (jpeg_buf.size() > 60000) {
        params[1] = 45;
        cv::imencode(".jpg", to_send, jpeg_buf, params);
    }

    CameraPacketHeader hdr;
    hdr.timestamp_ns = timestamp_ns;
    hdr.latitude_deg = pos.latitude_deg;
    hdr.longitude_deg = pos.longitude_deg;
    hdr.altitude_msl_m = pos.absolute_altitude_m;
    hdr.altitude_rel_m = pos.relative_altitude_m;
    hdr.width = static_cast<uint16_t>(to_send.cols);
    hdr.height = static_cast<uint16_t>(to_send.rows);
    hdr.encoding = 1; // JPEG
    hdr.payload_bytes = static_cast<uint32_t>(jpeg_buf.size());

    std::vector<uint8_t> packet(sizeof(CameraPacketHeader) + jpeg_buf.size());
    std::memcpy(packet.data(), &hdr, sizeof(CameraPacketHeader));
    std::memcpy(packet.data() + sizeof(CameraPacketHeader), jpeg_buf.data(), jpeg_buf.size());

    udp_send(ctx.camera_sock, packet.data(), packet.size());
}
