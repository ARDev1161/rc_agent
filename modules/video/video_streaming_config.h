#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include "video.pb.h"

namespace rc::video_stream {

inline video::VideoFormat encoderFormat(const video::VideoFormat &request,
                                        unsigned default_width, unsigned default_height,
                                        double default_fps, unsigned default_bitrate)
{
    // I420/H264 needs even dimensions. Expose actual pipeline values, not
    // the widget's possibly odd dimensions or fractional frame rate.
    const auto dimension = [](unsigned requested, unsigned fallback, unsigned max) {
        return std::clamp(requested ? requested : fallback, 16U, max) & ~1U;
    };
    video::VideoFormat out;
    out.set_width(dimension(request.width(), default_width, 3840));
    out.set_height(dimension(request.height(), default_height, 2160));
    const double fps = std::isfinite(request.fps()) && request.fps() > 0.0f
        ? request.fps() : (std::isfinite(default_fps) ? default_fps : 30.0);
    out.set_fps(static_cast<float>(std::round(std::clamp(fps, 1.0, 60.0))));
    out.set_bitrate_kbps(std::clamp(request.bitrate_kbps() ? request.bitrate_kbps() : default_bitrate,
                                    64U, 20000U));
    out.set_encoding("h264");
    return out;
}

/**
 * Build the sender from a local source description and normalized encoder format.
 *
 * videorate comes first so frames above the encoder rate are dropped before any
 * conversion. The second tee branch only feeds GSCam's appsink (its /image_raw
 * has no consumer), so it runs at 1 fps.
 */
/**
 * A camera that encodes on its own (e.g. the OAK-D H.265 encoder): rc_agent does not
 * relay its frames to the x264 sender but asks it, through control_topic
 * (std_msgs/String "host:port", "" = stop), to send RTP straight to the operator.
 * Parameter form: "image_topic|control_topic|codec" with codec h264 or h265.
 */
struct EncodedSource {
    std::string topic;
    std::string control_topic;
    std::string codec;  // "h264" | "h265"
};

inline std::optional<EncodedSource> parseEncodedSource(const std::string &spec)
{
    const auto a = spec.find('|');
    const auto b = a == std::string::npos ? std::string::npos : spec.find('|', a + 1);
    if (b == std::string::npos) return std::nullopt;
    EncodedSource out{spec.substr(0, a), spec.substr(a + 1, b - a - 1), spec.substr(b + 1)};
    if (out.topic.empty() || out.control_topic.empty() || (out.codec != "h264" && out.codec != "h265"))
        return std::nullopt;
    return out;
}

/**
 * Operator-side receiver for an RTP H.264/H.265 stream (AmurCore's OpenCV capture).
 * Lowest latency for teleoperation: no jitter buffer, so a frame is decoded as soon as
 * its last packet arrives (rtpjitterbuffer delays every frame by its full latency, it
 * does not release a complete frame early). A late packet only delays its own frame;
 * a lost or reordered one costs the frames up to the next key frame (1 s).
 * thread-type=slice: frame threading in libav holds one frame per thread.
 * output-corrupt=false: after a lost packet the operator sees the last good frame
 * until the next key frame instead of smeared blocks.
 */
inline std::string receivePipeline(const std::string &codec, int port)
{
    const std::string c = codec == "h265" ? "265" : "264";
    return "udpsrc port=" + std::to_string(port) +
           " caps=\"application/x-rtp,media=video,encoding-name=H" + c +
           ",payload=96,clock-rate=90000\" ! rtph" + c + "depay ! h" + c +
           "parse ! avdec_h" + c + " output-corrupt=false thread-type=slice ! videoconvert ! video/x-raw,format=BGR"
           " ! appsink drop=true max-buffers=1 sync=false";
}

inline std::string h264Pipeline(const std::string &source, const video::VideoFormat &format,
                                const std::string &host, int port)
{
    return source + " ! videorate drop-only=true ! video/x-raw,framerate=" +
           std::to_string(static_cast<int>(format.fps())) + "/1 ! tee name=t"
           " t. ! queue leaky=downstream max-size-buffers=2 ! videoconvert ! videoscale method=1"
           " ! video/x-raw,format=I420,width=" + std::to_string(format.width()) +
           ",height=" + std::to_string(format.height()) +
           ",framerate=" + std::to_string(static_cast<int>(format.fps())) + "/1"
           " ! x264enc tune=zerolatency bitrate=" + std::to_string(format.bitrate_kbps()) +
           " speed-preset=ultrafast key-int-max=30"
           " ! rtph264pay pt=96 config-interval=1"
           " ! udpsink host=" + host + " port=" + std::to_string(port) +
           " sync=false async=false"
           " t. ! queue leaky=downstream max-size-buffers=1 ! videorate drop-only=true"
           " ! video/x-raw,framerate=1/1 ! videoconvert";
}

} // namespace rc::video_stream
