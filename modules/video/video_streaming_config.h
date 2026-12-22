#pragma once

#include <algorithm>
#include <cmath>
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
