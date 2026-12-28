#pragma once

#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "config/configprocessor.h"
#include "video.pb.h"

namespace rc::video_stream {

/** One camera in Amur.API.video.list: what the operator sees and what it is. */
struct VideoSourceEntry {
    std::string label;         ///< shown in AmurCore (VideoSource.label)
    video::VideoSourceType type{video::ROS_IMAGE_TOPIC};
    std::string name;          ///< ROS image topic or /dev/videoN
    std::string codec;         ///< "h264"/"h265": the camera encodes itself
    std::string control;       ///< its control topic ("ip:port" / "")
};

/**
 * Amur.API.video in robot.cfg:
 *   sources = "auto" (default): every ROS image topic and V4L2 capture device, minus
 *             exclude; list entries only give them labels (and encoders);
 *   sources = "manual": only the list, in its order (an entry whose topic or device
 *             is missing is not offered).
 * list = ( { label = "Rear"; topic = "/video/rb3/rear/image"; },
 *          { label = "OAK-D"; topic = "/video/oakd/color"; codec = "h265";
 *            control = "/video/oakd/rtp_target"; },
 *          { label = "USB"; device = "/dev/video2"; } );
 */
struct VideoSourceConfig {
    bool manual{false};
    std::vector<std::string> exclude;
    std::vector<VideoSourceEntry> list;
};

inline VideoSourceConfig loadVideoSourceConfig(ConfigProcessor &config)
{
    VideoSourceConfig out;
    const std::string base = "Amur.API.video";
    std::string text;
    if (config.searchString(base + ".sources", text) == EXIT_SUCCESS) {
        if (text == "manual") out.manual = true;
        else if (text != "auto")
            throw std::invalid_argument(base + ".sources must be \"auto\" or \"manual\"");
    }
    config.searchStringList(base + ".exclude", out.exclude);
    for (int i = 0;; ++i) {
        const auto item = base + ".list.[" + std::to_string(i) + "]";
        std::string label, topic, device;
        const bool has_topic = config.searchString(item + ".topic", topic) == EXIT_SUCCESS;
        const bool has_device = config.searchString(item + ".device", device) == EXIT_SUCCESS;
        if (!has_topic && !has_device) break;
        if (has_topic == has_device)
            throw std::invalid_argument(item + ": set exactly one of topic and device");
        VideoSourceEntry entry;
        entry.type = has_topic ? video::ROS_IMAGE_TOPIC : video::V4L2_DEVICE;
        entry.name = has_topic ? topic : device;
        if (config.searchString(item + ".label", label) == EXIT_SUCCESS) entry.label = label;
        config.searchString(item + ".codec", entry.codec);
        config.searchString(item + ".control", entry.control);
        if (!entry.codec.empty()) {
            if (entry.codec != "h264" && entry.codec != "h265")
                throw std::invalid_argument(item + ".codec must be \"h264\" or \"h265\"");
            if (!has_topic || entry.control.empty())
                throw std::invalid_argument(item + ": codec needs topic and control");
        }
        out.list.push_back(entry);
    }
    return out;
}

} // namespace rc::video_stream
