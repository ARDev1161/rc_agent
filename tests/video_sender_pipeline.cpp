#include "modules/video/video_streaming_config.h"

#include <cstdlib>
#include <iostream>

int main(int argc, char **argv)
{
    if (argc != 6) return 2;
    video::VideoFormat requested;
    requested.set_width(static_cast<unsigned>(std::stoul(argv[1])));
    requested.set_height(static_cast<unsigned>(std::stoul(argv[2])));
    requested.set_fps(std::stof(argv[3]));
    requested.set_bitrate_kbps(static_cast<unsigned>(std::stoul(argv[4])));
    const auto format = rc::video_stream::encoderFormat(requested, 640, 480, 30.0, 800);
    // Fixed RGB source at the same size/rate for every negotiation.
    std::cout << rc::video_stream::h264Pipeline(
        "videotestsrc is-live=true num-buffers=36 ! video/x-raw,width=640,height=480,framerate=30/1",
        format, "127.0.0.1", std::stoi(argv[5])) << '\n';
}
