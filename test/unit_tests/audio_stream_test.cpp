#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <thread>

#include "modules/audio/audio_stream_node.h"

namespace {

std::optional<rc::audio::AudioConfig> parse(const std::string &body)
{
  char path[] = "/tmp/rc_agent_audio_XXXXXX";
  const int fd = mkstemp(path);
  EXPECT_GE(fd, 0);
  close(fd);
  std::ofstream(path) << "Amur: { API: { robot_id = \"r\"; " << body << " }; };\n";
  ConfigProcessor config(path);
  struct Cleanup { const char *p; ~Cleanup() { std::remove(p); } } cleanup{path};
  return rc::audio::loadAudioConfig(config);
}

class AudioStreamTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { if (!rclcpp::ok()) rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

}  // namespace

TEST(AudioConfigTest, AbsentGroupMeansNoMicrophone)
{
  EXPECT_FALSE(parse("").has_value());
}

TEST(AudioConfigTest, DefaultsAndValues)
{
  auto config = parse("audio: { device = \"plughw:1,0\"; };");
  ASSERT_TRUE(config);
  EXPECT_TRUE(config->source == rc::audio::AudioConfig::Source::Alsa);
  EXPECT_EQ(config->device, "plughw:1,0");
  EXPECT_EQ(config->codec, rc::api::v2::AUDIO_CODEC_L16);
  EXPECT_EQ(config->sample_rate, 16000);
  EXPECT_EQ(config->channels, 1);
  EXPECT_EQ(config->port, 5602);
  EXPECT_EQ(config->payloadType(), 96);

  config = parse("audio: { source = \"pulse\"; pulse_server = \"unix:/var/run/pulse/native\";"
                 " codec = \"pcmu\"; sample_rate = 44100; gain = 2.5; port = 6000; };");
  ASSERT_TRUE(config);
  EXPECT_TRUE(config->source == rc::audio::AudioConfig::Source::Pulse);
  EXPECT_TRUE(config->device.empty());
  EXPECT_EQ(config->sample_rate, 8000);  // PCMU is always 8 kHz
  EXPECT_EQ(config->payloadType(), 0);
  EXPECT_DOUBLE_EQ(config->gain, 2.5);
  EXPECT_EQ(config->port, 6000);

  config = parse("audio: { codec = \"opus\"; sample_rate = 48000; gain = 3; };");
  ASSERT_TRUE(config);
  EXPECT_EQ(config->rtpClockRate(), 48000);
  EXPECT_DOUBLE_EQ(config->gain, 3.0);
}

TEST(AudioConfigTest, MalformedGroupIsRejected)
{
  EXPECT_THROW(parse("audio: { codec = \"mp3\"; };"), std::invalid_argument);
  EXPECT_THROW(parse("audio: { source = \"file\"; };"), std::invalid_argument);
  EXPECT_THROW(parse("audio: { device = \"hw:0 ! filesink location=/x\"; };"), std::invalid_argument);
  EXPECT_THROW(parse("audio: { port = 80; };"), std::invalid_argument);
  EXPECT_THROW(parse("audio: { channels = 6; };"), std::invalid_argument);
  EXPECT_THROW(parse("audio: { codec = \"opus\"; sample_rate = 44100; };"), std::invalid_argument);
  EXPECT_THROW(parse("audio: { gain = 20.0; };"), std::invalid_argument);
}

TEST_F(AudioStreamTest, StreamsOnlyWhileTheOperatorAsks)
{
  // Free UDP port on loopback that plays the operator.
  const int sock = socket(AF_INET, SOCK_DGRAM, 0);
  ASSERT_GE(sock, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  ASSERT_EQ(bind(sock, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)), 0);
  socklen_t len = sizeof(addr);
  ASSERT_EQ(getsockname(sock, reinterpret_cast<sockaddr *>(&addr), &len), 0);
  timeval timeout{0, 200 * 1000};
  setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

  rc::audio::AudioConfig config;
  config.source = rc::audio::AudioConfig::Source::Test;
  config.port = ntohs(addr.sin_port);
  auto controls = std::make_shared<Robot::Controls>();
  auto sensors = std::make_shared<Robot::Sensors>();
  auto mutex = std::make_shared<std::mutex>();
  std::string host = "127.0.0.1";
  auto node = std::make_shared<rc::audio::AudioStreamNode>(
      controls, sensors, mutex, config, [&host]() { return host; }, std::chrono::milliseconds(50));

  // Configured but not requested: status announces the format, nothing is sent.
  node->step();
  ASSERT_TRUE(sensors->has_audio());
  EXPECT_FALSE(sensors->audio().streaming());
  EXPECT_EQ(sensors->audio().codec(), rc::api::v2::AUDIO_CODEC_L16);
  EXPECT_EQ(sensors->audio().sample_rate(), 16000u);
  EXPECT_EQ(sensors->audio().port(), config.port);
  EXPECT_EQ(sensors->audio().payload_type(), 96u);

  controls->mutable_audio()->set_enabled(true);
  node->step();
#ifdef RC_AGENT_HAVE_GSTREAMER
  if (!sensors->audio().streaming()) {
    GTEST_SKIP() << "GStreamer plugins missing: " << sensors->audio().error();
  }
  EXPECT_TRUE(sensors->audio().error().empty());
  unsigned char packet[2048];
  ssize_t got = -1;
  for (int i = 0; i < 20 && got <= 0; ++i) got = recv(sock, packet, sizeof(packet), 0);
  ASSERT_GT(got, 12) << "no RTP packet from the sender";
  EXPECT_EQ(packet[0] >> 6, 2);           // RTP version 2
  EXPECT_EQ(packet[1] & 0x7F, 96);        // dynamic payload type for L16

  // Operator stream gone: the gRPC client clears Controls -> microphone off.
  controls->Clear();
  node->step();
  EXPECT_FALSE(sensors->audio().streaming());
  EXPECT_FALSE(node->streaming());

  // Requested but no operator host: stays off.
  host.clear();
  controls->mutable_audio()->set_enabled(true);
  node->step();
  EXPECT_FALSE(node->streaming());
  host = "127.0.0.1";
  node->step();
  EXPECT_TRUE(node->streaming());
  controls->mutable_audio()->set_enabled(false);
  node->step();
  EXPECT_FALSE(node->streaming());
#else
  EXPECT_FALSE(sensors->audio().streaming());
  EXPECT_NE(sensors->audio().error().find("without GStreamer"), std::string::npos);
#endif
  close(sock);
}

TEST_F(AudioStreamTest, MissingDeviceReportsAnErrorAndRetries)
{
#ifndef RC_AGENT_HAVE_GSTREAMER
  GTEST_SKIP() << "built without GStreamer";
#else
  rc::audio::AudioConfig config;
  config.device = "hw:CARD=rc_agent_no_such_card";
  auto controls = std::make_shared<Robot::Controls>();
  auto sensors = std::make_shared<Robot::Sensors>();
  auto mutex = std::make_shared<std::mutex>();
  auto node = std::make_shared<rc::audio::AudioStreamNode>(
      controls, sensors, mutex, config, []() { return std::string("127.0.0.1"); },
      std::chrono::milliseconds(50));
  controls->mutable_audio()->set_enabled(true);
  node->step();
  if (sensors->audio().error().find("missing on the robot") != std::string::npos) {
    GTEST_SKIP() << sensors->audio().error();
  }
  EXPECT_FALSE(sensors->audio().streaming());
  EXPECT_FALSE(sensors->audio().error().empty());
  // Switching off clears the error.
  controls->mutable_audio()->set_enabled(false);
  node->step();
  EXPECT_TRUE(sensors->audio().error().empty());
#endif
}
