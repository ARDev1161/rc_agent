#ifndef RC_AGENT_AUDIO_CONFIG_H_
#define RC_AGENT_AUDIO_CONFIG_H_

#include <optional>
#include <stdexcept>
#include <string>

#include "config/configprocessor.h"
#include "rc_api_v2.pb.h"

namespace rc::audio {

/// Capability the robot advertises when its microphone can be streamed.
inline constexpr const char *kCapability = "audio.microphone";

/**
 * @brief Robot microphone settings from libconfig group Amur.API.audio.
 *
 * Everything here is robot-local: the operator can only switch the stream on
 * and off, it never chooses the device, codec or pipeline.
 */
struct AudioConfig
{
  enum class Source { Alsa, Pulse, Test };

  Source source = Source::Alsa;
  std::string device = "default";  ///< ALSA PCM ("default", "hw:0,0", "pulse") or PulseAudio source.
  std::string pulse_server;        ///< Optional PULSE_SERVER, e.g. "unix:/var/run/pulse/native".
  rc::api::v2::AudioCodec codec = rc::api::v2::AUDIO_CODEC_L16;
  int sample_rate = 16000;         ///< Hz of the captured and sent audio (PCMU: always 8000).
  int channels = 1;
  double gain = 1.0;               ///< Linear microphone gain on the robot (0..10).
  int port = 5602;                 ///< Operator UDP port.
  int bitrate_kbps = 32;           ///< Opus only.
  std::string host;                ///< Optional fixed operator host; empty = the connected operator.

  /// RTP clock rate the receiver must use.
  int rtpClockRate() const
  {
    return codec == rc::api::v2::AUDIO_CODEC_OPUS ? 48000 : sample_rate;
  }
  /// RTP payload type: PCMU has the static type 0, the others a dynamic one.
  int payloadType() const
  {
    return codec == rc::api::v2::AUDIO_CODEC_PCMU ? 0 : 96;
  }
};

/// Characters allowed in device names, server addresses and hosts. They are set as
/// element properties (never parsed as a pipeline), this only rejects garbage early.
inline bool safeToken(const std::string &value)
{
  return value.size() < 256 &&
         value.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ"
                                 "0123456789._:,/-=@[]") == std::string::npos;
}

/**
 * @brief Read Amur.API.audio.
 * @return std::nullopt when the group is absent (no microphone configured).
 * @throws std::invalid_argument for a present but malformed group.
 */
inline std::optional<AudioConfig> loadAudioConfig(ConfigProcessor &config)
{
  if (!config.isAggregate("Amur.API.audio")) {
    return std::nullopt;
  }
  AudioConfig out;
  auto fail = [](const std::string &what) {
    throw std::invalid_argument("Amur.API.audio: " + what);
  };

  std::string text;
  if (config.searchString("Amur.API.audio.source", text) == EXIT_SUCCESS) {
    if (text == "alsa") out.source = AudioConfig::Source::Alsa;
    else if (text == "pulse") out.source = AudioConfig::Source::Pulse;
    else if (text == "test") out.source = AudioConfig::Source::Test;
    else fail("source must be \"alsa\", \"pulse\" or \"test\"");
  }
  if (config.searchString("Amur.API.audio.device", text) == EXIT_SUCCESS) {
    out.device = text;
  } else if (out.source == AudioConfig::Source::Pulse) {
    out.device.clear();  // the server's default source
  }
  if (!safeToken(out.device)) fail("bad device \"" + out.device + "\"");
  if (config.searchString("Amur.API.audio.pulse_server", text) == EXIT_SUCCESS) {
    if (!safeToken(text)) fail("bad pulse_server");
    out.pulse_server = text;
  }
  if (config.searchString("Amur.API.audio.host", text) == EXIT_SUCCESS) {
    if (!safeToken(text)) fail("bad host");
    out.host = text;
  }
  if (config.searchString("Amur.API.audio.codec", text) == EXIT_SUCCESS) {
    if (text == "l16") out.codec = rc::api::v2::AUDIO_CODEC_L16;
    else if (text == "pcmu") out.codec = rc::api::v2::AUDIO_CODEC_PCMU;
    else if (text == "opus") out.codec = rc::api::v2::AUDIO_CODEC_OPUS;
    else fail("codec must be \"l16\", \"pcmu\" or \"opus\"");
  }
  int number = 0;
  if (config.searchInt("Amur.API.audio.sample_rate", number) == EXIT_SUCCESS) out.sample_rate = number;
  if (config.searchInt("Amur.API.audio.channels", number) == EXIT_SUCCESS) out.channels = number;
  if (config.searchInt("Amur.API.audio.port", number) == EXIT_SUCCESS) out.port = number;
  if (config.searchInt("Amur.API.audio.bitrate_kbps", number) == EXIT_SUCCESS) out.bitrate_kbps = number;
  float gain = 0.0f;
  if (config.searchFloat("Amur.API.audio.gain", gain) == EXIT_SUCCESS) {
    out.gain = gain;
  } else if (config.searchInt("Amur.API.audio.gain", number) == EXIT_SUCCESS) {
    out.gain = number;
  }

  if (out.codec == rc::api::v2::AUDIO_CODEC_PCMU) {
    out.sample_rate = 8000;  // G.711 is 8 kHz by definition
  }
  if (out.codec == rc::api::v2::AUDIO_CODEC_OPUS) {
    const int r = out.sample_rate;
    if (r != 8000 && r != 12000 && r != 16000 && r != 24000 && r != 48000)
      fail("opus needs sample_rate 8000, 12000, 16000, 24000 or 48000");
  }
  if (out.sample_rate < 8000 || out.sample_rate > 48000) fail("sample_rate must be 8000..48000");
  if (out.channels < 1 || out.channels > 2) fail("channels must be 1 or 2");
  if (out.port < 1024 || out.port > 65535) fail("port must be 1024..65535");
  if (out.bitrate_kbps < 6 || out.bitrate_kbps > 256) fail("bitrate_kbps must be 6..256");
  if (!(out.gain >= 0.0 && out.gain <= 10.0)) fail("gain must be 0..10");
  return out;
}

}  // namespace rc::audio

#endif  // RC_AGENT_AUDIO_CONFIG_H_
