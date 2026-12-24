#ifndef RC_AGENT_AUDIO_SENDER_H_
#define RC_AGENT_AUDIO_SENDER_H_

#include <string>

#include "audio_config.h"

namespace rc::audio {

/**
 * @brief GStreamer microphone -> RTP/UDP sender, built element by element.
 *
 * source ! audioconvert ! audioresample ! rate/channels ! volume(gain)
 *        ! [audioconvert ! S16BE ! rtpL16pay | mulawenc ! rtppcmupay | opusenc ! rtpopuspay]
 *        ! udpsink host port
 *
 * Device names and hosts are element properties, never parsed as pipeline text.
 * Not thread safe: one owner (AudioStreamNode's timer) calls everything.
 * Without GStreamer at build time start() always fails with a message.
 */
class AudioSender
{
public:
  explicit AudioSender(AudioConfig config);
  ~AudioSender();
  AudioSender(const AudioSender &) = delete;
  AudioSender &operator=(const AudioSender &) = delete;

  /// Build and play the pipeline towards host:config.port. Stops a running one first.
  bool start(const std::string &host);
  void stop();
  bool running() const { return pipeline_ != nullptr; }
  const std::string &host() const { return host_; }
  /// Last start/runtime error, empty when fine.
  const std::string &error() const { return error_; }
  /// Handle bus messages; on an error or EOS the pipeline is stopped and
  /// error() set. @return false when the sender stopped because of it.
  bool poll();

private:
  AudioConfig config_;
  void *pipeline_ = nullptr;  // GstElement*, kept opaque so the header needs no GStreamer
  std::string host_;
  std::string error_;
};

}  // namespace rc::audio

#endif  // RC_AGENT_AUDIO_SENDER_H_
