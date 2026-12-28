#include "audio_sender.h"

#include <cstdlib>
#include <utility>
#include <vector>

#ifdef RC_AGENT_HAVE_GSTREAMER
#include <gst/gst.h>
#endif

namespace rc::audio {

AudioSender::AudioSender(AudioConfig config) : config_(std::move(config)) {}

AudioSender::~AudioSender() { stop(); }

#ifdef RC_AGENT_HAVE_GSTREAMER

namespace {

// RTP packet duration: 20 ms (the payloaders default to 10 ms packets).
constexpr gint64 kPacketTime = 20 * GST_MSECOND;

GstElement *makeElement(const char *factory, std::string &error)
{
  GstElement *element = gst_element_factory_make(factory, nullptr);
  if (!element && error.empty()) {
    error = std::string("GStreamer element \"") + factory + "\" is missing on the robot";
  }
  return element;
}

GstCaps *rawCaps(const AudioConfig &config, const char *format)
{
  GstCaps *caps = gst_caps_new_simple("audio/x-raw",
                                      "rate", G_TYPE_INT, config.sample_rate,
                                      "channels", G_TYPE_INT, config.channels, nullptr);
  if (format) gst_caps_set_simple(caps, "format", G_TYPE_STRING, format, nullptr);
  return caps;
}

}  // namespace

bool AudioSender::start(const std::string &host)
{
  stop();
  error_.clear();
  GError *init_error = nullptr;
  if (!gst_init_check(nullptr, nullptr, &init_error)) {
    error_ = std::string("GStreamer init failed: ") + (init_error ? init_error->message : "?");
    if (init_error) g_error_free(init_error);
    return false;
  }
  if (host.empty() || !safeToken(host)) {
    error_ = "no operator host";
    return false;
  }
  if (!config_.pulse_server.empty()) {
    // pulsesrc takes it as a property; the ALSA "pulse" PCM only from the environment.
    setenv("PULSE_SERVER", config_.pulse_server.c_str(), 1);
  }

  std::vector<GstElement *> chain;
  const char *src_factory = config_.source == AudioConfig::Source::Pulse ? "pulsesrc"
                          : config_.source == AudioConfig::Source::Test ? "audiotestsrc" : "alsasrc";
  GstElement *src = makeElement(src_factory, error_);
  chain.push_back(src);
  if (src) {
    if (config_.source == AudioConfig::Source::Test) {
      g_object_set(src, "is-live", TRUE, "volume", 0.2, nullptr);
    } else {
      if (!config_.device.empty()) g_object_set(src, "device", config_.device.c_str(), nullptr);
      // 20 ms reads (default 10 ms): half the packets over Wi-Fi/VPN, same latency budget.
      g_object_set(src, "latency-time", static_cast<gint64>(20000), nullptr);
      if (config_.source == AudioConfig::Source::Pulse && !config_.pulse_server.empty())
        g_object_set(src, "server", config_.pulse_server.c_str(), nullptr);
    }
  }
  chain.push_back(makeElement("audioconvert", error_));
  chain.push_back(makeElement("audioresample", error_));
  GstElement *raw_caps = makeElement("capsfilter", error_);
  if (raw_caps) {
    GstCaps *caps = rawCaps(config_, nullptr);
    g_object_set(raw_caps, "caps", caps, nullptr);
    gst_caps_unref(caps);
  }
  chain.push_back(raw_caps);
  GstElement *volume = makeElement("volume", error_);
  if (volume) g_object_set(volume, "volume", config_.gain, nullptr);
  chain.push_back(volume);

  switch (config_.codec) {
    case rc::api::v2::AUDIO_CODEC_PCMU: {
      chain.push_back(makeElement("audioconvert", error_));
      chain.push_back(makeElement("mulawenc", error_));
      GstElement *pay = makeElement("rtppcmupay", error_);
      if (pay) g_object_set(pay, "min-ptime", static_cast<gint64>(kPacketTime), nullptr);
      chain.push_back(pay);
      break;
    }
    case rc::api::v2::AUDIO_CODEC_OPUS: {
      chain.push_back(makeElement("audioconvert", error_));
      GstElement *enc = makeElement("opusenc", error_);
      if (enc) g_object_set(enc, "bitrate", config_.bitrate_kbps * 1000, nullptr);
      chain.push_back(enc);
      GstElement *pay = makeElement("rtpopuspay", error_);
      if (pay) g_object_set(pay, "pt", 96u, nullptr);
      chain.push_back(pay);
      break;
    }
    default: {
      chain.push_back(makeElement("audioconvert", error_));
      GstElement *be_caps = makeElement("capsfilter", error_);
      if (be_caps) {
        GstCaps *caps = rawCaps(config_, "S16BE");
        g_object_set(be_caps, "caps", caps, nullptr);
        gst_caps_unref(caps);
      }
      chain.push_back(be_caps);
      GstElement *pay = makeElement("rtpL16pay", error_);
      if (pay) g_object_set(pay, "pt", 96u, "min-ptime", static_cast<gint64>(kPacketTime), nullptr);
      chain.push_back(pay);
      break;
    }
  }
  GstElement *sink = makeElement("udpsink", error_);
  if (sink) {
    g_object_set(sink, "host", host.c_str(), "port", config_.port,
                 "sync", FALSE, "async", FALSE, nullptr);
  }
  chain.push_back(sink);

  GstElement *pipeline = gst_pipeline_new("rc_agent_audio");
  bool ok = error_.empty() && pipeline;
  for (GstElement *element : chain) {
    if (!element) continue;
    if (ok) gst_bin_add(GST_BIN(pipeline), element);  // the bin takes the floating ref
    else gst_object_unref(element);
  }
  if (!ok) {
    if (pipeline) gst_object_unref(pipeline);
    if (error_.empty()) error_ = "cannot create the audio pipeline";
    return false;
  }
  for (std::size_t i = 0; i + 1 < chain.size(); ++i) {
    if (!gst_element_link(chain[i], chain[i + 1])) {
      error_ = std::string("cannot link ") + GST_ELEMENT_NAME(chain[i]) + " -> " +
               GST_ELEMENT_NAME(chain[i + 1]) + " (unsupported rate/channels?)";
      gst_object_unref(pipeline);
      return false;
    }
  }
  pipeline_ = pipeline;
  host_ = host;
  if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
    poll();  // picks up the element's error message (e.g. no such ALSA device)
    if (error_.empty()) error_ = "audio pipeline does not start (device " + config_.device + ")";
    stop();
    return false;
  }
  return true;
}

void AudioSender::stop()
{
  if (!pipeline_) return;
  auto *pipeline = static_cast<GstElement *>(pipeline_);
  gst_element_set_state(pipeline, GST_STATE_NULL);
  gst_object_unref(pipeline);
  pipeline_ = nullptr;
  host_.clear();
}

bool AudioSender::poll()
{
  if (!pipeline_) return true;
  auto *pipeline = static_cast<GstElement *>(pipeline_);
  GstBus *bus = gst_element_get_bus(pipeline);
  bool alive = true;
  while (GstMessage *msg = gst_bus_pop_filtered(
             bus, static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS))) {
    if (GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
      GError *err = nullptr;
      gchar *debug = nullptr;
      gst_message_parse_error(msg, &err, &debug);
      error_ = std::string(GST_OBJECT_NAME(GST_MESSAGE_SRC(msg))) + ": " +
               (err ? err->message : "error");
      if (err) g_error_free(err);
      g_free(debug);
    } else {
      error_ = "audio source ended";
    }
    gst_message_unref(msg);
    alive = false;
  }
  gst_object_unref(bus);
  if (!alive) stop();
  return alive;
}

#else  // !RC_AGENT_HAVE_GSTREAMER

bool AudioSender::start(const std::string &)
{
  error_ = "rc_agent was built without GStreamer";
  return false;
}

void AudioSender::stop() { host_.clear(); }

bool AudioSender::poll() { return true; }

#endif

}  // namespace rc::audio
