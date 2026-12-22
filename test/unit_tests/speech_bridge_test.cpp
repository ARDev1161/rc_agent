#include <gtest/gtest.h>

#include "modules/speech/speech_bridge_node.h"

namespace {
rc::api::v2::SpeechRequest request(const std::string &id, const std::string &text, bool stop = false)
{
  rc::api::v2::SpeechRequest r;
  r.set_request_id(id);
  r.set_text(text);
  r.set_stop(stop);
  return r;
}
}  // namespace

TEST(SpeechRequestFilter, ActsOncePerRequestId)
{
  SpeechRequestFilter filter;
  auto a = filter.update(request("1", "Привет"));
  ASSERT_TRUE(a);
  EXPECT_FALSE(a->stop);
  EXPECT_EQ(a->text, "Привет");
  // The same snapshot arrives on every exchange: no repeat.
  EXPECT_FALSE(filter.update(request("1", "Привет")));
  // Operator repeat = new id with the same text.
  EXPECT_TRUE(filter.update(request("2", "Привет")));
  auto stop = filter.update(request("3", "", true));
  ASSERT_TRUE(stop);
  EXPECT_TRUE(stop->stop);
  // An old id coming back (resend after reconnect) is ignored.
  EXPECT_FALSE(filter.update(request("2", "Привет")));
}

TEST(SpeechRequestFilter, IgnoresEmpty)
{
  SpeechRequestFilter filter;
  EXPECT_FALSE(filter.update(request("", "text")));
  EXPECT_FALSE(filter.update(request("4", "  \n")));
}

TEST(SpeechText, TruncateKeepsUtf8Characters)
{
  EXPECT_EQ(truncateUtf8("абв", 3), "а");   // 2-byte letters: never half a letter
  EXPECT_EQ(truncateUtf8("абв", 4), "аб");
  EXPECT_EQ(truncateUtf8("abc", 10), "abc");
}
