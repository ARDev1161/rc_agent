#include <gtest/gtest.h>

#include "modules/chat/chat_bridge_node.h"

namespace {
void add(Robot::Controls &controls, const std::string &id, const std::string &text,
         const std::string &sender = "operator")
{
  auto *m = controls.add_chat();
  m->set_message_id(id);
  m->set_sender(sender);
  m->set_text(text);
}
}  // namespace

TEST(ChatInbox, ActsOncePerMessageId)
{
  ChatInbox inbox;
  Robot::Controls controls;
  add(controls, "o1", "Поезжай на кухню");
  EXPECT_EQ(inbox.update(controls.chat()), std::vector<std::string>{"Поезжай на кухню"});
  // The same history arrives on every exchange: nothing new.
  EXPECT_TRUE(inbox.update(controls.chat()).empty());
  // Two messages between exchanges both get through, oldest first.
  add(controls, "o2", "на базу");
  add(controls, "o3", "стоп");
  EXPECT_EQ(inbox.update(controls.chat()), (std::vector<std::string>{"на базу", "стоп"}));
  EXPECT_TRUE(inbox.update(controls.chat()).empty());
}

TEST(ChatInbox, IgnoresEmptyBlankAndRobotMessages)
{
  ChatInbox inbox;
  Robot::Controls controls;
  add(controls, "", "no id");
  add(controls, "o1", "  \n");
  add(controls, "r1", "echo", "robot");
  EXPECT_TRUE(inbox.update(controls.chat()).empty());
}

TEST(ChatOutbox, KeepsShortHistoryWithUniqueIds)
{
  ChatOutbox outbox("rX", 3);
  outbox.add("Что значит «база»?", false);
  outbox.add("(and (at robot1 zone_3))", true);
  Robot::Sensors sensors;
  outbox.writeTo(sensors);
  ASSERT_EQ(sensors.chat_size(), 2);
  EXPECT_EQ(sensors.chat(0).message_id(), "rX-1");
  EXPECT_EQ(sensors.chat(0).sender(), "robot");
  EXPECT_FALSE(sensors.chat(0).detail());
  EXPECT_TRUE(sensors.chat(1).detail());
  outbox.add("a", false);
  outbox.add("b", false);
  outbox.writeTo(sensors);
  ASSERT_EQ(sensors.chat_size(), 3);
  EXPECT_EQ(sensors.chat(0).message_id(), "rX-2");
  EXPECT_EQ(sensors.chat(2).text(), "b");
}
