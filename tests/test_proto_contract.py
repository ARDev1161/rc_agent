"""Wire compatibility tests for the additive RC API v2 migration.

Requires generated Python protobufs in PYTHONPATH. See .github/workflows/rc-api-v2.yml.
"""
import unittest

import base_pb2
import map_pb2
import navigation_pb2
import rc_api_v2_pb2
import robot_pb2
import video_pb2


class LegacyWireContract(unittest.TestCase):
    def test_existing_controls_field_numbers_unchanged(self):
        actual = {f.name: f.number for f in robot_pb2.Controls.DESCRIPTOR.fields}
        self.assertEqual({
            "cameraServos": 1, "wheelMotors": 2, "handMotors": 3,
            "baseControl": 4, "navControl": 5, "light": 6,
            "system": 7, "video_config": 8, "velocity_command": 9, "request_velocity_lease": 10,
            "speech": 11, "zone_rename": 12, "chat": 13, "audio": 14,
        }, actual)

    def test_existing_sensors_fields_and_additive_robot_info(self):
        actual = {f.name: f.number for f in robot_pb2.Sensors.DESCRIPTOR.fields}
        self.assertEqual({
            "wheelEncoders": 1, "handEncoders": 2, "baseControlStatus": 3,
            "navControlStatus": 4, "batteryState": 5, "imu": 6,
            "CPUTemperature": 7, "video_stream": 8, "robot_info": 9, "base_state": 10, "velocity_lease": 11,
            "chat": 12, "audio": 13,
        }, actual)
        self.assertEqual(
            robot_pb2.Sensors.DESCRIPTOR.fields_by_name["robot_info"].message_type.full_name,
            "rc.api.v2.RobotInfo",
        )

    def test_legacy_navigation_map_video_and_services_exist(self):
        self.assertEqual(base_pb2.BaseControl.DESCRIPTOR.fields_by_name["linearVelocity"].number, 2)
        self.assertEqual(base_pb2.BaseControl.DESCRIPTOR.fields_by_name["angularVelocity"].number, 3)
        self.assertEqual(len(navigation_pb2.NavCommandRequest.DESCRIPTOR.oneofs_by_name["command"].fields), 8)
        self.assertEqual(map_pb2.GetMapResponse.DESCRIPTOR.fields_by_name["map"].number, 1)
        self.assertEqual(video_pb2.VideoStream.DESCRIPTOR.fields_by_name["pipeline"].number, 1)
        self.assertIn("DataStreamExchange", robot_pb2.DESCRIPTOR.services_by_name["ClientOnRobot"].methods_by_name)
        self.assertIn("DataStreamExchange", robot_pb2.DESCRIPTOR.services_by_name["ServerOnRobot"].methods_by_name)


class V2Contract(unittest.TestCase):
    def test_robot_info_roundtrip_with_legacy_telemetry(self):
        sample = robot_pb2.Sensors()
        sample.robot_info.robot_id = "robot-001"
        sample.robot_info.display_name = "Dog"
        sample.robot_info.api_major = 2
        sample.robot_info.capabilities.add(id="manual.velocity", velocity_axes=["linear.x", "angular.z"])
        sample.batteryState.percentage = 0.85
        sample.navControlStatus.status = navigation_pb2.IN_PROGRESS
        restored = robot_pb2.Sensors.FromString(sample.SerializeToString())
        self.assertEqual(restored.robot_info.robot_id, "robot-001")
        self.assertEqual(list(restored.robot_info.capabilities[0].velocity_axes), ["linear.x", "angular.z"])
        self.assertAlmostEqual(restored.batteryState.percentage, 0.85, places=5)
        self.assertEqual(restored.navControlStatus.status, navigation_pb2.IN_PROGRESS)

    def test_acceptance_and_pause_are_distinct_from_completion(self):
        self.assertNotEqual(rc_api_v2_pb2.TaskStatus.ACCEPTED, rc_api_v2_pb2.TaskStatus.SUCCEEDED)
        self.assertNotEqual(rc_api_v2_pb2.TaskStatus.PAUSED, rc_api_v2_pb2.TaskStatus.CANCELED)

    def test_chat_oneof_clears_other_content(self):
        event = rc_api_v2_pb2.ChatMessage(text="Open door")
        self.assertEqual(event.WhichOneof("content"), "text")
        event.audio = b"\\x00\\x01"
        self.assertEqual(event.WhichOneof("content"), "audio")
        self.assertFalse(event.HasField("text"))

    def test_pose_state_carries_nav_paths(self):
        fields = {f.name: f.number for f in map_pb2.PoseState.DESCRIPTOR.fields}
        self.assertEqual({"pose": 1, "plan": 2, "local_plan": 3, "plan_seq": 4}, fields)
        state = map_pb2.PoseState()
        state.plan.frame_id = "map"
        state.plan.points.add(x=1.0, y=-2.5)
        state.local_plan.frame_id = "map"  # present and empty: no local plan
        state.plan_seq = 7
        decoded = map_pb2.PoseState.FromString(state.SerializeToString())
        self.assertTrue(decoded.HasField("plan"))
        self.assertTrue(decoded.HasField("local_plan"))
        self.assertFalse(decoded.HasField("pose"))
        self.assertEqual(len(decoded.local_plan.points), 0)
        self.assertEqual(decoded.plan.points[0].y, -2.5)
        # An old operator's PoseState (pose only) has no plan: no clear.
        self.assertFalse(map_pb2.PoseState(pose=map_pb2.Pose(position_x=1.0)).HasField("plan"))

    def test_rename_round_trip(self):
        controls = robot_pb2.Controls()
        controls.zone_rename.CopyFrom(robot_pb2.ZoneRename(
            request_id="edit-1", robot_id="test", zone_id=4294967297,
            expected_name="zone_1", name="Кухня"))
        decoded = robot_pb2.Controls.FromString(controls.SerializeToString())
        self.assertEqual(decoded.zone_rename, controls.zone_rename)
        self.assertFalse(decoded.HasField("speech"))

    def test_speech_request_is_one_struct_in_controls(self):
        field = robot_pb2.Controls.DESCRIPTOR.fields_by_name["speech"]
        self.assertEqual(field.message_type.full_name, "rc.api.v2.SpeechRequest")
        self.assertEqual({f.name: f.number for f in rc_api_v2_pb2.SpeechRequest.DESCRIPTOR.fields},
                         {"request_id": 1, "text": 2, "stop": 3})
        controls = robot_pb2.Controls()
        controls.speech.request_id = "s-1"
        controls.speech.text = "Внимание, робот едет"
        decoded = robot_pb2.Controls.FromString(controls.SerializeToString())
        self.assertEqual(decoded.speech.text, "Внимание, робот едет")
        self.assertFalse(decoded.speech.stop)

    def test_robot_microphone_switch_and_status(self):
        self.assertEqual(robot_pb2.Controls.DESCRIPTOR.fields_by_name["audio"].message_type.full_name,
                         "rc.api.v2.AudioConfig")
        self.assertEqual(robot_pb2.Sensors.DESCRIPTOR.fields_by_name["audio"].message_type.full_name,
                         "rc.api.v2.AudioStatus")
        self.assertEqual({f.name: f.number for f in rc_api_v2_pb2.AudioStatus.DESCRIPTOR.fields},
                         {"streaming": 1, "codec": 2, "sample_rate": 3, "channels": 4,
                          "port": 5, "payload_type": 6, "error": 7})
        self.assertEqual(rc_api_v2_pb2.AUDIO_CODEC_L16, 1)
        self.assertEqual(rc_api_v2_pb2.AUDIO_CODEC_PCMU, 2)
        self.assertEqual(rc_api_v2_pb2.AUDIO_CODEC_OPUS, 3)
        controls = robot_pb2.Controls()
        controls.audio.enabled = True
        self.assertTrue(robot_pb2.Controls.FromString(controls.SerializeToString()).audio.enabled)
        sensors = robot_pb2.Sensors()
        sensors.audio.streaming = True
        sensors.audio.codec = rc_api_v2_pb2.AUDIO_CODEC_L16
        sensors.audio.sample_rate = 16000
        sensors.audio.port = 5602
        self.assertEqual(robot_pb2.Sensors.FromString(sensors.SerializeToString()).audio, sensors.audio)

    def test_chat_history_in_both_directions(self):
        for message in (robot_pb2.Controls, robot_pb2.Sensors):
            field = message.DESCRIPTOR.fields_by_name["chat"]
            self.assertEqual(field.message_type.full_name, "rc.api.v2.ChatMessage")
            self.assertTrue(hasattr(message().chat, "add"))  # repeated: a history
        self.assertEqual(rc_api_v2_pb2.ChatMessage.DESCRIPTOR.fields_by_name["detail"].number, 8)
        sensors = robot_pb2.Sensors()
        sensors.chat.add(message_id="r-1", sender="robot", text="Что значит «база»?")
        sensors.chat.add(message_id="r-2", sender="robot", text="(and (at robot1 zone_3))", detail=True)
        decoded = robot_pb2.Sensors.FromString(sensors.SerializeToString())
        self.assertEqual([m.message_id for m in decoded.chat], ["r-1", "r-2"])
        self.assertTrue(decoded.chat[1].detail)

    def test_velocity_roundtrip_and_ttl(self):
        command = rc_api_v2_pb2.Velocity(valid_for_ms=300, sequence=9, frame_id="base_link")
        command.linear.x = 0.25
        command.angular.z = -0.4
        self.assertEqual(rc_api_v2_pb2.Velocity.FromString(command.SerializeToString()), command)
        self.assertEqual(command.linear.y, 0)


if __name__ == "__main__":
    unittest.main()

class Nav2CompletionSourceContract(unittest.TestCase):
    """Static guard only; real ROS2 action-server outcome tests remain required."""

    def test_rejected_goal_has_terminal_unknown_not_success(self):
        from pathlib import Path
        source = (Path(__file__).resolve().parents[1] /
                  "modules/nav2/robot_navigator.cpp").read_text()
        callback = source.split("void RobotNavigator::goalResponseCallback", 1)[1].split(
            "void RobotNavigator::feedbackCallback", 1)[0]
        rejected = callback.split("if (!goal_handle)", 1)[1].split("} else {", 1)[0]
        self.assertIn("ResultCode::UNKNOWN", rejected)
        self.assertIn("task_completed_ = true", rejected)
        self.assertNotIn("ResultCode::SUCCEEDED", rejected)

    def test_cancel_request_does_not_publish_terminal_status(self):
        from pathlib import Path
        source = (Path(__file__).resolve().parents[1] /
                  "modules/nav2/robot_navigator.cpp").read_text()
        cancel = source.split("void RobotNavigator::cancelTask()", 1)[1].split(
            "bool RobotNavigator::isTaskComplete()", 1)[0]
        self.assertIn("cancel_active_goal_", cancel)
        self.assertNotIn("async_cancel_all_goals()", cancel)
        self.assertNotIn("task_completed_ = true", cancel)
        self.assertNotIn("result_code_ =", cancel)



class Nav2FeedbackThreadSafetyContract(unittest.TestCase):
    """Guard the shared feedback throttle timestamp against unlocked reads."""

    def test_feedback_throttle_check_and_update_share_mutex(self):
        from pathlib import Path
        source = (Path(__file__).resolve().parents[1] /
                  "modules/nav2/robot_navigator.cpp").read_text()
        callback = source.split("void RobotNavigator::feedbackCallback(", 1)[1].split(
            "void RobotNavigator::resultCallback(", 1)[0]
        self.assertIn("std::lock_guard<std::mutex> lock(feedback_mutex_)", callback)
        self.assertIn("if ((now - last_feedback_time_).seconds() > 0.5)", callback)
        self.assertIn("last_feedback_time_ = now", callback)
        guarded = callback.split("std::lock_guard<std::mutex> lock(feedback_mutex_)", 1)[1]
        self.assertLess(guarded.index("if ((now - last_feedback_time_).seconds() > 0.5)"),
                        guarded.index("last_feedback_time_ = now"))
        self.assertLess(guarded.index("last_feedback_time_ = now"),
                        guarded.index("if (publish_feedback)"))
