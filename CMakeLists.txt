cmake_minimum_required(VERSION 3.5)
project(rc_agent)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Include generated *.pb.h files
include_directories("${CMAKE_CURRENT_BINARY_DIR}")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nlohmann_json QUIET)

find_package(rclcpp_action REQUIRED)
find_package(action_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  add_subdirectory(test)
endif()

# Copy config from source to build
configure_file(
        robot.cfg.in
        robot.cfg
        )

add_subdirectory(system)
add_subdirectory(network)
add_subdirectory(config)

include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/network/protobuf/generated
  #${nav2_msgs_INCLUDE_DIRS}
  #${rclcpp_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

set(CONFIG_PROCESSOR
    config/configprocessor.h
    config/configprocessor.cpp
   )

set(VIDEO_SOURCES
    modules/video/stream_pipeline_receiver.h
    modules/video/stream_pipeline_receiver.cpp
    modules/video/video_control_node.h
    modules/video/video_source_relay.h
)

set(BATTERY_SOURCES
    modules/battery/battery_state_adapter.h
    modules/battery/battery_state_handler.h
    modules/battery/battery_state_handler.cpp
    modules/battery/battery_state_node.h
    modules/battery/battery_state_node.cpp
)

set(SPEECH_SOURCES
    modules/speech/speech_bridge_node.h
    modules/speech/speech_bridge_node.cpp
)

# Robot microphone sender (optional): without GStreamer development files the
# agent builds and reports "built without GStreamer" when audio is requested.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(GST IMPORTED_TARGET gstreamer-1.0)
endif()
set(AUDIO_SOURCES
    modules/audio/audio_config.h
    modules/audio/audio_sender.h
    modules/audio/audio_sender.cpp
    modules/audio/audio_stream_node.h
    modules/audio/audio_stream_node.cpp
)
function(rc_agent_use_gstreamer target)
  if(GST_FOUND)
    target_compile_definitions(${target} PRIVATE RC_AGENT_HAVE_GSTREAMER=1)
    target_link_libraries(${target} PkgConfig::GST)
  endif()
endfunction()
set(CHAT_SOURCES
    modules/chat/chat_bridge_node.h
    modules/chat/chat_bridge_node.cpp
)

set(NAVIGATOR_SOURCES
    modules/nav2/nav_command.h
    modules/nav2/nav_command.cpp
    modules/nav2/robot_navigator_handler.cpp
    modules/nav2/robot_navigator_handler.h
    modules/nav2/robot_navigator.h
    modules/nav2/robot_navigator.cpp
)

set(BASECONTROL_SOURCES
    modules/basecontrol/basecontrol.h
    modules/basecontrol/basecontrol.cpp
)

set(MAP_SOURCES
    modules/map/map_node.h
    modules/map/map_node.cpp
    modules/map/path_downsample.h
)

set(MODULES
    ${VIDEO_SOURCES}
    ${BATTERY_SOURCES}
    ${SPEECH_SOURCES}
    ${AUDIO_SOURCES}
    ${CHAT_SOURCES}
    ${MAP_SOURCES}
    ${NAVIGATOR_SOURCES}
    ${BASECONTROL_SOURCES}
)

add_executable(${PROJECT_NAME}
  main.cpp
  ${CONFIG_PROCESSOR}
  ${MODULES}
)
target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
rc_agent_use_gstreamer(${PROJECT_NAME})

if(BUILD_TESTING)
  ament_add_gtest(nav2_endpoint_binding_test
    test/unit_tests/nav2_endpoint_binding_test.cpp
    modules/nav2/robot_navigator.cpp
    modules/nav2/robot_navigator_handler.cpp
    modules/nav2/nav_command.cpp
  )
  if(TARGET nav2_endpoint_binding_test)
    target_include_directories(nav2_endpoint_binding_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(nav2_endpoint_binding_test
      rclcpp rclcpp_action geometry_msgs nav2_msgs lifecycle_msgs action_msgs)
    target_link_libraries(nav2_endpoint_binding_test RobotProtos)
  endif()

  ament_add_gtest(map_endpoint_binding_test
    test/unit_tests/map_endpoint_binding_test.cpp
    modules/map/map_node.cpp
  )
  if(TARGET map_endpoint_binding_test)
    target_include_directories(map_endpoint_binding_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(map_endpoint_binding_test rclcpp nav_msgs std_msgs tf2 tf2_ros geometry_msgs action_msgs)
    target_link_libraries(map_endpoint_binding_test RobotProtos)
  endif()

  ament_add_gtest(velocity_watchdog_dds_test
    test/unit_tests/velocity_watchdog_dds_test.cpp
    modules/basecontrol/basecontrol.cpp
  )
  if(TARGET velocity_watchdog_dds_test)
    target_include_directories(velocity_watchdog_dds_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(velocity_watchdog_dds_test rclcpp geometry_msgs nav_msgs)
    target_link_libraries(velocity_watchdog_dds_test RobotProtos)
  endif()

  set(RC_API_V2_OPERATOR_SOURCE "" CACHE PATH "Pinned AmurCore source for the optional integration smoke")
  if(RC_API_V2_OPERATOR_SOURCE)
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/rc_v2_peer")
    configure_file("${RC_API_V2_OPERATOR_SOURCE}/network/server.h"
      "${CMAKE_CURRENT_BINARY_DIR}/rc_v2_peer/amurcore_peer_server.h" COPYONLY)
    add_executable(v2_peer_dds_smoke
      tests/v2_peer_dds_smoke.cpp
      modules/basecontrol/basecontrol.cpp
      ${NAVIGATOR_SOURCES}
      network/client.cpp
      "${RC_API_V2_OPERATOR_SOURCE}/network/server.cpp"
    )
    add_dependencies(v2_peer_dds_smoke RobotProtos)
    target_include_directories(v2_peer_dds_smoke PRIVATE
      "${CMAKE_CURRENT_SOURCE_DIR}"
      "${CMAKE_CURRENT_BINARY_DIR}/rc_v2_peer"
      "${RC_API_V2_OPERATOR_SOURCE}/network")
    ament_target_dependencies(v2_peer_dds_smoke
      rclcpp rclcpp_action geometry_msgs nav_msgs nav2_msgs lifecycle_msgs action_msgs)
    target_link_libraries(v2_peer_dds_smoke RobotProtos)
    add_test(NAME v2_peer_dds_smoke
      COMMAND "${CMAKE_COMMAND}" -E env ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89
      bash "${RC_API_V2_OPERATOR_SOURCE}/tests/run_leased_peer_smoke.sh"
      $<TARGET_FILE:v2_peer_dds_smoke>)
    set_tests_properties(v2_peer_dds_smoke PROPERTIES TIMEOUT 30)
  endif()

  ament_add_gtest(endpoint_binding_test
    test/unit_tests/endpoint_binding_test.cpp
    modules/basecontrol/basecontrol.cpp
  )
  if(TARGET endpoint_binding_test)
    target_include_directories(endpoint_binding_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(endpoint_binding_test rclcpp geometry_msgs nav_msgs)
    target_link_libraries(endpoint_binding_test RobotProtos)
  endif()

  ament_add_gtest(battery_freshness_test
    test/unit_tests/battery_freshness_test.cpp
    modules/battery/battery_state_node.cpp
    modules/battery/battery_state_handler.cpp
  )
  if(TARGET battery_freshness_test)
    target_include_directories(battery_freshness_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(battery_freshness_test rclcpp sensor_msgs)
    target_link_libraries(battery_freshness_test RobotProtos)
  endif()

  ament_add_gtest(speech_bridge_test
    test/unit_tests/speech_bridge_test.cpp
    modules/speech/speech_bridge_node.cpp
  )
  if(TARGET speech_bridge_test)
    target_include_directories(speech_bridge_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(speech_bridge_test rclcpp std_msgs)
    target_link_libraries(speech_bridge_test RobotProtos)
  endif()

  ament_add_gtest(audio_stream_test
    test/unit_tests/audio_stream_test.cpp
    modules/audio/audio_sender.cpp
    modules/audio/audio_stream_node.cpp
    config/configprocessor.cpp
    TIMEOUT 30
  )
  if(TARGET audio_stream_test)
    target_include_directories(audio_stream_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(audio_stream_test rclcpp)
    target_link_libraries(audio_stream_test RobotProtos config++)
    rc_agent_use_gstreamer(audio_stream_test)
  endif()
  ament_add_gtest(chat_bridge_test
    test/unit_tests/chat_bridge_test.cpp
    modules/chat/chat_bridge_node.cpp
    modules/speech/speech_bridge_node.cpp
  )
  if(TARGET chat_bridge_test)
    target_include_directories(chat_bridge_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(chat_bridge_test rclcpp std_msgs)
    target_link_libraries(chat_bridge_test RobotProtos)
  endif()

  ament_add_gtest(video_control_service_test
    test/unit_tests/video_control_service_test.cpp
    config/configprocessor.cpp
    TIMEOUT 45
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=90
  )
  if(TARGET video_control_service_test)
    target_include_directories(video_control_service_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(video_control_service_test rclcpp sensor_msgs std_msgs)
    target_link_libraries(video_control_service_test NetworkController config++)
  endif()

  ament_add_gtest(video_pipeline_snapshot_test
    test/unit_tests/video_pipeline_snapshot_test.cpp
    modules/video/stream_pipeline_receiver.cpp
  )
  if(TARGET video_pipeline_snapshot_test)
    target_include_directories(video_pipeline_snapshot_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    ament_target_dependencies(video_pipeline_snapshot_test rclcpp std_msgs)
    target_link_libraries(video_pipeline_snapshot_test RobotProtos)
  endif()
endif()

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  sensor_msgs
  nav_msgs
  std_msgs
  rclcpp_action
  geometry_msgs
  tf2
  tf2_ros
  nav2_msgs
  action_msgs
  lifecycle_msgs
)

if(nlohmann_json_FOUND)
  target_compile_definitions(${PROJECT_NAME} PRIVATE HAVE_NLOHMANN_JSON)
  target_link_libraries(${PROJECT_NAME} nlohmann_json::nlohmann_json)
endif()

target_link_libraries(${PROJECT_NAME}
  NetworkController
  ${Boost_LIBRARIES}
)

if(libСonfig_LIB)
    target_link_libraries(${PROJECT_NAME} config++)
endif()

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch params
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md
        DESTINATION share/${PROJECT_NAME})

ament_package()
