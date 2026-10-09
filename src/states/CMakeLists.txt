add_fsm_state_simple(PBVSRobogamiController_Initial)
add_fsm_state_simple(RobogamiStretchOut)

if(NOT TARGET mc_rtc::mc_rtc_ros)
  message(FATAL_ERROR "mc_rtc ROS2 plugin is required to build RobogamiTorsoTiltPBVS")
endif()
find_package(geometry_msgs REQUIRED)
add_fsm_state_simple(RobogamiTorsoTiltPBVS)
target_link_libraries(RobogamiTorsoTiltPBVS PUBLIC mc_rtc::mc_rtc_ros
                       geometry_msgs::geometry_msgs__rosidl_typesupport_cpp)

add_fsm_data_directory(data)
