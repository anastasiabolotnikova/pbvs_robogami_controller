cmake_minimum_required(VERSION 3.10)

set(CXX_DISABLE_WERROR 1)
set(CMAKE_CXX_STANDARD 11)

set(PROJECT_NAME PBVSRobogamiController)
set(PROJECT_DESCRIPTION "PBVSRobogamiController")
set(PROJECT_URL "")

project(${PROJECT_NAME} CXX)

# Check if the project is built inside mc_rtc
if(NOT TARGET mc_rtc::mc_control)
  find_package(mc_rtc REQUIRED)
endif()

find_description_package(person_description)
# The cup carried at the end-effector is described in this repository (description/)
set(CUP_DESCRIPTION_PATH "${CMAKE_CURRENT_SOURCE_DIR}/description")

add_subdirectory(src)

set(AROBASE "@")
configure_file(etc/PBVSRobogamiController.in.yaml "${CMAKE_CURRENT_BINARY_DIR}/etc/PBVSRobogamiController.yaml")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/etc/PBVSRobogamiController.yaml" DESTINATION "${MC_CONTROLLER_RUNTIME_INSTALL_PREFIX}/etc")
