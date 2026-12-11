cmake_minimum_required(VERSION 3.10...4.0)
project(kinect2_bridge C CXX)

cmake_policy(SET CMP0057 NEW)

# Additional cmake modules
LIST(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -DBT_USE_DOUBLE_PRECISION -Wall")
# Unused warnings
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wuninitialized -Winit-self -Wunused-function -Wunused-label -Wunused-variable -Wunused-but-set-variable -Wunused-but-set-parameter")
# Additional warnings
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Warray-bounds -Wtype-limits -Wreturn-type -Wsequence-point -Wparentheses -Wmissing-braces -Wchar-subscripts -Wswitch -Wwrite-strings -Wenum-compare -Wempty-body")
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wlogical-op")
endif()

# Check for C++17 support
INCLUDE(CheckCXXCompilerFlag)
CHECK_CXX_COMPILER_FLAG("-std=c++17" COMPILER_SUPPORTS_CXX17)
IF(COMPILER_SUPPORTS_CXX17)
SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17")
ELSE()
  MESSAGE(ERROR "The compiler ${CMAKE_CXX_COMPILER} has no C++17 support. Please use a different C++ compiler.")
ENDIF()

################################################################################
# Dependencies
################################################################################

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 QUIET NO_MODULE)
find_package(freenect2 REQUIRED HINTS "$ENV{HOME}/freenect2")
find_package(image_transport REQUIRED)
find_package(kinect2_registration REQUIRED)
find_package(LibUSB REQUIRED) # TODO: This should come from libfreenect2
find_package(OpenCL)
find_package(OpenCV REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcutils REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(TurboJPEG REQUIRED) # TODO: This should come from libfreenect2

################################################################################
# Soures
################################################################################

set(KINECT2_BRIDGE_SOURCES
  src/bridge/kinect2_bridge.cpp
  src/bridge/native_color.cpp
  src/bridge/depth_viridis.cpp
)

set(KINECT2_DOWNSCALER_SOURCES
  src/image/kinect2_downscaler.cpp
)

################################################################################
# Libraries
################################################################################

set(KINECT2_BRIDGE_LIBRARIES
  cv_bridge::cv_bridge
  ${freenect2_LIBRARIES}
  image_transport::image_transport
  kinect2_registration::kinect2_registration
  ${LibUSB_LIBRARIES}
  ${OpenCV_LIBRARIES}
  pthread
  ${rcl_interfaces_TARGETS}
  rclcpp::rclcpp
  rcutils::rcutils
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  tf2::tf2
  ${TurboJPEG_LIBRARIES}
)

SET(KINECT2_DOWNSCALER_LIBRARIES
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBRARIES}
  rclcpp::rclcpp
  rcutils::rcutils
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

################################################################################
# Ament dependencies
################################################################################

set(KINECT2_BRIDGE_AMENT_DEPENDS
  image_transport
  cv_bridge
  kinect2_registration
  rcl_interfaces
  rclcpp
  rcutils
  sensor_msgs
  std_msgs
  tf2
)

set(KINECT2_DOWNSCALER_AMENT_DEPENDS
  cv_bridge
  image_transport
  rclcpp
  rcutils
  sensor_msgs
  std_msgs
)

################################################################################
# Build Configuration
################################################################################

if(OpenCL_FOUND)
  add_definitions(-DDEPTH_REG_OPENCL)
  find_path(OpenCL_HPP_INCLUDE_DIR CL/opencl.hpp)
  if(OpenCL_HPP_INCLUDE_DIR)
    add_compile_definitions(KINECT_IMAGE_OPENCL CL_HPP_TARGET_OPENCL_VERSION=120 CL_HPP_MINIMUM_OPENCL_VERSION=120)
    include_directories(${OpenCL_HPP_INCLUDE_DIR})
    list(APPEND KINECT2_BRIDGE_SOURCES
      src/bridge/image_transforms_opencl.cpp
      src/bridge/color_registration_opencl.cpp)
    list(APPEND KINECT2_BRIDGE_LIBRARIES OpenCL::OpenCL)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
      find_path(KINECT_VA_FRAME_INCLUDE_DIR libfreenect2/vaapi_frame.hpp
        PATHS ${freenect2_INCLUDE_DIRS} NO_DEFAULT_PATH)
      find_path(KINECT_CL_VA_INCLUDE_DIR CL/cl_va_api_media_sharing_intel.h)
      find_package(PkgConfig QUIET)
      if(PkgConfig_FOUND)
        pkg_check_modules(KINECT_VA QUIET IMPORTED_TARGET libva)
      endif()
      if(KINECT_VA_FRAME_INCLUDE_DIR AND KINECT_CL_VA_INCLUDE_DIR AND TARGET PkgConfig::KINECT_VA)
        set(KINECT_VA_SHARING ON)
        add_compile_definitions(KINECT_VA_SHARING)
        include_directories(${KINECT_CL_VA_INCLUDE_DIR})
        list(APPEND KINECT2_BRIDGE_SOURCES src/bridge/va_color_opencl.cpp)
        list(APPEND KINECT2_BRIDGE_LIBRARIES PkgConfig::KINECT_VA)
      endif()
    endif()
  endif()
endif()
if(TARGET Eigen3::Eigen)
  add_definitions(-DDEPTH_REG_CPU)
endif()

# TODO: Modify path for target access
add_definitions(-DK2_CALIB_PATH="${PROJECT_SOURCE_DIR}/data/")

include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${freenect2_INCLUDE_DIRS}
  ${kinect2_registration_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

################################################################################
# Nodes
################################################################################

#
# kinect2_bridge node
#

add_executable(kinect2_bridge
  ${KINECT2_BRIDGE_SOURCES}
  src/cli/kinect2_bridge_node.cpp
)
target_link_libraries(kinect2_bridge
  ${KINECT2_BRIDGE_LIBRARIES}
)

#
# kinect2_downscaler node
#

add_executable(kinect2_downscaler
  ${KINECT2_DOWNSCALER_SOURCES}
  src/cli/kinect2_downscaler_node.cpp
)
target_link_libraries(kinect2_downscaler
  ${KINECT2_DOWNSCALER_LIBRARIES}
)

################################################################################
# Components
################################################################################

#
# kinect2_bridge component
#

add_library(kinect2_bridge_component SHARED
  ${KINECT2_BRIDGE_SOURCES}
  src/components/kinect2_bridge_component.cpp
)
target_link_libraries(kinect2_bridge_component
  ${KINECT2_BRIDGE_LIBRARIES}
  rclcpp_components::component
)

# Register the component
rclcpp_components_register_node(
  kinect2_bridge_component
  PLUGIN "kinect2_bridge::Kinect2BridgeComponent"
  EXECUTABLE kinect2_bridge_component_node
)

#
# kinect2_downscaler component
#

add_library(kinect2_downscaler_component SHARED
  ${KINECT2_DOWNSCALER_SOURCES}
  src/components/kinect2_downscaler_component.cpp
)
target_link_libraries(kinect2_downscaler_component
  ${KINECT2_DOWNSCALER_LIBRARIES}
  rclcpp_components::component
)

# Register the component
rclcpp_components_register_node(
  kinect2_downscaler_component
  PLUGIN "kinect2_bridge::Kinect2DownscalerComponent"
  EXECUTABLE kinect2_downscaler_component_node
)

################################################################################
# Install
################################################################################

# Mark executables for installation
install(
  TARGETS
    kinect2_bridge
    kinect2_downscaler
  ARCHIVE DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Mark components for installation
install(
  TARGETS
    kinect2_bridge_component
    kinect2_downscaler_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)

# Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

# Install data files
install(DIRECTORY
  data
  DESTINATION share/${PROJECT_NAME}
)

################################################################################
# Testing
################################################################################

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(class_loader REQUIRED)
  ament_add_gtest(test_bridge test/test_bridge.cpp TIMEOUT 90)
  if(TARGET test_bridge)
    target_link_libraries(test_bridge kinect2_bridge_component)
  endif()

  if(OpenCL_FOUND AND OpenCL_HPP_INCLUDE_DIR)
    ament_add_gtest(test_gpu_images test/test_gpu_images.cpp test/test_color_registration.cpp TIMEOUT 90)
    if(TARGET test_gpu_images)
      target_link_libraries(test_gpu_images kinect2_bridge_component)
    endif()
  endif()

  if(KINECT_VA_SHARING)
    ament_add_gtest(test_va_color test/test_va_color.cpp)
    if(TARGET test_va_color)
      target_link_libraries(test_va_color kinect2_bridge_component)
    endif()
  endif()

  ament_add_gtest(test_component test/test_component.cpp)
  if(TARGET test_component)
    target_link_libraries(test_component class_loader::class_loader rclcpp_components::component)
    target_compile_definitions(test_component PRIVATE
      KINECT_COMPONENT_LIBRARY="$<TARGET_FILE:kinect2_bridge_component>")
    add_dependencies(test_component kinect2_bridge_component)
  endif()

  find_package(ament_lint_auto REQUIRED)

  # Copyright and license must be present in all source files
  set(ament_cmake_copyright_FOUND TRUE)

  # The following line skips cpplint (only works in a git repo)
  # Uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()

################################################################################
# Declare an ament Package
################################################################################

# Export the component so that the plugin XML is generated
ament_export_dependencies(rclcpp_components)

ament_package()
