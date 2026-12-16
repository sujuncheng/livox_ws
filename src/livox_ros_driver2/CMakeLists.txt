# Copyright(c) 2019 livoxtech limited.
cmake_minimum_required(VERSION 3.0)

include(cmake/version.cmake)
project(livox_ros_driver2 VERSION ${LIVOX_ROS_DRIVER2_VERSION} LANGUAGES CXX)
message(STATUS "livox_ros_driver2 version: ${LIVOX_ROS_DRIVER2_VERSION}")

add_definitions(-DBUILDING_ROS1)

find_package(Boost 1.54 REQUIRED COMPONENTS
  system
  thread
  chrono
)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  sensor_msgs
  std_msgs
  message_generation
  rosbag
  pcl_ros
)

find_package(PCL REQUIRED)

add_message_files(FILES
  CustomPoint.msg
  CustomMsg.msg
)

generate_messages(DEPENDENCIES
  std_msgs
)

find_package(PkgConfig)
pkg_check_modules(APR apr-1)
if(APR_FOUND)
  message(STATUS "APR_INCLUDE_DIRS: ${APR_INCLUDE_DIRS}")
  message(STATUS "APR_LIBRARIES: ${APR_LIBRARIES}")
endif()

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS sensor_msgs
  roscpp rospy std_msgs message_runtime
  pcl_ros
)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Choose Release or Debug" FORCE)
endif()

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_library(LIVOX_LIDAR_SDK_LIBRARY
  NAMES liblivox_lidar_sdk_static.a livox_lidar_sdk_static
  PATHS /usr/local/lib "$ENV{HOME}/.local/lib"
)
if(NOT LIVOX_LIDAR_SDK_LIBRARY)
  message(FATAL_ERROR "liblivox_lidar_sdk_static.a not found in /usr/local/lib or $ENV{HOME}/.local/lib. Please build and install Livox-SDK2 first.")
endif()

find_path(LIVOX_LIDAR_SDK_INCLUDE_DIR
  NAMES livox_lidar_api.h
  PATHS /usr/local/include "$ENV{HOME}/.local/include"
)
if(NOT LIVOX_LIDAR_SDK_INCLUDE_DIR)
  message(FATAL_ERROR "livox_lidar_api.h not found in /usr/local/include or $ENV{HOME}/.local/include. Please build and install Livox-SDK2 first.")
endif()

link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

add_library(${PROJECT_NAME}_objects OBJECT "")

target_compile_options(${PROJECT_NAME}_objects
  PRIVATE $<$<CXX_COMPILER_ID:GNU>:-Wall>
)

add_dependencies(${PROJECT_NAME}_objects ${PROJECT_NAME}_generate_messages_cpp)

target_sources(${PROJECT_NAME}_objects
  PRIVATE
  src/driver_node.cpp
  src/lds.cpp
  src/lds_lidar.cpp
  src/lddc.cpp
  src/livox_ros_driver2.cpp

  src/comm/comm.cpp
  src/comm/ldq.cpp
  src/comm/semaphore.cpp
  src/comm/lidar_imu_data_queue.cpp
  src/comm/cache_index.cpp
  src/comm/pub_handler.cpp

  src/parse_cfg_file/parse_cfg_file.cpp
  src/parse_cfg_file/parse_livox_lidar_cfg.cpp

  src/call_back/lidar_common_callback.cpp
  src/call_back/livox_lidar_callback.cpp
)

target_include_directories(${PROJECT_NAME}_objects
  PUBLIC
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${APR_INCLUDE_DIRS}
  ${LIVOX_LIDAR_SDK_INCLUDE_DIR}
  3rdparty
  src
)

set(DRIVER_LIBS
  ${LIVOX_LIDAR_SDK_LIBRARY}
  ${Boost_LIBRARY}
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${APR_LIBRARIES}
)

add_executable(${PROJECT_NAME}_node $<TARGET_OBJECTS:${PROJECT_NAME}_objects>)
target_link_libraries(${PROJECT_NAME}_node ${DRIVER_LIBS})

if(CATKIN_ENABLE_TESTING AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
  # Separate executable, never installed. Replace SDK I/O only at test link time.
  add_executable(livox_driver_offline EXCLUDE_FROM_ALL
    test/mock_sdk.cpp $<TARGET_OBJECTS:${PROJECT_NAME}_objects>)
  target_include_directories(livox_driver_offline PRIVATE
    ${catkin_INCLUDE_DIRS} ${LIVOX_LIDAR_SDK_INCLUDE_DIR} 3rdparty src)
  target_link_libraries(livox_driver_offline ${DRIVER_LIBS}
    -Wl,--wrap=LivoxLidarSdkInit -Wl,--wrap=LivoxLidarSdkUninit
    -Wl,--wrap=SetLivoxLidarInfoChangeCallback
    -Wl,--wrap=LivoxLidarAddPointCloudObserver -Wl,--wrap=LivoxLidarRemovePointCloudObserver)
endif()

install(TARGETS ${PROJECT_NAME}_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(DIRECTORY launch_ROS1/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch_ROS1
)
