cmake_minimum_required(VERSION 3.10)
project(star_slam)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS roscpp nav_msgs sensor_msgs std_msgs std_srvs geometry_msgs tf2_msgs tf2_ros
             message_filters pcl_conversions topic_tools)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree registration)
find_package(GTSAM REQUIRED)

# BALM2 is used as a header library (src/benchmark/bavoxel.hpp, include/tools.hpp), unmodified.
set(BALM_DIR "/opt/upstream/BALM" CACHE PATH "checkout of hku-mars/BALM")
if(NOT EXISTS "${BALM_DIR}/src/benchmark/bavoxel.hpp")
  message(FATAL_ERROR "BALM not found at ${BALM_DIR}")
endif()

catkin_package()

include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR} ${PCL_INCLUDE_DIRS})

# The only translation unit that includes the BALM headers: they define non-inline globals.
add_library(star_slam_local_ba STATIC src/local_ba_balm.cpp)
target_include_directories(star_slam_local_ba PRIVATE ${BALM_DIR}/include ${BALM_DIR}/src/benchmark)
target_compile_options(star_slam_local_ba PRIVATE -w)
target_link_libraries(star_slam_local_ba ${catkin_LIBRARIES} ${PCL_LIBRARIES} pthread)

add_library(star_slam_backend STATIC src/backend.cpp src/pose_graph.cpp src/loop_closer.cpp src/map_io.cpp src/match_check.cpp src/bbs.cpp
            src/localizer.cpp)
target_link_libraries(star_slam_backend star_slam_local_ba ${catkin_LIBRARIES} ${PCL_LIBRARIES} gtsam pthread)

add_executable(star_slam_node src/star_slam_node.cpp)
target_link_libraries(star_slam_node star_slam_backend)

# The interface of the two modes (launch/star_slam.launch). Uses neither BALM nor the back end.
add_executable(star_slam_interface src/star_slam_interface.cpp)
target_link_libraries(star_slam_interface ${catkin_LIBRARIES})

# Synthetic-data checks of the back-end modules; run when the image is built.
add_executable(star_slam_selftest test/selftest.cpp)
target_link_libraries(star_slam_selftest star_slam_backend)

# Offline trials of the localizer on recorded runs (docs/map_localization.md, section 10.6).
add_executable(star_slam_loc_eval test/loc_eval.cpp)
target_link_libraries(star_slam_loc_eval star_slam_backend)
add_executable(star_slam_degeneracy_eval test/degeneracy_eval.cpp)
target_link_libraries(star_slam_degeneracy_eval star_slam_backend)

install(TARGETS star_slam_node star_slam_interface star_slam_selftest star_slam_loc_eval
        star_slam_degeneracy_eval
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
# The launch file with an exit code that tells a crash from a stop.
catkin_install_python(PROGRAMS scripts/star_slam_launch DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
