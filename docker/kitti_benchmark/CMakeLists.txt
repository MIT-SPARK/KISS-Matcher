cmake_minimum_required(VERSION 3.16)
project(kiss_matcher_kitti_benchmark CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(EXAMPLES_DIR "" CACHE PATH "cpp/examples folder of KISS-Matcher")
set(PATCHWORK_DIR "" CACHE PATH "clone of LimHyungTae/patchwork")

find_package(OpenMP REQUIRED)
find_package(TBB REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io features filters kdtree search registration)
find_package(teaserpp REQUIRED)
find_package(robin REQUIRED)
find_package(kiss_matcher REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)

add_executable(kitti_benchmark kitti_benchmark.cpp ${EXAMPLES_DIR}/src/fpfh.cc ${EXAMPLES_DIR}/src/matcher.cc)
target_include_directories(kitti_benchmark PRIVATE
  ${EXAMPLES_DIR}/include ${PATCHWORK_DIR}/include ${PCL_INCLUDE_DIRS})
target_link_libraries(kitti_benchmark
  kiss_matcher::kiss_matcher_core robin::robin teaserpp::teaser_registration
  ${PCL_LIBRARIES} TBB::tbb OpenMP::OpenMP_CXX rclcpp::rclcpp)
target_include_directories(kitti_benchmark PRIVATE ${geometry_msgs_INCLUDE_DIRS} ${pcl_conversions_INCLUDE_DIRS})
install(TARGETS kitti_benchmark DESTINATION bin)
