cmake_minimum_required(VERSION 3.0.2)
project(automine_3d_bbs)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  pcl_ros
  pcl_conversions
)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration)
find_package(Boost REQUIRED COMPONENTS filesystem system)
find_package(OpenMP)

catkin_package(
  LIBRARIES automine_3d_bbs_cpu
  CATKIN_DEPENDS roscpp pcl_ros pcl_conversions
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/../3d_bbs/bbs3d/include
)

add_definitions(${PCL_DEFINITIONS})

if(OpenMP_CXX_FOUND)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

add_library(automine_3d_bbs_cpu
  ../3d_bbs/bbs3d/src/cpu_bbs3d/bbs3d.cpp
  ../3d_bbs/bbs3d/src/cpu_bbs3d/voxelmaps.cpp
  ../3d_bbs/bbs3d/src/cpu_bbs3d/voxelmaps_io.cpp
)

target_link_libraries(automine_3d_bbs_cpu
  ${Boost_LIBRARIES}
)

add_executable(bbs3d_cpu_offline
  src/bbs3d_cpu_offline.cpp
)

target_link_libraries(bbs3d_cpu_offline
  automine_3d_bbs_cpu
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${Boost_LIBRARIES}
)

install(TARGETS automine_3d_bbs_cpu bbs3d_cpu_offline
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

catkin_install_python(PROGRAMS
  scripts/export_source_scan_from_bag.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES README.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
