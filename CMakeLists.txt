cmake_minimum_required(VERSION 3.8)
project(rgbdslam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

#########################################################
### USER CONFIG #########################################
#########################################################
set(USE_SIFT_GPU 1 CACHE BOOL "build with support for siftgpu")
if(${USE_SIFT_GPU})
  message(STATUS "SiftGPU library will be used")
else()
  message(STATUS "SiftGPU library will not be used")
endif()

set(ENV{SIFT_GPU_CUDA_PATH} /usr/local/cuda CACHE PATH "where cuda is installed")

set(USE_GICP_BIN 0)
set(USE_GICP_CODE 0)
set(USE_PCL_ICP 0)
set(USE_GL2PS 0)

IF("${ROS_PARALLEL_JOBS}" EQUAL "")
  set(ROS_PARALLEL_JOBS 1)
endif()

set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)
set(LIBRARY_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/lib)
set(CMAKE_BUILD_TYPE RELEASE)

IF(${USE_GL2PS})
  add_definitions(-DGL2PS)
ENDIF()

set(USE_GICP 0)
IF(${USE_GICP_BIN} OR ${USE_GICP_CODE})
  set(USE_GICP 1)
ENDIF()

#########################################################
# Find dependencies
#########################################################
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(message_filters REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_CURRENT_SOURCE_DIR}/cmake-modules/")

# Generate services
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/RgbdslamRosUi.srv"
  "srv/RgbdslamRosUiB.srv"
  "srv/RgbdslamRosUiF.srv"
  "srv/RgbdslamRosUiS.srv"
  DEPENDENCIES std_msgs
)

# PCL
find_package(PCL 1.10 REQUIRED COMPONENTS common io)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Octomap
find_package(octomap REQUIRED)
include_directories(${OCTOMAP_INCLUDE_DIRS})
link_directories(${OCTOMAP_LIBRARY_DIRS})

# G2O
find_package(G2O REQUIRED)
include_directories(${G2O_INCLUDE_DIR} ${G2O_INCLUDE_DIRS})
link_directories(${G2O_LIBRARY_DIRS})

# X11 and GLEW
find_package(X11 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GLEW REQUIRED glew)

# Qt5
find_package(Qt5 REQUIRED COMPONENTS Widgets OpenGL Concurrent)
add_definitions(-DQT_NO_KEYWORDS)

# OpenMP
find_package(OpenMP)
if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()

include_directories(
  ${CMAKE_CURRENT_BINARY_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/external/gicp/ann_1.1.2/include/ANN
)

# OpenCV
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# Eigen
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})

LINK_DIRECTORIES(${LIBRARY_OUTPUT_PATH})

add_definitions(-DROSCONSOLE_MIN_SEVERITY=ROSCONSOLE_SEVERITY_INFO)

#############################
# SiftGPU
#############################
IF(${USE_SIFT_GPU})
  add_subdirectory(external)
  include_directories(${CMAKE_CURRENT_SOURCE_DIR}/external/SiftGPU/src)
  link_directories(${CMAKE_CURRENT_SOURCE_DIR}/external/SiftGPU/bin)
  add_definitions(-DUSE_SIFT_GPU)
ENDIF()

#############################
# GICP
#############################
IF(${USE_GICP})
  set(gicp_build_path ${CMAKE_SOURCE_DIR}/external/gicp/ann_1.1.2)
  FILE(MAKE_DIRECTORY ${gicp_build_path}/lib/)
  MESSAGE("\n------------------------------------------------------------------\n")
  MESSAGE("Compiling GICP...")
  EXECUTE_PROCESS(
    COMMAND make ${ROS_PARALLEL_JOBS} linux-g++
    WORKING_DIRECTORY ${gicp_build_path}
    RESULT_VARIABLE gicp_return
  )
  MESSAGE("\n------------------------------------------------------------------\n")

  IF(NOT ${gicp_return} EQUAL 0)
    MESSAGE(FATAL_ERROR "GICP cannot be compiled. Returned: ${gicp_return}")
  ENDIF()

  FILE(COPY ${gicp_build_path}/lib/libANN.a DESTINATION ${CMAKE_SOURCE_DIR}/lib/)
ENDIF()

IF(${USE_GICP_BIN})
  add_definitions(-DUSE_ICP_BIN)
ENDIF()

IF(${USE_GICP_CODE})
  add_definitions(-DUSE_ICP_CODE)
ENDIF()

IF(${USE_PCL_ICP})
  add_definitions(-DUSE_PCL_ICP)
ENDIF()

##############################################################################
# Qt MOC
##############################################################################
file(GLOB QT_FORMS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} ui/*.ui)
file(GLOB QT_RESOURCES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} resources/*.qrc)
file(GLOB_RECURSE QT_MOC RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} FOLLOW_SYMLINKS
  include/local/*.hpp src/qtros.h src/openni_listener.h src/qt_gui.h
  src/graph_manager.h src/glviewer.h src/ros_service_ui.h)

qt5_add_resources(QT_RESOURCES_CPP ${QT_RESOURCES})
qt5_wrap_ui(QT_FORMS_HPP ${QT_FORMS})
qt5_wrap_cpp(QT_MOC_HPP ${QT_MOC} OPTIONS -DBOOST_TT_HAS_OPERATOR_HPP_INCLUDED -DBOOST_NO_TEMPLATE_PARTIAL_SPECIALIZATION)

##############################################################################
# Sources
##############################################################################
SET(ADDITIONAL_SOURCES
  src/gicp-fallback.cpp src/main.cpp src/qtros.cpp src/openni_listener.cpp
  src/qt_gui.cpp src/node.cpp src/glviewer.cpp src/parameter_server.cpp
  src/ros_service_ui.cpp src/misc.cpp src/landmark.cpp src/loop_closing.cpp
  src/ColorOctomapServer.cpp src/scoped_timer.cpp src/icp.cpp src/matching_result.cpp
  src/graph_manager.cpp src/graph_mgr_io.cpp src/graph_manager2.cpp src/graph_mgr_odom.cpp
  src/transformation_estimation_euclidean.cpp src/transformation_estimation.cpp src/header.cpp
  src/covariance_estimation.cpp src/feature_adjuster.cpp src/features.cpp
)

IF(${USE_SIFT_GPU})
  SET(ADDITIONAL_SOURCES ${ADDITIONAL_SOURCES} src/sift_gpu_wrapper.cpp)
ENDIF()

include_directories(external/ /usr/include/suitesparse/)

##############################################################################
# Executable
##############################################################################
add_executable(rgbdslam_node
  ${QT_RESOURCES_CPP} ${QT_FORMS_HPP} ${QT_MOC_HPP} ${ADDITIONAL_SOURCES}
)

# Dependencies for generated interfaces
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(rgbdslam_node "${cpp_typesupport_target}")

set(dependencies
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_eigen
  cv_bridge
  image_transport
  pcl_conversions
  pcl_ros
  message_filters
  rosbag2_cpp
)

ament_target_dependencies(rgbdslam_node ${dependencies})

SET(LIBS_LINK
  GL GLU cholmod cxsparse
  Qt5::Widgets Qt5::OpenGL Qt5::Concurrent
  ${G2O_LIBRARIES} ${OPENGL_LIBRARY} ${OpenCV_LIBS}
  ${OCTOMAP_LIBRARIES} ${PCL_LIBRARIES}
)

IF(${USE_SIFT_GPU})
  SET(LIBS_LINK ${LIBS_LINK} siftgpu)
ENDIF()

IF(${USE_GL2PS})
  SET(LIBS_LINK ${LIBS_LINK} -lgl2ps)
ENDIF()

IF(${USE_GICP})
  SET(LIBS_LINK ${LIBS_LINK} gicp ANN gsl gslcblas)
ENDIF()

target_link_libraries(rgbdslam_node
  ${LIBS_LINK} ${X11_LIBRARIES} ${GLEW_LIBRARIES} fmt
)

IF(${USE_GICP})
  add_library(gicp
    external/gicp/bfgs_funcs.cpp external/gicp/gicp.cpp
    external/gicp/optimize.cpp external/gicp/scan.cpp external/gicp/transform.cpp
  )
ENDIF()

##############################################################################
# Install
##############################################################################
install(TARGETS rgbdslam_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.py"
)

ament_package()