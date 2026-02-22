cmake_minimum_required(VERSION 3.10)
project(robot_vision)

set(CMAKE_CXX_STANDARD 14)

# Add Homebrew paths to CMAKE_PREFIX_PATH
list(APPEND CMAKE_PREFIX_PATH "/opt/homebrew" "/usr/local")

# Try to find packages
find_package(OpenCV QUIET)
find_package(realsense2 QUIET)

# Fallback to manual configuration if packages not found
if(NOT OpenCV_FOUND)
    message(STATUS "OpenCV not found via find_package, using manual configuration")
    set(OpenCV_INCLUDE_DIRS "/opt/homebrew/include/opencv4")
    set(OpenCV_LIBS opencv_core opencv_imgproc opencv_imgcodecs opencv_highgui opencv_aruco opencv_calib3d)
    link_directories("/opt/homebrew/lib")
endif()

if(NOT realsense2_FOUND)
    message(STATUS "RealSense not found via find_package, using manual configuration")
    set(realsense2_LIBRARY realsense2)
    link_directories("/opt/homebrew/lib")
endif()

# Include directories
include_directories("/opt/homebrew/include")
include_directories("/opt/homebrew/include/opencv4")
if(OpenCV_INCLUDE_DIRS)
    include_directories(${OpenCV_INCLUDE_DIRS})
endif()

# Create executable
add_executable(robot_vision view.cpp view.h)

# Link libraries
target_link_libraries(robot_vision ${OpenCV_LIBS} ${realsense2_LIBRARY})

# Print configuration info
message(STATUS "OpenCV include dirs: ${OpenCV_INCLUDE_DIRS}")
message(STATUS "OpenCV libraries: ${OpenCV_LIBS}")
message(STATUS "RealSense library: ${realsense2_LIBRARY}")

