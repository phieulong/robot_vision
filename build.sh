#!/bin/bash

echo "🚀 Building RealSense Camera Viewer..."
echo "======================================="

# Change to project directory
# shellcheck disable=SC2164
cd "$(dirname "$0")"

# Clean previous build
echo "🧹 Cleaning previous build..."
rm -rf build cmake-build-debug
mkdir -p build

# Method 1: Try CMake build
echo "🔨 Attempting CMake build..."
# shellcheck disable=SC2164
cd build
if cmake .. && make; then
    echo "✅ CMake build successful!"
    echo ""
    echo "🎥 To run the program:"
    echo "   cd build && ./robot_vision"
    echo ""
    echo "📋 Controls:"
    echo "   - ESC key to exit"
    echo "   - Green crosshair shows distance measurement point"
    echo "   - Distance displayed on screen and in terminal"
    echo ""
    exit 0
fi

echo "⚠️  CMake build failed, trying manual compilation..."
# shellcheck disable=SC2103
cd ..

# Method 2: Manual compilation
echo "🔧 Manual compilation with g++..."

# Try different library combinations
OPENCV_LIBS="-lopencv_core -lopencv_imgproc -lopencv_highgui -lopencv_imgcodecs"
REALSENSE_LIBS="-lrealsense2"

# Compilation command
g++ -std=c++14 \
    -I/opt/homebrew/include \
    -I/opt/homebrew/include/opencv4 \
    -L/opt/homebrew/lib \
    view.cpp \
    "${OPENCV_LIBS}" ${REALSENSE_LIBS} \
    -o robot_vision

if [ $? -eq 0 ]; then
    echo "✅ Manual compilation successful!"
    echo ""
    echo "🎥 To run the program:"
    echo "   ./robot_vision"
    echo ""
    echo "📋 Controls:"
    echo "   - ESC key to exit"
    echo "   - Green crosshair shows distance measurement point"
    echo "   - Distance displayed on screen and in terminal"
    echo ""
else
    echo "❌ Compilation failed!"
    echo ""
    echo "🔍 Troubleshooting steps:"
    echo "1. Check if libraries are installed:"
    echo "   ls /opt/homebrew/include/librealsense2/"
    echo "   ls /opt/homebrew/include/opencv4/"
    echo ""
    echo "2. Check if libraries are linked:"
    echo "   ls /opt/homebrew/lib/lib*realsense*"
    echo "   ls /opt/homebrew/lib/lib*opencv*"
    echo ""
    echo "3. If libraries are missing, reinstall:"
    echo "   brew reinstall librealsense"
    echo "   brew reinstall opencv"
fi
