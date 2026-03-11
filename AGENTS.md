# AI Agent Guidelines for robot_vision

## Project Overview
This is a **dual-language robot vision system** for Intel RealSense cameras with AprilTag/ArUco marker detection. The project maintains parallel implementations in **C++ (view.cpp)** and **Rust (src/main.rs)** that provide identical functionality - both read RealSense camera streams, detect AprilTag 36h11 markers, estimate 6DOF pose, and display real-time annotated video with distance measurements.

## Architecture & Critical Knowledge

### Dual Implementation Strategy
- **C++ implementation** (`view.cpp`): Primary/production implementation using librealsense2 + OpenCV
- **Rust implementation** (`src/main.rs`): Parallel port using realsense-rust + opencv-rust bindings
- Both implementations are **feature-complete and maintained in sync** - changes to one should be reflected in the other
- The C++ version is built via CMake; Rust via Cargo (separate build systems)

### Key Components
1. **RealSense Pipeline**: Streams 640x480 @ 30fps for both Color (BGR8) and Depth (Z16)
2. **AprilTag Detection**: Uses DICT_APRILTAG_36h11 dictionary with custom detector parameters optimized for marker detection (see parameters below)
3. **Pose Estimation**: Calculates 6DOF pose (tx, ty, tz, roll, pitch, yaw) from detected markers with 8cm marker size assumption
4. **Exponential Smoothing**: Alpha=0.3 smoothing filter applied to all pose values to reduce jitter

### Critical Detector Parameters
```cpp
adaptiveThreshWinSizeMin = 3
adaptiveThreshWinSizeMax = 53
adaptiveThreshWinSizeStep = 4
minMarkerPerimeterRate = 0.01
maxMarkerPerimeterRate = 8.0
polygonalApproxAccuracyRate = 0.08
```
These parameters are **tuned for the specific use case** - do not modify without testing both implementations.

## Build & Development Workflow

### Building C++ (Primary)
```bash
./build.sh
```
This script tries CMake first, falls back to manual g++ compilation. It handles both build methods automatically with library path configuration for Homebrew installations (`/opt/homebrew`).

### Building Rust
```bash
cargo build --release
cargo run
```

### Running
- **C++**: `./build/robot_vision` or `./robot_vision` (depending on build method)
- **Rust**: `cargo run --release`
- **Controls**: ESC to exit, green crosshair shows center measurement point

### Dependencies
- **C++**: librealsense2, opencv (core, imgproc, highgui, imgcodecs, aruco, calib3d)
- **Rust**: opencv = 0.92 (features: clang-runtime), realsense-rust = 1.3.0, anyhow = 1.0
- Both expect libraries in `/opt/homebrew` (macOS) or `/usr/local`

## Project-Specific Conventions

### Coordinate System
- **Translation**: Output in centimeters (multiply raw meters by 100)
- **Rotation**: Euler angles in degrees (convert from radians: `* 180.0 / PI`)
- **Surface Angle**: Calculated as `acos(|cos(roll)*cos(pitch)|) * 180/PI` - represents deviation from camera-parallel orientation

### Smoothing Pattern
Both implementations use identical exponential smoothing:
```rust
if first_detection {
    smooth_value = raw_value;
} else {
    smooth_value = alpha * raw_value + (1.0 - alpha) * smooth_value;
}
```
Applied to: tx, ty, tz, roll, pitch, yaw, surface_angle (alpha = 0.3)

### Display Pattern
- Two windows: "RealSense Color" (annotated RGB), "RealSense Depth" (JET colormap)
- Depth normalization: Scale by 255.0/4000.0 for visualization (assumes 4m max range)
- Text overlay format: `"Tag {id} Dist {tz:.1f} cm"` at position (10, 40)
- White crosshair at image center (±30px cross)

### Error Handling
- **C++**: try-catch blocks for rs2::error and std::exception
- **Rust**: anyhow::Result<()> with ? operator throughout
- Frame timeout: 1000ms wait with graceful degradation (continue loop on timeout)

## Adding New Features

When adding features, update **both C++ and Rust implementations**:
1. Match function signatures and logic flow
2. Use equivalent library calls (e.g., `cv::aruco::detectMarkers` ↔ `aruco::detect_markers`)
3. Maintain identical parameter values (marker_size, alpha, detector params)
4. Keep display output consistent (text format, colors, positions)

## Key Files
- `view.cpp` - C++ main implementation (286 lines)
- `src/main.rs` - Rust main implementation (309 lines)
- `build.sh` - Build automation with fallback strategy
- `CMakeLists.txt` - C++ build configuration with Homebrew paths
- `Cargo.toml` - Rust dependencies with specific versions
- `view.h` - Currently a stub (unused, legacy header)

## Testing
No automated tests exist. Manual testing workflow:
1. Build both implementations
2. Run with RealSense camera connected
3. Present AprilTag 36h11 marker (8cm)
4. Verify: detection overlay, pose estimation, smooth distance display
5. Test ESC key exit

## Common Issues
- **Library paths**: Hardcoded to `/opt/homebrew` - modify CMakeLists.txt and build.sh for other environments
- **OpenCV version**: Requires OpenCV 4.x with aruco module (4.6+ tested)
- **Camera permissions**: RealSense requires USB access permissions
- **Rust clang-runtime**: Required for opencv-rust bindings on some platforms

