# Quick Reference Guide - Robot Vision AprilTag Detection

## 🎯 Ba thông số chính / Three Key Metrics

| Metric | Variable | Unit | Description (Tiếng Việt) |
|--------|----------|------|--------------------------|
| **Distance** | `smooth_tz` | cm | Khoảng cách từ camera đến marker |
| **Lateral Offset** | `smooth_tx` | cm | Độ lệch ngang (+ = phải, - = trái) |
| **Pitch Angle** | `smooth_pitch` | degrees | Góc nghiêng lên/xuống |
| *Surface Angle* | `smooth_surface_angle` | degrees | Góc bề mặt (0° = song song) |

## 📊 On-Screen Display Format

```
Tag 0 | Distance: 85.3 cm          ← Dòng 1: Tag ID + Khoảng cách
Lateral Offset: -5.2 cm            ← Dòng 2: Độ lệch ngang
Pitch Angle: 12.5 deg              ← Dòng 3: Góc nghiêng pitch
Surface Angle: 15.8 deg            ← Dòng 4: Góc bề mặt
```

## 🔢 Value Interpretation / Giải thích giá trị

### Distance (Khoảng cách)
- `50.0 cm` → Marker gần (50cm)
- `100.0 cm` → Marker xa hơn (1m)
- `200.0 cm` → Marker rất xa (2m)

### Lateral Offset (Độ lệch ngang)
- `+10.0 cm` → Marker ở bên **PHẢI** 10cm
- `-10.0 cm` → Marker ở bên **TRÁI** 10cm
- `0.0 cm` → Marker ở **CHÍNH GIỮA**

### Pitch Angle (Góc nghiêng)
- `+20.0°` → Nghiêng **LÊN** 20 độ
- `-20.0°` → Nghiêng **XUỐNG** 20 độ
- `0.0°` → **THẲNG ĐỨNG** (song song)

### Surface Angle (Góc bề mặt)
- `0.0°` → Hoàn toàn **song song** với camera
- `45.0°` → Nghiêng 45 độ
- `90.0°` → **Vuông góc** với camera

## 💻 Code Access / Truy cập trong code

```rust
// Trong vòng lặp chính, sau khi phát hiện marker:

// 1. Lấy translation vector (vị trí)
let raw_tx = tvec[0] * 100.0;  // Lateral Offset (cm)
let raw_ty = tvec[1] * 100.0;  // Vertical Offset (cm)
let raw_tz = tvec[2] * 100.0;  // Distance (cm)

// 2. Chuyển rotation vector sang Euler angles
let (raw_roll, raw_pitch, raw_yaw) = rotation_matrix_to_euler_angles(&r_mat)?;

// 3. Tính surface angle
let v = (raw_roll * PI / 180.0).cos().abs() 
        * (raw_pitch * PI / 180.0).cos().abs();
let raw_surface_angle = v.acos() * 180.0 / PI;

// 4. Áp dụng smoothing
smooth_tx = alpha * raw_tx + (1.0 - alpha) * smooth_tx;
smooth_tz = alpha * raw_tz + (1.0 - alpha) * smooth_tz;
smooth_pitch = alpha * raw_pitch + (1.0 - alpha) * smooth_pitch;
smooth_surface_angle = alpha * raw_surface_angle + (1.0 - alpha) * smooth_surface_angle;

// 5. Sử dụng giá trị smooth
println!("Distance: {:.1} cm", smooth_tz);
println!("Lateral: {:.1} cm", smooth_tx);
println!("Pitch: {:.1}°", smooth_pitch);
```

## 🔧 Customization / Tùy chỉnh

### Thay đổi smoothing factor:
```rust
let alpha = 0.3_f64;  // Giá trị mặc định
// alpha = 0.1  → Mượt hơn, phản ứng chậm hơn
// alpha = 0.5  → Cân bằng
// alpha = 0.9  → Phản ứng nhanh hơn, nhiễu nhiều hơn
```

### Thay đổi kích thước marker:
```rust
let marker_size = 0.08_f32;  // 8 cm (mặc định)
// Nếu marker của bạn khác kích thước, sửa giá trị này
```

### Thay đổi màu hiển thị:
```rust
// Màu cho Distance, Lateral, Pitch (xanh lá cây)
Scalar::new(0.0, 255.0, 0.0, 0.0)  // BGR + Alpha

// Màu cho Surface Angle (vàng)
Scalar::new(255.0, 255.0, 0.0, 0.0)

// Màu khác:
// Đỏ:    Scalar::new(0.0, 0.0, 255.0, 0.0)
// Xanh:  Scalar::new(255.0, 0.0, 0.0, 0.0)
// Trắng: Scalar::new(255.0, 255.0, 255.0, 0.0)
```

## 🎮 Control Flow / Điều khiển robot

### Example: Robot navigation based on metrics
```rust
// Pseudo-code cho điều khiển robot

if smooth_tz > 100.0 {
    // Marker quá xa → Tiến tới
    robot.move_forward(speed = 0.5);
} else if smooth_tz < 50.0 {
    // Marker quá gần → Lùi lại
    robot.move_backward(speed = 0.3);
}

if smooth_tx > 10.0 {
    // Marker ở bên phải → Rẽ phải
    robot.turn_right(angle = 5.0);
} else if smooth_tx < -10.0 {
    // Marker ở bên trái → Rẽ trái
    robot.turn_left(angle = 5.0);
}

if smooth_pitch > 20.0 {
    // Marker nghiêng lên → Hạ camera/gripper
    robot.adjust_height(delta = -5);
} else if smooth_pitch < -20.0 {
    // Marker nghiêng xuống → Nâng camera/gripper
    robot.adjust_height(delta = +5);
}
```

## 📝 Console Output Format

```
Tag 0: Dist=85.3cm, Lateral=-5.2cm, Pitch=12.5°, Surface=15.8°
Tag 1: Dist=120.0cm, Lateral=15.0cm, Pitch=-8.0°, Surface=22.3°
```

## 🐛 Troubleshooting / Xử lý lỗi

### Giá trị nhảy/jitter quá nhiều:
- Giảm `alpha` (ví dụ: 0.2 hoặc 0.1)
- Tăng khoảng cách marker với camera
- Cải thiện ánh sáng

### Marker không được phát hiện:
- Kiểm tra marker có đúng dictionary (AprilTag 36h11)
- Tăng kích thước marker
- Cải thiện ánh sáng và độ tương phản
- Giảm khoảng cách với camera

### Giá trị không chính xác:
- Kiểm tra camera calibration
- Xác nhận `marker_size` đúng với kích thước thực tế
- Đảm bảo camera không bị che khuất

## 📖 Related Files

- `src/main.rs` - Main implementation
- `view.cpp` - C++ equivalent (for reference)
- `METRICS_EXPLAINED.md` - Detailed explanation
- `AGENTS.md` - Project documentation

## 🔗 Key Functions

| Function | Purpose |
|----------|---------|
| `rotation_matrix_to_euler_angles()` | Convert rotation matrix → (roll, pitch, yaw) |
| `aruco::detect_markers()` | Detect AprilTag markers |
| `aruco::estimate_pose_single_markers()` | Calculate 6DOF pose |
| `calib3d::rodrigues()` | Convert rotation vector → matrix |
| `imgproc::put_text()` | Display text on image |

## ⌨️ Keyboard Controls

| Key | Action |
|-----|--------|
| ESC | Exit program |

## 🎯 Usage Example

```bash
# Terminal 1: Build and run
cd /home/armadmin/robot_vision
cargo run --release

# Output appears on screen and console
# Move AprilTag marker to see values change
# Press ESC to exit
```

