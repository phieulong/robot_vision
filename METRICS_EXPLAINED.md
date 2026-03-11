# AprilTag Metrics Explanation / Giải thích các thông số AprilTag

## Visual Representation / Hình ảnh minh họa

```
                     Camera / Máy ảnh
                          |
                         / \
                        /   \
                       /_____\
                          |
                          | Z-axis (Distance)
                          | DISTANCE = tz (cm)
                          |
                          v
            <-------------+------------->  X-axis
         (Left/Trái)  Center/Tâm  (Right/Phải)
                          |
                    LATERAL OFFSET = tx (cm)
                          |
                          |
                     [AprilTag]
                     /         \
                    /           \
          PITCH ANGLE (Lateral Angle)
          = Góc nghiêng lên/xuống
```

## 1. DISTANCE (Khoảng cách) - `smooth_tz`

**Mô tả**: Khoảng cách thẳng từ camera đến marker theo trục Z (độ sâu/depth)

**Công thức**: 
```rust
raw_tz = tvec[2] * 100.0  // Chuyển từ meters sang centimeters
```

**Ví dụ**:
- `85.3 cm` = Marker cách camera 85.3 cm
- `120.0 cm` = Marker cách camera 1.2 mét

**Ứng dụng**: Đo khoảng cách để điều khiển robot tiến/lùi

---

## 2. CENTER LATERAL OFFSET (Độ lệch ngang) - `smooth_tx`

**Mô tả**: Độ lệch ngang của marker so với trục trung tâm camera (trục X)

**Công thức**: 
```rust
raw_tx = tvec[0] * 100.0
```

**Ý nghĩa dấu**:
- `+10.5 cm` = Marker ở bên **PHẢI** trung tâm camera 10.5 cm
- `-10.5 cm` = Marker ở bên **TRÁI** trung tâm camera 10.5 cm
- `0.0 cm` = Marker ở **CHÍNH GIỮA** camera (trên trục Z)

**Ứng dụng**: Điều khiển robot rẽ trái/phải để căn chỉnh

**Minh họa**:
```
    Camera View
    ___________
   |           |
   |     +     |  <- Crosshair (center)
   |   [Tag]  |  <- Tag bên PHẢI (+tx)
   |___________|

    Camera View
    ___________
   |           |
   | [Tag] +   |  <- Tag bên TRÁI (-tx)
   |           |
   |___________|
```

---

## 3. LATERAL ANGLE / PITCH (Góc nghiêng Pitch) - `smooth_pitch`

**Mô tả**: Góc xoay của marker quanh trục Y (nghiêng lên/xuống)

**Công thức**: 
```rust
// Từ rotation matrix -> Euler angles
let (roll, pitch, yaw) = rotation_matrix_to_euler_angles(R)
// pitch = góc xoay quanh trục Y
```

**Ý nghĩa**:
- `0°` = Marker **song song** với camera (thẳng đứng)
- `+15°` = Marker nghiêng **LÊN** (top edge xa hơn)
- `-15°` = Marker nghiêng **XUỐNG** (bottom edge xa hơn)

**Ứng dụng**: Phát hiện góc nghiêng để điều chỉnh tư thế robot

**Minh họa Side View**:
```
Camera          Marker at 0° (parallel)
   |              |-------|
   |              |   0   |
   |              |-------|
   
Camera          Marker at +15° (tilted up)
   |             /-------/
   |            /   15° /
   |           /-------/
   
Camera          Marker at -15° (tilted down)
   |           \-------\
   |            \  -15°\
   |             \-------\
```

---

## 4. SURFACE ANGLE (Góc bề mặt) - `smooth_surface_angle` [Bonus]

**Mô tả**: Góc tổng hợp giữa mặt phẳng marker và mặt phẳng camera

**Công thức**:
```rust
v = |cos(roll) * cos(pitch)|
surface_angle = acos(v) * 180/π
```

**Ý nghĩa**:
- `0°` = Marker hoàn toàn **song song** với camera
- `45°` = Marker nghiêng 45 độ
- `90°` = Marker **vuông góc** với camera (nhìn từ cạnh)

**Ứng dụng**: Phát hiện khi marker bị xoay quá nhiều (không nhìn thẳng)

---

## Smoothing / Làm mượt

Tất cả giá trị đều được làm mượt với **exponential smoothing**:

```rust
alpha = 0.3

if first_detection {
    smooth_value = raw_value
} else {
    smooth_value = alpha * raw_value + (1.0 - alpha) * smooth_value
}
```

**Lợi ích**:
- Giảm nhiễu/jitter
- Hiển thị ổn định hơn
- Dễ đọc và theo dõi

---

## Ứng dụng thực tế

### Robot tự động điều hướng:
1. **DISTANCE** → Điều khiển tốc độ (càng gần càng chậm)
2. **LATERAL OFFSET** → Điều khiển rẽ trái/phải
3. **PITCH ANGLE** → Điều chỉnh độ cao camera/gripper

### Quality control:
- Kiểm tra vị trí sản phẩm trên băng chuyền
- Phát hiện sản phẩm lệch vị trí

### AR/VR:
- Tracking vị trí và hướng của marker
- Tính toán 6DOF pose

---

## Code Flow / Luồng xử lý

```
1. Capture frame from RealSense
   ↓
2. Detect AprilTag markers
   ↓
3. Estimate pose (rvec, tvec)
   ↓
4. Calculate raw values:
   - raw_tx = tvec[0] * 100
   - raw_ty = tvec[1] * 100
   - raw_tz = tvec[2] * 100
   - (roll, pitch, yaw) = euler_from_rodrigues(rvec)
   ↓
5. Apply smoothing
   ↓
6. Display on screen + console
```

---

## Testing / Kiểm tra

Để test các thông số:

1. **Distance**: Di chuyển marker gần/xa camera
   - Giá trị `tz` phải tăng/giảm tương ứng

2. **Lateral Offset**: Di chuyển marker sang trái/phải
   - Giá trị `tx` âm (trái) / dương (phải)

3. **Pitch Angle**: Nghiêng marker lên/xuống
   - Giá trị `pitch` âm (xuống) / dương (lên)

4. **Surface Angle**: Xoay marker
   - Giá trị tăng khi marker không còn song song với camera

