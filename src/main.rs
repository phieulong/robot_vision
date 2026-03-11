use anyhow::Result;
use opencv::{
    core::{self, Mat, Point, Scalar, Vector, CV_8UC1},
    highgui,
    imgproc,
    prelude::*,
    aruco,
    calib3d,
};
use realsense_rust::{
    config::Config,
    context::Context,
    kind::{Rs2Format, Rs2StreamKind},
    pipeline::InactivePipeline,
};
use std::f64::consts::PI;

/// Chuyển đổi rotation matrix sang Euler angles
fn rotation_matrix_to_euler_angles(r: &Mat) -> Result<(f64, f64, f64)> {
    let r00 = *r.at_2d::<f64>(0, 0)?;
    let r10 = *r.at_2d::<f64>(1, 0)?;
    let r20 = *r.at_2d::<f64>(2, 0)?;
    let r21 = *r.at_2d::<f64>(2, 1)?;
    let r22 = *r.at_2d::<f64>(2, 2)?;
    let r11 = *r.at_2d::<f64>(1, 1)?;
    let r12 = *r.at_2d::<f64>(1, 2)?;

    let sy = (r00 * r00 + r10 * r10).sqrt();
    let singular = sy < 1e-6;

    let (x, y, z) = if !singular {
        let x = r21.atan2(r22);
        let y = (-r20).atan2(sy);
        let z = r10.atan2(r00);
        (x, y, z)
    } else {
        let x = (-r12).atan2(r11);
        let y = (-r20).atan2(sy);
        let z = 0.0;
        (x, y, z)
    };

    Ok((x * 180.0 / PI, y * 180.0 / PI, z * 180.0 / PI))
}

fn main() -> Result<()> {
    // =====================================================================
    // CHƯƠNG TRÌNH APRILTAG CHO ỨNG DỤNG DOCKING (NEO ĐẬU/GHÉP NỐI)
    // =====================================================================
    //
    // Chương trình này đọc dữ liệu từ camera Intel RealSense, phát hiện
    // AprilTag markers (36h11), và tính toán 3 thông số QUAN TRỌNG cho DOCKING:
    //
    // 1. DISTANCE (Khoảng cách):
    //    - Khoảng cách từ camera đến marker (theo trục Z)
    //    - Dùng để: Robot TIẾN/LÙI đến vị trí đúng
    //    - Đơn vị: centimeters (cm)
    //    - Biến: smooth_tz
    //
    // 2. LATERAL OFFSET (Độ lệch ngang):
    //    - Độ lệch ngang của marker so với tâm camera (theo trục X)
    //    - Dùng để: Robot RẼ TRÁI/PHẢI để căn chỉnh
    //    - Giá trị dương (+): marker ở bên PHẢI → rẽ phải
    //    - Giá trị âm (-): marker ở bên TRÁI → rẽ trái
    //    - Đơn vị: millimeters (mm) - độ chính xác cao cho docking
    //    - YÊU CẦU: ±2mm để docking thành công
    //    - Biến: smooth_tx
    //
    // 3. PITCH ANGLE (Góc surface - nghiêng bề mặt):
    //    - Góc xoay của marker quanh trục Y (nghiêng lên/xuống)
    //    - Dùng để: Robot ĐIỀU CHỈNH GÓC để bề mặt song song khi ghép nối
    //    - Giá trị dương (+): marker nghiêng LÊN (phần trên xa hơn)
    //    - Giá trị âm (-): marker nghiêng XUỐNG (phần dưới xa hơn)
    //    - 0° = marker hoàn toàn SONG SONG với camera (lý tưởng cho docking)
    //    - YÊU CẦU: ±3° để docking thành công
    //    - Đơn vị: degrees (độ)
    //    - Biến: smooth_pitch
    //
    // Tất cả các giá trị được làm mượt (smoothing) với alpha = 0.3
    // để giảm nhiễu và tạo hiển thị ổn định hơn.
    // =====================================================================

    println!("Initializing RealSense...");

    // Khởi tạo RealSense
    let context = Context::new()?;
    let pipeline = InactivePipeline::try_from(&context)?;
    let mut config = Config::new();

    // Cấu hình stream
    config
        .enable_stream(Rs2StreamKind::Color, Some(0), 640, 480, Rs2Format::Bgr8, 30)?
        .enable_stream(Rs2StreamKind::Depth, Some(0), 640, 480, Rs2Format::Z16, 30)?;

    let mut pipeline = pipeline.start(Some(config))?;

    // Lấy thông tin camera
    let profile = pipeline.profile();
    let color_stream = profile
        .streams()
        .into_iter()
        .find(|s| s.kind() == Rs2StreamKind::Color)
        .expect("No color stream");

    let intrinsics = color_stream.intrinsics()?;

    // Tạo camera matrix
    let camera_matrix = Mat::from_slice_2d(&[
        [intrinsics.fx() as f64, 0.0, intrinsics.ppx() as f64],
        [0.0, intrinsics.fy() as f64, intrinsics.ppy() as f64],
        [0.0, 0.0, 1.0],
    ])?;

    // Tạo distortion coefficients
    let dist_coeffs = Mat::from_slice(&intrinsics.0.coeffs[0..5])?;

    println!("Camera matrix:\n{:?}", camera_matrix);

    // Tạo ArUco dictionary (AprilTag 36h11)
    let dictionary = aruco::get_predefined_dictionary(
        aruco::PREDEFINED_DICTIONARY_NAME::DICT_APRILTAG_36h11
    )?;

    let mut detector_params = aruco::DetectorParameters::create()?;
    detector_params.set_adaptive_thresh_win_size_min(3);
    detector_params.set_adaptive_thresh_win_size_max(53);
    detector_params.set_adaptive_thresh_win_size_step(4);
    detector_params.set_min_marker_perimeter_rate(0.01);
    detector_params.set_max_marker_perimeter_rate(8.0);
    detector_params.set_polygonal_approx_accuracy_rate(0.08);

    let marker_size = 0.08_f32; // 8 cm

    // Tạo cửa sổ hiển thị
    highgui::named_window("RealSense Color", highgui::WINDOW_AUTOSIZE)?;
    highgui::named_window("RealSense Depth", highgui::WINDOW_AUTOSIZE)?;

    // Smoothing parameters cho DOCKING
    let alpha = 0.3_f64;
    let mut smooth_tx = 0.0;      // Lateral Offset
    let mut smooth_tz = 0.0;      // Distance
    let mut smooth_pitch = 0.0;   // Pitch angle (góc surface)
    let mut first_detection = true;

    println!("Starting main loop...");

    loop {
        // Chờ frames
        let frames = match pipeline.wait(Some(std::time::Duration::from_millis(1000))) {
            Ok(frames) => frames,
            Err(_) => {
                if highgui::wait_key(10)? == 27 {
                    break;
                }
                continue;
            }
        };

        // Lấy color và depth frames
        let frames_vec = frames.frames_of_type::<realsense_rust::frame::ColorFrame>();
        let color_frame = frames_vec.first().expect("No color frame");

        let depth_frames_vec = frames.frames_of_type::<realsense_rust::frame::DepthFrame>();
        let depth_frame = depth_frames_vec.first().expect("No depth frame");

        let w = color_frame.width() as i32;
        let h = color_frame.height() as i32;

        // Chuyển đổi sang Mat
        let color_slice = unsafe {
            let color_data = color_frame.get_data();
            std::slice::from_raw_parts(
                color_data as *const _ as *const u8,
                (w * h * 3) as usize,
            )
        };
        let mut color_mat = Mat::from_slice(color_slice)?
            .reshape(3, h)?
            .try_clone()?;

        let depth_slice = unsafe {
            let depth_data = depth_frame.get_data();
            std::slice::from_raw_parts(
                depth_data as *const _ as *const u16,
                (depth_frame.width() * depth_frame.height()) as usize,
            )
        };
        let depth_mat = Mat::from_slice(depth_slice)?
            .reshape(1, depth_frame.height() as i32)?
            .try_clone()?;

        // Detect ArUco markers
        let mut marker_corners = Vector::<Vector<core::Point2f>>::new();
        let mut marker_ids = Vector::<i32>::new();
        let mut rejected = Vector::<Vector<core::Point2f>>::new();

        aruco::detect_markers(
            &color_mat,
            &dictionary,
            &mut marker_corners,
            &mut marker_ids,
            &detector_params,
            &mut rejected,
        )?;

        // Vẽ crosshair ở trung tâm
        let ccx = w / 2;
        let ccy = h / 2;
        imgproc::line(
            &mut color_mat,
            Point::new(ccx - 30, ccy),
            Point::new(ccx + 30, ccy),
            Scalar::new(255.0, 255.0, 255.0, 0.0),
            1,
            imgproc::LINE_8,
            0,
        )?;
        imgproc::line(
            &mut color_mat,
            Point::new(ccx, ccy - 30),
            Point::new(ccx, ccy + 30),
            Scalar::new(255.0, 255.0, 255.0, 0.0),
            1,
            imgproc::LINE_8,
            0,
        )?;

        // Nếu phát hiện markers
        if !marker_ids.is_empty() {
            // Vẽ markers đã phát hiện
            aruco::draw_detected_markers(
                &mut color_mat,
                &marker_corners,
                &marker_ids,
                Scalar::new(0.0, 255.0, 0.0, 0.0),
            )?;

            // Ước tính pose
            let mut rvecs = Vector::<core::Vec3d>::new();
            let mut tvecs = Vector::<core::Vec3d>::new();
            let mut obj_points = core::no_array();
            let params = core::Ptr::<aruco::EstimateParameters>::new(aruco::EstimateParameters::default()?);

            aruco::estimate_pose_single_markers(
                &marker_corners,
                marker_size,
                &camera_matrix,
                &dist_coeffs,
                &mut rvecs,
                &mut tvecs,
                &mut obj_points,
                params,
            )?;

            // Xử lý từng marker
            for i in 0..marker_ids.len() {
                let rvec = rvecs.get(i)?;
                let tvec = tvecs.get(i)?;

                // Vẽ trục tọa độ
                calib3d::draw_frame_axes(
                    &mut color_mat,
                    &camera_matrix,
                    &dist_coeffs,
                    &rvec,
                    &tvec,
                    marker_size * 0.5,
                    2,
                )?;

                // ===== CHUYỂN ĐỔI VỊ TRÍ =====
                // raw_tx: độ lệch NGANG so với trung tâm camera (Lateral Offset)
                //   - Đơn vị: MILLIMETERS (mm) cho độ chính xác cao
                //   - Giá trị dương: marker ở bên PHẢI camera
                //   - Giá trị âm: marker ở bên TRÁI camera
                let raw_tx = tvec[0] * 1000.0;  // Chuyển sang mm

                // _raw_ty: độ lệch DỌC (không dùng cho docking)
                let _raw_ty = tvec[1] * 1000.0;

                // raw_tz: KHOẢNG CÁCH từ camera đến marker (Distance/Depth)
                //   - Đơn vị: CENTIMETERS (cm)
                let raw_tz = tvec[2] * 100.0;

                // ===== CHUYỂN ĐỔI ROTATION VECTOR SANG EULER ANGLES =====
                let mut r_mat = Mat::default();
                let mut jacobian = core::no_array();
                calib3d::rodrigues(&rvec, &mut r_mat, &mut jacobian)?;

                let (_raw_roll, raw_pitch, _raw_yaw) = rotation_matrix_to_euler_angles(&r_mat)?;
                // _raw_roll: xoay quanh trục X (nghiêng trái/phải) - không dùng cho docking
                // raw_pitch: xoay quanh trục Y (nghiêng lên/xuống) - QUAN TRỌNG cho DOCKING!
                //   - ĐÂY LÀ GÓC SURFACE (góc bề mặt)
                //   - 0° = marker song song với camera (lý tưởng)
                //   - (+) = nghiêng lên (phần trên xa hơn)
                //   - (-) = nghiêng xuống (phần dưới xa hơn)
                // _raw_yaw: góc xoay tròn (không dùng cho docking)

                // ===== SMOOTHING cho 3 THÔNG SỐ DOCKING =====
                if first_detection {
                    smooth_tx = raw_tx;
                    smooth_tz = raw_tz;
                    smooth_pitch = raw_pitch;
                    first_detection = false;
                } else {
                    smooth_tx = alpha * raw_tx + (1.0 - alpha) * smooth_tx;
                    smooth_tz = alpha * raw_tz + (1.0 - alpha) * smooth_tz;
                    smooth_pitch = alpha * raw_pitch + (1.0 - alpha) * smooth_pitch;
                }

                // ===== HIỂN THỊ 3 THÔNG SỐ DOCKING =====
                let tag_id = marker_ids.get(i)?;

                // Kiểm tra trạng thái docking
                let lateral_ok = smooth_tx.abs() <= 2.0;     // ±2mm
                let pitch_ok = smooth_pitch.abs() <= 3.0;    // ±3° (góc surface)
                let docking_ready = lateral_ok && pitch_ok;

                // Màu hiển thị theo trạng thái
                let status_color = if docking_ready {
                    Scalar::new(0.0, 255.0, 0.0, 0.0)  // Xanh lá = READY
                } else {
                    Scalar::new(0.0, 165.0, 255.0, 0.0)  // Cam = ADJUSTING
                };

                // Dòng 1: Tag ID và Distance (khoảng cách)
                let text1 = format!("Tag {} | Distance: {:.1} cm", tag_id, smooth_tz);
                imgproc::put_text(
                    &mut color_mat,
                    &text1,
                    Point::new(10, 30),
                    imgproc::FONT_HERSHEY_SIMPLEX,
                    0.7,
                    Scalar::new(255.0, 255.0, 255.0, 0.0),  // Trắng
                    2,
                    imgproc::LINE_8,
                    false,
                )?;

                // Dòng 2: Lateral Offset (độ lệch ngang) - ĐỘ CHÍNH XÁC CAO
                let lateral_status = if lateral_ok { "OK" } else { "" };
                let text2 = format!("Lateral: {:.2} mm {}", smooth_tx, lateral_status);
                imgproc::put_text(
                    &mut color_mat,
                    &text2,
                    Point::new(10, 60),
                    imgproc::FONT_HERSHEY_SIMPLEX,
                    0.7,
                    if lateral_ok {
                        Scalar::new(0.0, 255.0, 0.0, 0.0)  // Xanh = OK
                    } else {
                        Scalar::new(0.0, 165.0, 255.0, 0.0)  // Cam = Cần điều chỉnh
                    },
                    2,
                    imgproc::LINE_8,
                    false,
                )?;

                // Dòng 3: Pitch Angle (góc surface) - ĐỘ CHÍNH XÁC CAO
                let pitch_status = if pitch_ok { "OK" } else { "" };
                let text3 = format!("Pitch (Surface): {:.2} deg {}", smooth_pitch, pitch_status);
                imgproc::put_text(
                    &mut color_mat,
                    &text3,
                    Point::new(10, 90),
                    imgproc::FONT_HERSHEY_SIMPLEX,
                    0.7,
                    if pitch_ok {
                        Scalar::new(0.0, 255.0, 0.0, 0.0)  // Xanh = OK
                    } else {
                        Scalar::new(0.0, 165.0, 255.0, 0.0)  // Cam = Cần điều chỉnh
                    },
                    2,
                    imgproc::LINE_8,
                    false,
                )?;

                // Dòng 4: Trạng thái DOCKING
                let status_text = if docking_ready {
                    "STATUS: READY TO DOCK"
                } else {
                    "STATUS: ADJUSTING..."
                };
                imgproc::put_text(
                    &mut color_mat,
                    status_text,
                    Point::new(10, 120),
                    imgproc::FONT_HERSHEY_SIMPLEX,
                    0.8,
                    status_color,
                    2,
                    imgproc::LINE_8,
                    false,
                )?;

                // In ra console với độ chính xác cao
                println!(
                    "Tag {}: Dist={:.1}cm, Lateral={:.2}mm {}, Pitch={:.2}° {} | {}",
                    tag_id,
                    smooth_tz,
                    smooth_tx,
                    if lateral_ok { "[OK]" } else { "[!]" },
                    smooth_pitch,
                    if pitch_ok { "[OK]" } else { "[!]" },
                    if docking_ready { "✓ READY" } else { "⚠ ADJUSTING" }
                );
            }
        }

        // Hiển thị color image
        highgui::imshow("RealSense Color", &color_mat)?;

        // Xử lý và hiển thị depth image
        let mut depth_color = Mat::default();
        depth_mat.convert_to(&mut depth_color, CV_8UC1, 255.0 / 4000.0, 0.0)?;

        let mut depth_colormap = Mat::default();
        imgproc::apply_color_map(&depth_color, &mut depth_colormap, imgproc::COLORMAP_JET)?;

        highgui::imshow("RealSense Depth", &depth_colormap)?;

        // Nhấn ESC để thoát
        if highgui::wait_key(1)? == 27 {
            break;
        }
    }

    highgui::destroy_all_windows()?;
    println!("Done!");

    Ok(())
}

