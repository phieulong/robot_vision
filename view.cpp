//
// Created by PC00002270 on 22/2/26.
//

#include "view.h"

#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>
#include <iomanip>
#include <cmath>

// Hàm chuyển đổi rotation vector sang Euler angles (degrees)
cv::Vec3d rotationMatrixToEulerAngles(const cv::Mat& R) {
    double sy = sqrt(R.at<double>(0, 0) * R.at<double>(0, 0) + R.at<double>(1, 0) * R.at<double>(1, 0));
    bool singular = sy < 1e-6;

    double x, y, z;
    if (!singular) {
        x = atan2(R.at<double>(2, 1), R.at<double>(2, 2));
        y = atan2(-R.at<double>(2, 0), sy);
        z = atan2(R.at<double>(1, 0), R.at<double>(0, 0));
    } else {
        x = atan2(-R.at<double>(1, 2), R.at<double>(1, 1));
        y = atan2(-R.at<double>(2, 0), sy);
        z = 0;
    }

    // Convert to degrees
    return cv::Vec3d(x * 180.0 / CV_PI, y * 180.0 / CV_PI, z * 180.0 / CV_PI);
}

int main() {
    try {
        std::cout << "Initializing RealSense camera..." << std::endl;

        rs2::pipeline pipe;
        rs2::config cfg;

        // Cấu hình stream - sử dụng độ phân giải thấp hơn để có FOV rộng hơn
        // 424x240 có FOV rộng hơn 640x480
        cfg.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, 30);
        cfg.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, 30);

        // Khởi động pipeline
        rs2::pipeline_profile profile = pipe.start(cfg);

        std::cout << "Pipeline started" << std::endl;

        // Lấy thông tin depth sensor
        auto depth_sensor = profile.get_device().first<rs2::depth_sensor>();
        const float depth_scale = depth_sensor.get_depth_scale();

        // Lấy intrinsics của camera để tính pose
        auto color_stream = profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
        auto intrinsics = color_stream.get_intrinsics();

        // Tạo camera matrix và distortion coefficients từ intrinsics
        cv::Mat camera_matrix = (cv::Mat_<double>(3, 3) <<
            intrinsics.fx, 0, intrinsics.ppx,
            0, intrinsics.fy, intrinsics.ppy,
            0, 0, 1);

        cv::Mat dist_coeffs = (cv::Mat_<double>(1, 5) <<
            intrinsics.coeffs[0], intrinsics.coeffs[1],
            intrinsics.coeffs[2], intrinsics.coeffs[3], intrinsics.coeffs[4]);

        std::cout << "Camera matrix:" << std::endl << camera_matrix << std::endl;

        // Thiết lập ArUco detector với AprilTag dictionary
        // DICT_APRILTAG_36h11 là phổ biến nhất
        cv::aruco::Dictionary dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
        cv::aruco::DetectorParameters parameters;

        // Tối ưu parameters cho detection tốt hơn, đặc biệt khi tag gần camera
        parameters.adaptiveThreshWinSizeMin = 3;
        parameters.adaptiveThreshWinSizeMax = 53;  // Tăng lên để detect tag lớn hơn
        parameters.adaptiveThreshWinSizeStep = 4;   // Step nhỏ hơn để detect chính xác hơn
        parameters.minMarkerPerimeterRate = 0.01;   // Giảm để detect tag lớn (gần camera)
        parameters.maxMarkerPerimeterRate = 8.0;    // Tăng để cho phép tag chiếm gần hết frame
        parameters.polygonalApproxAccuracyRate = 0.08;  // Tăng tolerance
        parameters.minCornerDistanceRate = 0.01;    // Cho phép corners gần nhau hơn
        parameters.minDistanceToBorder = 1;         // Cho phép tag gần viền frame

        cv::aruco::ArucoDetector detector(dictionary, parameters);

        // Kích thước thực của marker (mét) - điều chỉnh theo marker thực tế của bạn
        // AprilTag 36h11: 10cm x 8cm -> sử dụng cạnh vuông 8cm
        float marker_size = 0.08f; // 8cm = 0.08m

        std::cout << "Camera started successfully!" << std::endl;
        std::cout << "Depth scale: " << depth_scale << std::endl;
        std::cout << "AprilTag detection enabled (36h11)" << std::endl;
        std::cout << "Marker size: " << (marker_size * 100) << " cm (10x8cm tag)" << std::endl;
        std::cout << "Press ESC to exit" << std::endl;

        // Tạo cửa sổ
        cv::namedWindow("RealSense Color", cv::WINDOW_AUTOSIZE);
        cv::namedWindow("RealSense Depth", cv::WINDOW_AUTOSIZE);

        // ===== BỘ LỌC LÀM MỊN (SMOOTHING FILTER) =====
        // Sử dụng Exponential Moving Average để giảm nhiễu
        const float alpha = 0.3f;  // Hệ số làm mịn (0.1 = rất mịn, 0.5 = ít mịn)

        // Lưu giá trị đã lọc cho mỗi tag (giả sử chỉ track 1 tag chính)
        double smooth_tx = 0, smooth_ty = 0, smooth_tz = 0;
        double smooth_roll = 0, smooth_pitch = 0, smooth_yaw = 0;
        double smooth_surface_angle = 0;
        bool first_detection = true;

        while (true) {
            // Đợi frame với timeout
            rs2::frameset frames;
            if (!pipe.try_wait_for_frames(&frames, 1000)) {
                std::cout << "Waiting for frames..." << std::endl;
                if (cv::waitKey(100) == 27) break;
                continue;
            }

            // Lấy color và depth frame
            rs2::video_frame color_frame = frames.get_color_frame();
            rs2::depth_frame depth_frame = frames.get_depth_frame();

            if (!color_frame || !depth_frame) {
                if (cv::waitKey(10) == 27) break;
                continue;
            }

            // Lấy kích thước thực tế của frame
            int color_w = color_frame.get_width();
            int color_h = color_frame.get_height();
            int depth_w = depth_frame.get_width();
            int depth_h = depth_frame.get_height();

            // Tạo OpenCV Mat từ frame data
            cv::Mat color_mat(cv::Size(color_w, color_h), CV_8UC3,
                              const_cast<void *>(color_frame.get_data()), cv::Mat::AUTO_STEP);
            cv::Mat depth_mat(cv::Size(depth_w, depth_h), CV_16UC1,
                              const_cast<void *>(depth_frame.get_data()), cv::Mat::AUTO_STEP);

            // Clone để giữ data
            color_mat = color_mat.clone();
            depth_mat = depth_mat.clone();

            // ===== APRILTAG DETECTION =====
            std::vector<int> marker_ids;
            std::vector<std::vector<cv::Point2f>> marker_corners;

            // Detect markers using new API
            detector.detectMarkers(color_mat, marker_corners, marker_ids);

            // Vẽ crosshair tại tâm camera
            int ccx = color_w / 2, ccy = color_h / 2;
            cv::line(color_mat, cv::Point(ccx - 30, ccy), cv::Point(ccx + 30, ccy), cv::Scalar(255, 255, 255), 1);
            cv::line(color_mat, cv::Point(ccx, ccy - 30), cv::Point(ccx, ccy + 30), cv::Scalar(255, 255, 255), 1);

            // Nếu phát hiện marker
            if (!marker_ids.empty()) {
                // Vẽ markers đã detect
                cv::aruco::drawDetectedMarkers(color_mat, marker_corners, marker_ids);

                // Estimate pose cho mỗi marker
                std::vector<cv::Vec3d> rvecs, tvecs;
                cv::aruco::estimatePoseSingleMarkers(marker_corners, marker_size, camera_matrix, dist_coeffs, rvecs, tvecs);

                for (size_t i = 0; i < marker_ids.size(); i++) {
                    // Vẽ trục tọa độ của marker
                    cv::drawFrameAxes(color_mat, camera_matrix, dist_coeffs, rvecs[i], tvecs[i], marker_size * 0.5f);

                    // Tính toán thông số thô (raw values)
                    // Translation vector (vị trí marker so với camera)
                    double raw_tx = tvecs[i][0] * 100; // cm
                    double raw_ty = tvecs[i][1] * 100; // cm
                    double raw_tz = tvecs[i][2] * 100; // cm (khoảng cách)

                    // Chuyển rotation vector sang rotation matrix rồi sang Euler angles
                    cv::Mat rotation_matrix;
                    cv::Rodrigues(rvecs[i], rotation_matrix);
                    cv::Vec3d raw_euler = rotationMatrixToEulerAngles(rotation_matrix);

                    // Góc lệch mặt phẳng (raw)
                    double raw_surface_angle = acos(abs(cos(raw_euler[0] * CV_PI / 180) * cos(raw_euler[1] * CV_PI / 180))) * 180 / CV_PI;

                    // ===== ÁP DỤNG BỘ LỌC EXPONENTIAL MOVING AVERAGE =====
                    if (first_detection) {
                        // Lần đầu detect, khởi tạo giá trị
                        smooth_tx = raw_tx;
                        smooth_ty = raw_ty;
                        smooth_tz = raw_tz;
                        smooth_roll = raw_euler[0];
                        smooth_pitch = raw_euler[1];
                        smooth_yaw = raw_euler[2];
                        smooth_surface_angle = raw_surface_angle;
                        first_detection = false;
                    } else {
                        // Áp dụng EMA filter: new_value = alpha * raw + (1 - alpha) * old_value
                        smooth_tx = alpha * raw_tx + (1 - alpha) * smooth_tx;
                        smooth_ty = alpha * raw_ty + (1 - alpha) * smooth_ty;
                        smooth_tz = alpha * raw_tz + (1 - alpha) * smooth_tz;
                        smooth_roll = alpha * raw_euler[0] + (1 - alpha) * smooth_roll;
                        smooth_pitch = alpha * raw_euler[1] + (1 - alpha) * smooth_pitch;
                        smooth_yaw = alpha * raw_euler[2] + (1 - alpha) * smooth_yaw;
                        smooth_surface_angle = alpha * raw_surface_angle + (1 - alpha) * smooth_surface_angle;
                    }

                    // Sử dụng giá trị đã làm mịn
                    double tx = smooth_tx;
                    double ty = smooth_ty;
                    double tz = smooth_tz;
                    cv::Vec3d euler_angles(smooth_roll, smooth_pitch, smooth_yaw);
                    double surface_angle = smooth_surface_angle;

                    // Tính offset từ tâm camera (pixel)
                    cv::Point2f marker_center(0, 0);
                    for (const auto& corner : marker_corners[i]) {
                        marker_center += corner;
                    }
                    marker_center *= 0.25f;

                    float offset_x_pixel = marker_center.x - ccx;
                    float offset_y_pixel = marker_center.y - ccy;

                    // Vẽ đường từ tâm camera đến tâm marker
                    cv::line(color_mat, cv::Point(ccx, ccy),
                             cv::Point(static_cast<int>(marker_center.x), static_cast<int>(marker_center.y)),
                             cv::Scalar(0, 255, 255), 2);

                    // Vẽ tâm marker
                    cv::circle(color_mat, cv::Point((int)marker_center.x, (int)marker_center.y), 5, cv::Scalar(0, 0, 255), -1);

                    // Hiển thị thông tin
                    int y_offset = 60 + i * 150;
                    char buf[100];

                    // ID và khoảng cách
                    snprintf(buf, sizeof(buf), "Tag ID: %d | Dist: %.1f cm", marker_ids[i], tz);
                    cv::putText(color_mat, buf, cv::Point(10, y_offset),
                                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);

                    // Offset tâm (X, Y) - đơn vị cm
                    snprintf(buf, sizeof(buf), "Offset X: %.4f cm | Y: %.4f cm", tx, ty);
                    cv::putText(color_mat, buf, cv::Point(10, y_offset + 25),
                                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 0), 1);

                    // Góc nghiêng (Roll, Pitch, Yaw)
                    snprintf(buf, sizeof(buf), "Roll: %.1f | Pitch: %.1f | Yaw: %.1f",
                             euler_angles[0], euler_angles[1], euler_angles[2]);
                    cv::putText(color_mat, buf, cv::Point(10, y_offset + 50),
                                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 0, 255), 1);

                    // Offset pixel
                    snprintf(buf, sizeof(buf), "Pixel offset: (%.0f, %.0f)", offset_x_pixel, offset_y_pixel);
                    cv::putText(color_mat, buf, cv::Point(10, y_offset + 75),
                                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(200, 200, 200), 1);

                    // Góc lệch mặt phẳng (đã được làm mịn)
                    snprintf(buf, sizeof(buf), "Surface angle: %.1f deg", surface_angle);
                    cv::putText(color_mat, buf, cv::Point(10, y_offset + 100),
                                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 200, 255), 1);

                    // In ra console
                    std::cout << "\rTag " << marker_ids[i]
                              << " | Dist: " << std::fixed << std::setprecision(1) << tz << "cm"
                              << " | X: " << tx << "cm Y: " << ty << "cm"
                              << " | Angle: " << surface_angle << "°   " << std::flush;
                }
            } else {
                // Không phát hiện marker - hiển thị khoảng cách depth thông thường
                int cx = depth_w / 2;
                int cy = depth_h / 2;
                float distance = depth_frame.get_distance(cx, cy);

                // Nếu distance = 0, tìm trong vùng lân cận
                if (distance == 0) {
                    for (int r = 1; r <= 15 && distance == 0; r++) {
                        for (int dy = -r; dy <= r && distance == 0; dy++) {
                            for (int dx = -r; dx <= r && distance == 0; dx++) {
                                int nx = cx + dx, ny = cy + dy;
                                if (nx >= 0 && nx < depth_w && ny >= 0 && ny < depth_h) {
                                    float d = depth_frame.get_distance(nx, ny);
                                    if (d > 0.05 && d < 10.0) distance = d;
                                }
                            }
                        }
                    }
                }

                // Hiển thị khoảng cách
                std::string dist_text;
                cv::Scalar color;
                if (distance > 0) {
                    char buf[50];
                    snprintf(buf, sizeof(buf), "Distance: %.1f cm", distance * 100);
                    dist_text = buf;
                    color = (distance < 0.15) ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 255, 0);
                } else {
                    dist_text = "Distance: N/A";
                    color = cv::Scalar(0, 0, 255);
                }
                cv::putText(color_mat, dist_text, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.8, color, 2);
                cv::putText(color_mat, "No AprilTag detected", cv::Point(10, 60),
                            cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(128, 128, 128), 1);

                std::cout << "\rNo tag | Distance: " << std::fixed << std::setprecision(1)
                          << (distance * 100) << " cm          " << std::flush;
            }

            // Hiển thị hướng dẫn
            cv::putText(color_mat, "Press ESC to exit | AprilTag 36h11", cv::Point(10, color_h - 10),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);

            // Hiển thị ảnh màu
            cv::imshow("RealSense Color", color_mat);

            // Tạo depth colormap
            cv::Mat depth_color;
            depth_mat.convertTo(depth_color, CV_8UC1, 255.0 / 4000.0);
            cv::applyColorMap(depth_color, depth_color, cv::COLORMAP_JET);
            cv::imshow("RealSense Depth", depth_color);


            if (cv::waitKey(30) == 27) break;
        }

        pipe.stop();
        cv::destroyAllWindows();
        std::cout << "\nCamera stopped." << std::endl;

    } catch (const rs2::error &e) {
        std::cerr << "RealSense error: " << e.get_failed_function()
                  << "(" << e.get_failed_args() << "): " << e.what() << std::endl;
        return 1;
    } catch (const std::exception &e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}