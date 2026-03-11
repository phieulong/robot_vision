#include "view.h"

#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <iostream>
#include <iomanip>
#include <cmath>

// Convert rotation matrix -> Euler angles
cv::Vec3d rotationMatrixToEulerAngles(const cv::Mat& R) {

    double sy = sqrt(R.at<double>(0,0)*R.at<double>(0,0) +
                     R.at<double>(1,0)*R.at<double>(1,0));

    bool singular = sy < 1e-6;

    double x,y,z;

    if(!singular){
        x = atan2(R.at<double>(2,1),R.at<double>(2,2));
        y = atan2(-R.at<double>(2,0),sy);
        z = atan2(R.at<double>(1,0),R.at<double>(0,0));
    }else{
        x = atan2(-R.at<double>(1,2),R.at<double>(1,1));
        y = atan2(-R.at<double>(2,0),sy);
        z = 0;
    }

    return cv::Vec3d(x*180.0/CV_PI,y*180.0/CV_PI,z*180.0/CV_PI);
}


int main(){

try{

    std::cout<<"Initializing RealSense..."<<std::endl;

    rs2::pipeline pipe;
    rs2::config cfg;

    cfg.enable_stream(RS2_STREAM_COLOR,640,480,RS2_FORMAT_BGR8,30);
    cfg.enable_stream(RS2_STREAM_DEPTH,640,480,RS2_FORMAT_Z16,30);

    rs2::pipeline_profile profile = pipe.start(cfg);

    auto depth_sensor = profile.get_device().first<rs2::depth_sensor>();
    float depth_scale = depth_sensor.get_depth_scale();

    auto color_stream = profile.get_stream(RS2_STREAM_COLOR)
                        .as<rs2::video_stream_profile>();

    auto intrinsics = color_stream.get_intrinsics();

    cv::Mat camera_matrix = (cv::Mat_<double>(3,3)<<
            intrinsics.fx,0,intrinsics.ppx,
            0,intrinsics.fy,intrinsics.ppy,
            0,0,1);

    cv::Mat dist_coeffs = (cv::Mat_<double>(1,5)<<
            intrinsics.coeffs[0],
            intrinsics.coeffs[1],
            intrinsics.coeffs[2],
            intrinsics.coeffs[3],
            intrinsics.coeffs[4]);

    std::cout<<"Camera matrix:\n"<<camera_matrix<<std::endl;

    // ===== APRILTAG DICTIONARY =====
    cv::Ptr<cv::aruco::Dictionary> dictionary =
        cv::aruco::getPredefinedDictionary(
        cv::aruco::DICT_APRILTAG_36h11);

    cv::Ptr<cv::aruco::DetectorParameters> parameters =
        cv::aruco::DetectorParameters::create();

    parameters->adaptiveThreshWinSizeMin = 3;
    parameters->adaptiveThreshWinSizeMax = 53;
    parameters->adaptiveThreshWinSizeStep = 4;

    parameters->minMarkerPerimeterRate = 0.01;
    parameters->maxMarkerPerimeterRate = 8.0;

    parameters->polygonalApproxAccuracyRate = 0.08;

    float marker_size = 0.08f;

    cv::namedWindow("RealSense Color",cv::WINDOW_AUTOSIZE);
    cv::namedWindow("RealSense Depth",cv::WINDOW_AUTOSIZE);

    const float alpha = 0.3f;

    double smooth_tx=0,smooth_ty=0,smooth_tz=0;
    double smooth_roll=0,smooth_pitch=0,smooth_yaw=0;
    double smooth_surface_angle=0;

    bool first_detection=true;

    while(true){

        rs2::frameset frames;

        if(!pipe.try_wait_for_frames(&frames,1000)){
            if(cv::waitKey(10)==27) break;
            continue;
        }

        rs2::video_frame color_frame = frames.get_color_frame();
        rs2::depth_frame depth_frame = frames.get_depth_frame();

        int w=color_frame.get_width();
        int h=color_frame.get_height();

        cv::Mat color_mat(cv::Size(w,h),CV_8UC3,
            (void*)color_frame.get_data(),cv::Mat::AUTO_STEP);

        cv::Mat depth_mat(cv::Size(
            depth_frame.get_width(),
            depth_frame.get_height()),
            CV_16UC1,
            (void*)depth_frame.get_data(),
            cv::Mat::AUTO_STEP);

        color_mat=color_mat.clone();
        depth_mat=depth_mat.clone();

        std::vector<int> marker_ids;
        std::vector<std::vector<cv::Point2f>> marker_corners;

        // ===== DETECT MARKERS (OpenCV 4.6 API) =====
        cv::aruco::detectMarkers(
            color_mat,
            dictionary,
            marker_corners,
            marker_ids,
            parameters
        );

        int ccx=w/2;
        int ccy=h/2;

        cv::line(color_mat,{ccx-30,ccy},{ccx+30,ccy},{255,255,255},1);
        cv::line(color_mat,{ccx,ccy-30},{ccx,ccy+30},{255,255,255},1);

        if(!marker_ids.empty()){

            cv::aruco::drawDetectedMarkers(
                color_mat,
                marker_corners,
                marker_ids
            );

            std::vector<cv::Vec3d> rvecs,tvecs;

            cv::aruco::estimatePoseSingleMarkers(
                marker_corners,
                marker_size,
                camera_matrix,
                dist_coeffs,
                rvecs,
                tvecs
            );

            for(size_t i=0;i<marker_ids.size();i++){

                cv::drawFrameAxes(
                    color_mat,
                    camera_matrix,
                    dist_coeffs,
                    rvecs[i],
                    tvecs[i],
                    marker_size*0.5f
                );

                double raw_tx=tvecs[i][0]*100;
                double raw_ty=tvecs[i][1]*100;
                double raw_tz=tvecs[i][2]*100;

                cv::Mat R;
                cv::Rodrigues(rvecs[i],R);

                cv::Vec3d raw_euler=
                    rotationMatrixToEulerAngles(R);

                double v=fabs(
                    cos(raw_euler[0]*CV_PI/180)*
                    cos(raw_euler[1]*CV_PI/180));

                v=std::min(1.0,std::max(-1.0,v));

                double raw_surface_angle=
                    acos(v)*180/CV_PI;

                if(first_detection){
                    smooth_tx=raw_tx;
                    smooth_ty=raw_ty;
                    smooth_tz=raw_tz;

                    smooth_roll=raw_euler[0];
                    smooth_pitch=raw_euler[1];
                    smooth_yaw=raw_euler[2];

                    smooth_surface_angle=
                        raw_surface_angle;

                    first_detection=false;
                }
                else{

                    smooth_tx=
                        alpha*raw_tx+(1-alpha)*smooth_tx;

                    smooth_ty=
                        alpha*raw_ty+(1-alpha)*smooth_ty;

                    smooth_tz=
                        alpha*raw_tz+(1-alpha)*smooth_tz;

                    smooth_roll=
                        alpha*raw_euler[0]+(1-alpha)*smooth_roll;

                    smooth_pitch=
                        alpha*raw_euler[1]+(1-alpha)*smooth_pitch;

                    smooth_yaw=
                        alpha*raw_euler[2]+(1-alpha)*smooth_yaw;

                    smooth_surface_angle=
                        alpha*raw_surface_angle+
                        (1-alpha)*smooth_surface_angle;
                }

                char buf[100];

                snprintf(buf,sizeof(buf),
                         "Tag %d Dist %.1f cm",
                         marker_ids[i],
                         smooth_tz);

                cv::putText(color_mat,buf,
                    {10,40},
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.6,{0,255,0},2);

            }

        }

        cv::imshow("RealSense Color",color_mat);

        cv::Mat depth_color;

        depth_mat.convertTo(
            depth_color,
            CV_8UC1,
            255.0/4000.0);

        cv::applyColorMap(
            depth_color,
            depth_color,
            cv::COLORMAP_JET);

        cv::imshow("RealSense Depth",depth_color);

        if(cv::waitKey(1)==27) break;

    }

    pipe.stop();
    cv::destroyAllWindows();

}catch(const rs2::error &e){

    std::cerr<<"RealSense error: "
             <<e.what()<<std::endl;

}catch(const std::exception &e){

    std::cerr<<"Error: "<<e.what()<<std::endl;

}

return 0;

}