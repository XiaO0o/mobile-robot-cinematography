#include <ros/ros.h>
#include <std_msgs/Int8.h>
#include <image_transport/image_transport.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <mutex>
#include <ctime>
#include <sys/stat.h>

class ArmCameraRecorder {
public:
    ArmCameraRecorder() : nh_("~"), it_(nh_) {
        nh_.param("camera_topic", cam_topic_, std::string("/usb_cam/image_raw"));
        nh_.param("output_dir",   output_dir_, std::string("/home/wheeltec/videos"));
        nh_.param("fps",          fps_, 30);

        struct stat st; if (stat(output_dir_.c_str(), &st) != 0) mkdir(output_dir_.c_str(), 0755);

        img_sub_  = it_.subscribe(cam_topic_, 1, &ArmCameraRecorder::imgCb, this);
        mode_sub_ = nh_.subscribe("/mode", 1, &ArmCameraRecorder::modeCb, this);
        ROS_INFO_STREAM("ArmCameraRecorder listening: " << cam_topic_);
    }

private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber img_sub_;
    ros::Subscriber mode_sub_;

    std::mutex mtx_;
    cv::VideoWriter writer_;
    std::string cam_topic_;
    std::string output_dir_;
    std::string video_name_;
    int fps_;
    bool recording_{false};

    void modeCb(const std_msgs::Int8::ConstPtr& msg) {
        if (msg->data == 3 && !recording_) start();
        else if (msg->data == 2 && recording_) stop();
    }

    void start() {
        std::lock_guard<std::mutex> lock(mtx_);
        if (recording_) return;
        char buf[32]; std::time_t t = std::time(nullptr);
        strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&t));
        video_name_ = output_dir_ + "/cin_" + std::string(buf) + ".avi";
        recording_ = true;
        ROS_INFO_STREAM("Start recording → " << video_name_);
    }

    void stop() {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!recording_) return;
        recording_ = false;
        if (writer_.isOpened()) writer_.release();
        ROS_INFO("Recording finished");
    }

    void imgCb(const sensor_msgs::ImageConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        if (!recording_) return;
        cv_bridge::CvImageConstPtr cv_ptr;
        try { cv_ptr = cv_bridge::toCvShare(msg, "bgr8"); }
        catch (cv_bridge::Exception& e) { ROS_ERROR("cv_bridge: %s", e.what()); return; }
        if (!writer_.isOpened()) {
            writer_.open(video_name_, cv::VideoWriter::fourcc('M','J','P','G'), fps_, cv::Size(cv_ptr->image.cols, cv_ptr->image.rows));
            if (!writer_.isOpened()) { ROS_ERROR("Cannot open video file"); recording_ = false; return; }
        }
        writer_.write(cv_ptr->image);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "arm_camera_recorder");
    ArmCameraRecorder node;
    ros::spin();
    return 0;
} 