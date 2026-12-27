// Records the arm camera to an .avi file while the robot films a shot, that is while /mode is 3.

#include <sys/stat.h>

#include <cstdlib>
#include <ctime>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <opencv2/videoio.hpp>
#include <ros/ros.h>
#include <std_msgs/Int8.h>

class ArmCameraRecorder {
 public:
  ArmCameraRecorder() : nh_("~"), images_(nh_) {
    const char* home = std::getenv("HOME");
    folder_ = nh_.param<std::string>("output_dir", std::string(home ? home : ".") + "/videos");
    fps_ = nh_.param("fps", 30);
    mkdir(folder_.c_str(), 0755);  // does nothing if the folder is there

    const std::string topic = nh_.param<std::string>("camera_topic", "/usb_cam/image_raw");
    image_sub_ = images_.subscribe(topic, 1, &ArmCameraRecorder::onImage, this);
    mode_sub_ = nh_.subscribe("/mode", 1, &ArmCameraRecorder::onMode, this);
    ROS_INFO("Recording %s to %s during shots.", topic.c_str(), folder_.c_str());
  }

 private:
  void onMode(const std_msgs::Int8::ConstPtr& msg) {
    const bool shoot = msg->data == 3;
    if (shoot && file_.empty()) {
      char name[32];
      const std::time_t now = std::time(nullptr);
      std::strftime(name, sizeof(name), "/cin_%Y%m%d_%H%M%S.avi", std::localtime(&now));
      file_ = folder_ + name;
    } else if (!shoot && !file_.empty()) {
      if (video_.isOpened()) ROS_INFO("Saved %s", file_.c_str());
      video_.release();
      file_.clear();
    }
  }

  void onImage(const sensor_msgs::ImageConstPtr& msg) {
    if (file_.empty()) return;
    try {
      const cv_bridge::CvImageConstPtr picture = cv_bridge::toCvShare(msg, "bgr8");
      // The first picture says how large the video is.
      if (!video_.isOpened() &&
          !video_.open(file_, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps_, picture->image.size())) {
        ROS_ERROR_THROTTLE(5.0, "Cannot write %s", file_.c_str());
        return;
      }
      video_.write(picture->image);
    } catch (const cv_bridge::Exception& e) {
      ROS_ERROR_THROTTLE(5.0, "Cannot read the camera picture: %s", e.what());
    }
  }

  ros::NodeHandle nh_;
  image_transport::ImageTransport images_;
  image_transport::Subscriber image_sub_;
  ros::Subscriber mode_sub_;
  std::string folder_;
  int fps_;
  std::string file_;  // empty when nothing is being recorded
  cv::VideoWriter video_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "arm_camera_recorder");
  ArmCameraRecorder recorder;
  ros::spin();
  return 0;
}
