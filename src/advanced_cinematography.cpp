// Follows a person and films them with the camera on the robot's arm.
//
// The number on /mode says what to do:
//   2  Follow the person.
//   3  Film one shot, then go back to 2. The robot looks at the free space around it, picks an orbit or a
//      tracking shot, and drives it while the arm moves the camera. Any other number ends the shot early.
//   Anything else: stand still.
//
// Three threads do the work. run() reads the messages and follows the person. During a shot, film() drives the
// base and moveArm() moves the arm. run() and film() take turns, so only one of them sends speeds to the base.

#include <array>
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>

#include <bodyreader/bodyposture.h>
#include <bodyreader/shot_math.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/Int8.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/transform_listener.h>

namespace cinematography {

enum Mode { kFollow = 2, kShoot = 3 };

const char kMapFrame[] = "map";
const char kBaseFrame[] = "base_footprint";
const char kCameraFrame[] = "camera_link";

const double kPersonTimeout = 3.0;  // s without seeing the person before they count as lost
const double kArmReadyTime = 2.0;   // s the arm gets to reach its start pose, before and after a shot
const double kArmMoveTime = 10.0;   // s the arm takes from its start pose to its end pose

class CinematographyNode {
 public:
  CinematographyNode()
      : nh_("~"),
        tf_listener_(tf_),
        shot_time_(nh_.param("motion_duration", 30.0)),
        circle_radius_(nh_.param("circle_radius", 1.5)),
        arc_speed_(nh_.param("arc_speed", 0.3)),
        wrist_offset_(nh_.param("joint4_ground_angle", 0.2)),
        follower_({nh_.param("kp_linear", 1.0), nh_.param("kd_linear", 0.5), nh_.param("kp_angular", 3.0),
                   nh_.param("kd_angular", 1.0)},
                  nh_.param("target_distance", 2.0)) {
    base_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    arm_pub_ = nh_.advertise<sensor_msgs::JointState>("/arm_teleop", 10);
    mode_pub_ = nh_.advertise<std_msgs::Int8>("/mode", 1, true);

    mode_sub_ = nh_.subscribe("/mode", 1, &CinematographyNode::onMode, this);
    person_sub_ = nh_.subscribe("/body_posture", 1, &CinematographyNode::onPerson, this);
    map_sub_ = nh_.subscribe("/map", 1, &CinematographyNode::onMap, this);
  }

  ~CinematographyNode() {
    if (shot_thread_.joinable()) shot_thread_.join();
  }

  void run() {
    ros::Rate rate(20);
    while (ros::ok()) {
      ros::spinOnce();
      if (filming_) {
        // film() drives the base.
      } else if (mode_ == kFollow) {
        drive(follow());
      } else if (mode_ == kShoot) {
        startShot();
      } else {
        drive(BaseVelocity());
      }
      rate.sleep();
    }
  }

 private:
  struct Person {
    double forward = 0, left = 0;  // metres from the camera
    ros::Time seen;
  };

  // --- Messages ---

  void onMode(const std_msgs::Int8::ConstPtr& msg) {
    if (msg->data == mode_) return;
    ROS_INFO("Mode %d -> %d", mode_.load(), msg->data);
    mode_ = msg->data;
  }

  void onPerson(const bodyreader::bodyposture::ConstPtr& msg) {
    if (msg->lock_status != 2) return;  // 2: the tracker has locked on to this person
    std::lock_guard<std::mutex> lock(person_mutex_);
    // The tracker counts in mm, and its x axis grows to the robot's left. The robot vendor's own follower
    // uses it with the same sign.
    person_.forward = msg->CenterOfMass_Z / 1000.0;
    person_.left = msg->CenterOfMass_X / 1000.0;
    person_.seen = ros::Time::now();
  }

  void onMap(const nav_msgs::OccupancyGrid::ConstPtr& msg) { map_ = msg; }

  // Returns false if nobody has been seen for a while.
  bool findPerson(Person* person) {
    std::lock_guard<std::mutex> lock(person_mutex_);
    *person = person_;
    return !person_.seen.isZero() && (ros::Time::now() - person_.seen).toSec() <= kPersonTimeout;
  }

  // --- Base ---

  void drive(const BaseVelocity& v) {
    geometry_msgs::Twist msg;
    msg.linear.x = v.forward;
    msg.linear.y = v.left;
    msg.angular.z = v.turn;
    base_pub_.publish(msg);
  }

  BaseVelocity follow() {
    Person person;
    if (!findPerson(&person)) return BaseVelocity();
    return follower_.update(person.forward, person.left);
  }

  BaseVelocity circle() {
    Person person;
    if (!findPerson(&person)) return BaseVelocity();

    // The radius counts from the middle of the base, not from the camera.
    geometry_msgs::PointStamped in_camera, in_base;
    in_camera.header.frame_id = kCameraFrame;
    in_camera.point.x = person.forward;
    in_camera.point.y = person.left;
    try {
      tf_.transform(in_camera, in_base, kBaseFrame);
    } catch (const tf2::TransformException& e) {
      ROS_WARN_THROTTLE(1.0, "The base stops, because the camera's place on it is unknown: %s", e.what());
      return BaseVelocity();
    }
    return orbit(in_base.point.x, in_base.point.y, circle_radius_, arc_speed_);
  }

  // --- Shot ---

  // Picks a shot from the free space around the robot and starts it.
  void startShot() {
    Person person;
    FreeSpace space;
    if (!findPerson(&person) || !measureFreeSpace(&space)) {
      ROS_WARN_THROTTLE(1.0, "The shot waits for the person, the map and the robot's position.");
      drive(BaseVelocity());
      return;
    }

    const Shot shot = chooseShot(space);
    ROS_INFO("Free space: %.1f m in front, %.1f m left, %.1f m behind, %.1f m right. Filming %s.", space.front,
             space.left, space.back, space.right, shot == Shot::kOrbit ? "an orbit" : "a tracking shot");

    if (shot_thread_.joinable()) shot_thread_.join();  // the last shot, which is over
    filming_ = true;
    shot_thread_ = std::thread(&CinematographyNode::film, this, shot);
  }

  bool measureFreeSpace(FreeSpace* space) {
    if (!map_) return false;
    geometry_msgs::TransformStamped robot;
    try {
      robot = tf_.lookupTransform(kMapFrame, kBaseFrame, ros::Time(0));
    } catch (const tf2::TransformException&) {
      return false;
    }
    const Grid grid{map_->data.data(),
                    static_cast<int>(map_->info.width),
                    static_cast<int>(map_->info.height),
                    map_->info.resolution,
                    map_->info.origin.position.x,
                    map_->info.origin.position.y};
    *space = lookAround(grid, robot.transform.translation.x, robot.transform.translation.y,
                        tf2::getYaw(robot.transform.rotation));
    return true;
  }

  bool shotWanted() const { return ros::ok() && mode_ == kShoot; }

  // Runs in its own thread, from the first arm movement until the robot can follow again.
  void film(Shot shot) {
    drive(BaseVelocity());
    sendArm(kShotStart);
    sleepWhileShotWanted(kArmReadyTime);

    std::thread arm(&CinematographyNode::moveArm, this);
    const ros::Time start = ros::Time::now();
    ros::Rate rate(20);
    while (shotWanted() && (ros::Time::now() - start).toSec() < shot_time_) {
      drive(shot == Shot::kOrbit ? circle() : follow());
      rate.sleep();
    }
    const bool finished = shotWanted();
    drive(BaseVelocity());
    arm.join();
    returnArm();

    // The mode changes before filming_ does. The other way round, run() could start a second shot in between.
    int expected = kShoot;
    if (finished && mode_.compare_exchange_strong(expected, kFollow)) {
      std_msgs::Int8 msg;
      msg.data = kFollow;
      mode_pub_.publish(msg);
    }
    ROS_INFO("The shot is over.");
    filming_ = false;
  }

  void sleepWhileShotWanted(double seconds) {
    const ros::Time start = ros::Time::now();
    ros::Rate rate(20);
    while (shotWanted() && (ros::Time::now() - start).toSec() < seconds) rate.sleep();
  }

  // --- Arm ---

  // Tilts the camera up with a smooth start and stop, then holds it still for the rest of the shot.
  void moveArm() {
    const ros::Time start = ros::Time::now();
    ros::Rate rate(30);
    while (shotWanted()) {
      const double elapsed = (ros::Time::now() - start).toSec();
      if (elapsed >= shot_time_) break;
      const double t = std::min(elapsed / kArmMoveTime, 1.0);
      const double speed = easeRate(t) / kArmMoveTime;
      sendArm(between(kShotStart, kShotEnd, ease(t)),
              {0, speed * (kShotEnd.shoulder - kShotStart.shoulder), speed * (kShotEnd.elbow - kShotStart.elbow), 0,
               0, 0});
      rate.sleep();
    }
  }

  // Goes back to the start pose from wherever the arm is.
  void returnArm() {
    const ArmPose from = arm_pose_;
    const ros::Time start = ros::Time::now();
    ros::Rate rate(30);
    while (ros::ok()) {
      const double t = (ros::Time::now() - start).toSec() / kArmReadyTime;
      if (t >= 1) break;
      sendArm(between(from, kShotStart, t));
      rate.sleep();
    }
    sendArm(kShotStart);
  }

  void sendArm(const ArmPose& pose, const std::vector<double>& speeds = {}) {
    arm_pose_ = pose;
    const std::array<double, 6> joints = armJoints(pose, wrist_offset_);
    sensor_msgs::JointState msg;
    msg.header.stamp = ros::Time::now();
    msg.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    msg.position.assign(joints.begin(), joints.end());
    msg.velocity = speeds;
    arm_pub_.publish(msg);
  }

  ros::NodeHandle nh_;
  ros::Publisher base_pub_, arm_pub_, mode_pub_;
  ros::Subscriber mode_sub_, person_sub_, map_sub_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;

  const double shot_time_;      // s
  const double circle_radius_;  // m
  const double arc_speed_;      // m/s
  const double wrist_offset_;   // rad

  // Used by run() and, during a shot, by film(). They take turns.
  FollowController follower_;

  // Only used by run().
  nav_msgs::OccupancyGrid::ConstPtr map_;

  // Used during a shot, by film() and moveArm() in turn.
  ArmPose arm_pose_ = kShotStart;

  std::mutex person_mutex_;
  Person person_;  // guarded by person_mutex_

  std::atomic<int> mode_{kFollow};
  std::atomic<bool> filming_{false};
  std::thread shot_thread_;
};

}  // namespace cinematography

int main(int argc, char** argv) {
  ros::init(argc, argv, "advanced_cinematography");
  cinematography::CinematographyNode node;
  node.run();
  return 0;
}
