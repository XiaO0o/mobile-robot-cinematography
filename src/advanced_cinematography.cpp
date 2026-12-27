/**
 * @file advanced_cinematography.cpp
 * @brief 高级机器人摄影系统 - 实现智能跟踪和多种运镜模式
 * 
 * 功能概述：
 * 1. 人体检测与跟踪：通过bodyreader获取人体姿态，实现实时跟踪
 * 2. 多种运镜模式：包括跟随、线性追踪、圆弧运动等专业摄影效果
 * 3. 环境感知：分析周围空间，自动选择最佳拍摄模式
 * 4. 机械臂控制：同步控制5轴机械臂实现摄像头高度和角度变化
 * 5. 底盘运动控制：支持麦克纳姆轮全向移动
 * 
 * 工作模式：
 * - 模式2：基础跟随模式，保持固定距离跟踪目标
 * - 模式3：高级运镜模式，执行专业摄影动作
 * 
 */

 #include <ros/ros.h>
 // ROS消息类型和工具头文件
 #include <std_msgs/Int8.h>
 #include <bodyreader/bodyposture.h>
 #include <bodyreader/bodyList.h>
 #include <geometry_msgs/Twist.h>
 #include <geometry_msgs/PoseStamped.h>
 #include <geometry_msgs/PoseWithCovarianceStamped.h>
 #include <geometry_msgs/TransformStamped.h>
 #include <sensor_msgs/JointState.h>
 #include <sensor_msgs/LaserScan.h>
 #include <nav_msgs/Path.h>
 #include <nav_msgs/OccupancyGrid.h>
 #include <tf2_ros/transform_listener.h>
 #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
 #include <tf2/utils.h>
 #include <moveit/move_group_interface/move_group_interface.h>
 // C++标准库
 #include <thread>
 #include <mutex>
 #include <vector>
 #include <cmath>
 #include <algorithm>
 #include <angles/angles.h>
 
 /**
  * @class AdvancedCinematography
  * @brief 高级摄影控制主类，管理所有摄影相关功能
  */
 class AdvancedCinematography {
 public:
     /**
      * @enum CinematographyMode
      * @brief 摄影模式枚举，定义所有可用的运镜方式
      */
     enum CinematographyMode { 
         FOLLOW_ONLY,        // 仅跟随，不执行特殊运镜
         LINEAR_TRACKING,    // 线性追踪，前后或左右移动拍摄
         CIRCULAR_MOTION,    // 圆弧运动，围绕目标做弧形轨迹
         ORBIT_MOTION,       // 环绕运动，完整360度环绕
         DEPTH_TRACKING,     // 纵深追踪，适合狭窄空间
         SIDE_TRACKING,      // 侧面追踪，横向移动拍摄
         PULLBACK_SHOT       // 拉远镜头，逐渐远离目标
     };
     
     /**
      * @struct EnvironmentAnalysis
      * @brief 环境分析结果，存储空间信息和推荐拍摄模式
      */
     struct EnvironmentAnalysis {
         // 四个方向的可用空间距离（米）
         double available_space_front;   // 前方可用空间
         double available_space_back;    // 后方可用空间
         double available_space_left;    // 左侧可用空间
         double available_space_right;   // 右侧可用空间
         
         // 房间尺寸估算
         double room_width;              // 房间宽度（左右总和）
         double room_length;             // 房间长度（前后总和）
         
         // 空间类型判断
         bool has_circular_space;        // 是否有足够空间执行圆弧运动
         bool has_linear_space;          // 是否有足够空间执行线性运动
         
         // 系统推荐的最佳拍摄模式
         CinematographyMode recommended_mode;
     };
 
     /**
      * @brief 构造函数，初始化所有组件
      */
     AdvancedCinematography() : 
         nh_("~"),                           // 私有命名空间
         tf_listener_(tf_buffer_),           // TF监听器初始化
         current_mode_(2),                   // 默认为跟随模式
         is_executing_cinematography_(false), // 未在执行运镜
         person_detected_(false),            // 未检测到人
         pose_received_(false),              // 未收到机器人位姿
         map_received_(false),               // 未收到地图
         arm_initialized_(false),            // 机械臂未初始化
         pending_cinematography_start_(false)
     {
         initializeROS();      // 初始化ROS通信
         initializeMoveIt();   // 初始化MoveIt运动规划
         loadParameters();     // 加载配置参数
         ROS_INFO("Advanced Cinematography System Initialized.");
     }
 
     /**
      * @brief 主运行循环
      * 根据当前模式执行相应的控制逻辑
      */
     void run() {
         ros::Rate rate(20); // 20Hz主循环频率，提高响应速度
         
         while(ros::ok()){
             ros::spinOnce();
             
             // 人体检测超时处理：3秒未检测到人则标记为未检测
             if (person_detected_ && (ros::Time::now() - last_person_detection_time_).toSec() > 3.0) {
                 person_detected_ = false;
                 ROS_WARN("Person detection timeout.");
             }
 
             // 根据当前模式执行相应逻辑
             if (current_mode_ == 3 && !is_executing_cinematography_) {
                 // 模式3：开始高级运镜
                 startAdvancedCinematography();
             } else if (current_mode_ == 2) {
                 // 模式2：执行基础跟随
                 executeFollowingLogic();
             } else {
                 // 其他模式：停止运动
                 cmd_vel_pub_.publish(geometry_msgs::Twist());
             }
             
             rate.sleep();
         }
     }
 
 private:
     // ========== ROS通信相关成员 ==========
     ros::NodeHandle nh_;                              // ROS节点句柄
     
     // 发布器
     ros::Publisher cmd_vel_pub_;                      // 底盘速度控制
     ros::Publisher joint_pub_;                        // 机械臂关节控制
     ros::Publisher path_pub_;                         // 路径可视化
     ros::Publisher marker_pub_;                       // 标记可视化
     ros::Publisher mode_pub_;                         // 模式状态发布
     
     // 订阅器
     ros::Subscriber mode_sub_;                        // 模式切换订阅
     ros::Subscriber bodyposture_sub_;                 // 人体姿态订阅
     ros::Subscriber robot_pose_sub_;                  // 机器人位姿订阅
     ros::Subscriber map_sub_;                         // 地图订阅
     ros::Subscriber scan_sub_;                        // 激光扫描订阅
     
     // TF变换
     tf2_ros::Buffer tf_buffer_;                       // TF缓冲区
     tf2_ros::TransformListener tf_listener_;          // TF监听器
     
     // ========== 状态管理相关成员 ==========
     int current_mode_;                                // 当前工作模式（1-停止，2-跟随，3-运镜）
     bool is_executing_cinematography_;                // 是否正在执行运镜动作
     std::mutex state_mutex_;                          // 状态保护互斥锁
     
     // 检测状态标志
     bool person_detected_;                            // 是否检测到目标人物
     bool pose_received_;                              // 是否收到机器人位姿
     bool map_received_;                               // 是否收到地图数据
     bool arm_initialized_;                            // MoveIt是否初始化成功
     bool pending_cinematography_start_;               // 是否有待执行的运镜任务
     
     // ========== 目标跟踪相关成员 ==========
     geometry_msgs::PointStamped target_person_position_;  // 目标人物在相机坐标系中的位置
     ros::Time last_person_detection_time_;                // 上次检测到人的时间
     ros::Time last_person_check_time_;                    // 上次检查人物是否静止的时间
     geometry_msgs::Point last_person_map_pos_;            // 人物在地图中的上一个位置
     bool is_person_stationary_;                           // 目标是否静止（已弃用）
 
     // ========== 机器人状态相关成员 ==========
     geometry_msgs::PoseStamped current_robot_pose_;       // 机器人当前位姿（地图坐标系）
     nav_msgs::OccupancyGrid map_data_;                   // 占据栅格地图数据
     sensor_msgs::LaserScan current_scan_;                 // 当前激光扫描数据
 
     // ========== 运动控制参数 ==========
     double motion_duration_;                              // 运镜持续时间（秒）
     double circle_radius_;                                // 圆弧运动半径（米）
     double base_speed_;                                   // 基础移动速度（米/秒）
     double joint4_ground_angle_;                          // 第4关节相对地面角度（弧度）
     double arc_speed_;                                    // 弧形运动速度（米/秒）
     
     // PD控制器参数（用于跟随模式）
     double Kp_linear_, Kd_linear_;                        // 线速度PD参数
     double Kp_angular_, Kd_angular_;                      // 角速度PD参数
     double target_distance_;                              // 目标跟随距离（米）
 
     // ========== 高级功能相关成员 ==========
     CinematographyMode current_cinematography_mode_;      // 当前选定的运镜模式
     EnvironmentAnalysis environment_analysis_;            // 环境分析结果
     
     // MoveIt相关
     std::unique_ptr<moveit::planning_interface::MoveGroupInterface> arm_group_;  // MoveIt控制组
     std::vector<trajectory_msgs::JointTrajectoryPoint> arm_trajectory_;         // 机械臂轨迹点
     std::vector<double> start_joints_;                                         // 机械臂起始关节角度
     std::vector<double> end_joints_;                                           // 机械臂结束关节角度
 
     // ========== 初始化函数 ==========
     /**
      * @brief 初始化ROS通信接口
      * 设置所有发布器和订阅器
      */
     void initializeROS() {
         // 初始化发布器
         cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
         joint_pub_ = nh_.advertise<sensor_msgs::JointState>("/arm_teleop", 10);
         path_pub_ = nh_.advertise<nav_msgs::Path>("/circular_path", 10);
         marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/circular_markers", 10);
         mode_pub_ = nh_.advertise<std_msgs::Int8>("/mode", 1, true); // Latched发布器，保持最后状态
 
         // 初始化订阅器
         mode_sub_ = nh_.subscribe("/mode", 1, &AdvancedCinematography::modeCallback, this);
         bodyposture_sub_ = nh_.subscribe("/body_posture", 1, &AdvancedCinematography::bodyPostureCallback, this);
         robot_pose_sub_ = nh_.subscribe("/amcl_pose", 1, &AdvancedCinematography::robotPoseCallback, this);
         map_sub_ = nh_.subscribe("/map", 1, &AdvancedCinematography::mapCallback, this);
         scan_sub_ = nh_.subscribe("/scan", 1, &AdvancedCinematography::scanCallback, this);
     }
 
     /**
      * @brief 加载ROS参数
      * 从参数服务器或默认值加载所有配置参数
      */
     void loadParameters() {
         // 运镜参数
         nh_.param("motion_duration", motion_duration_, 30.0);        // 默认运镜30秒
         nh_.param("circle_radius", circle_radius_, 1.5);            // 默认圆弧半径1.5米
         nh_.param("base_speed", base_speed_, 0.4);                  // 默认移动速度0.4米/秒
         nh_.param("arc_speed", arc_speed_, 0.3);                    // 默认弧形速度0.3米/秒
         nh_.param("joint4_ground_angle", joint4_ground_angle_, 0.2); // 默认相机倾角0.2弧度
 
         // 跟随模式PD控制参数
         nh_.param("kp_linear", Kp_linear_, 1.0);                    // 线速度比例增益
         nh_.param("kd_linear", Kd_linear_, 0.5);                    // 线速度微分增益
         nh_.param("kp_angular", Kp_angular_, 3.0);                  // 角速度比例增益
         nh_.param("kd_angular", Kd_angular_, 1.0);                  // 角速度微分增益
         nh_.param("target_distance", target_distance_, 2.0);        // 默认跟随距离2米
     }
 
     /**
      * @brief 初始化MoveIt运动规划框架
      * 创建机械臂控制接口
      */
     void initializeMoveIt() {
         try {
             arm_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>("arm");
             arm_initialized_ = true;
             ROS_INFO("MoveIt for Advanced Cinematography initialized.");
         } catch (const std::exception& e) {
             ROS_ERROR("Failed to initialize MoveIt: %s", e.what());
             arm_initialized_ = false;
         }
     }
 
     // ========== 回调函数 ==========
     /**
      * @brief 模式切换回调函数
      * @param msg 模式消息（1-停止，2-跟随，3-运镜）
      */
     void modeCallback(const std_msgs::Int8::ConstPtr& msg) {
         std::lock_guard<std::mutex> lock(state_mutex_);
         if (msg->data != current_mode_) {
             ROS_INFO("Mode changed from %d to %d", current_mode_, msg->data);
             current_mode_ = msg->data;
             
             // 如果切换到非跟随/运镜模式，立即停止运动
             if (current_mode_ != 2 && current_mode_ != 3) {
                 cmd_vel_pub_.publish(geometry_msgs::Twist());
             }
         }
     }
 
     /**
      * @brief 人体姿态回调函数
      * @param msg 包含人体质心位置的姿态消息
      * 
      * 坐标系转换说明：
      * - Kinect相机坐标系：X向右，Y向下，Z向前
      * - ROS相机坐标系：X向前，Y向左，Z向上
      * - 需要进行坐标轴映射和符号调整
      */
     void bodyPostureCallback(const bodyreader::bodyposture::ConstPtr& msg) {
         if (msg->lock_status == 2) {  // 2表示成功锁定目标
             target_person_position_.header.frame_id = "camera_link";
             target_person_position_.header.stamp = ros::Time::now();
             
             // 坐标系转换：Kinect到ROS
             target_person_position_.point.x = msg->CenterOfMass_Z / 1000.0;  // Z轴（深度）映射到X轴，毫米转米
             target_person_position_.point.y = -msg->CenterOfMass_X / 1000.0; // X轴映射到Y轴，取反
             target_person_position_.point.z = -msg->CenterOfMass_Y / 1000.0; // Y轴映射到Z轴，取反
             
             person_detected_ = true;
             last_person_detection_time_ = ros::Time::now();
         }
     }
 
     /**
      * @brief 机器人位姿回调函数
      * @param msg AMCL定位的机器人位姿（包含协方差）
      */
     void robotPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
         current_robot_pose_.header = msg->header;
         current_robot_pose_.pose = msg->pose.pose;
         pose_received_ = true;
     }
 
     /**
      * @brief 地图回调函数
      * @param msg 占据栅格地图
      */
     void mapCallback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
         map_data_ = *msg;
         map_received_ = true;
     }
     
     /**
      * @brief 激光扫描回调函数
      * @param msg 激光雷达扫描数据
      */
     void scanCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
         current_scan_ = *msg;
     }
     
     // ========== 模式2：基础跟随功能 ==========
     /**
      * @brief 执行基础跟随逻辑
      * 使用PD控制器保持与目标的固定距离和方向
      * 
      * 控制策略：
      * 1. 距离控制：保持target_distance_的跟随距离
      * 2. 方向控制：始终面向目标人物
      * 3. 死区设置：小误差忽略，避免抖动
      */
     void executeFollowingLogic() {
         if (!person_detected_) {
             cmd_vel_pub_.publish(geometry_msgs::Twist());  // 未检测到人，停止运动
             return;
         }
 
         // 计算控制误差
         double distance_error = target_person_position_.point.x - target_distance_;  // 距离误差
         
         // 使用y/x比率近似角度误差，避免atan2在近距离的不稳定
         double angle_error_ratio = (target_person_position_.point.x > 0.1) ? 
                                   (target_person_position_.point.y / target_person_position_.point.x) : 0;
 
         // 死区处理：忽略小误差
         if (std::abs(distance_error) < 0.08) distance_error = 0;
         if (std::abs(angle_error_ratio) < 0.02) angle_error_ratio = 0;
 
         // PD控制器状态变量（静态保持）
         static double last_distance_error = 0;
         static double last_angle_error_ratio = 0;
 
         // 计算控制输出
         geometry_msgs::Twist cmd_vel;
         // 线速度PD控制
         cmd_vel.linear.x = Kp_linear_ * distance_error + 
                           Kd_linear_ * (distance_error - last_distance_error);
         // 角速度PD控制（负号是因为y轴正向在左侧）
         cmd_vel.angular.z = -(Kp_angular_ * angle_error_ratio + 
                              Kd_angular_ * (angle_error_ratio - last_angle_error_ratio));
 
         // 速度限幅，确保安全
         cmd_vel.linear.x = std::max(-0.7, std::min(0.7, cmd_vel.linear.x));   // 线速度限制±0.7m/s
         cmd_vel.angular.z = std::max(-1.5, std::min(1.5, cmd_vel.angular.z)); // 角速度限制±1.5rad/s
 
         cmd_vel_pub_.publish(cmd_vel);
 
         // 更新上一次误差
         last_distance_error = distance_error;
         last_angle_error_ratio = angle_error_ratio;
     }
 
     // ========== 模式3：高级运镜功能 ==========
     /**
      * @brief 预定位机械臂
      * 在开始运镜前，将机械臂移动到起始位置
      * 确保运镜开始时机械臂已就位
      */
     void prePositionArm() {
         if (!arm_initialized_) return;
 
         ROS_INFO("Pre-positioning arm for the shot...");
         planArmTrajectory(); // 规划轨迹，定义start_joints_
 
         if (start_joints_.empty()) {
             ROS_ERROR("Cannot pre-position arm, start_joints_ is empty.");
             return;
         }
         
         // 发布起始位置命令
         trajectory_msgs::JointTrajectoryPoint start_point;
         start_point.positions = start_joints_;
         publishArmCommand(start_point);
         
         ros::Duration(2.0).sleep(); // 等待2秒让机械臂到位
         ROS_INFO("Arm pre-positioning complete.");
     }
 
     /**
      * @brief 开始高级运镜
      * 分析环境，选择最佳运镜模式，并启动执行线程
      */
     void startAdvancedCinematography() {
         // 检查必要条件
         if (!person_detected_ || !pose_received_ || !map_received_) {
             ROS_WARN("Cannot start shot: resources not ready. Waiting...");
             return;
         }
         
         is_executing_cinematography_ = true;
         
         // 分析环境并选择最佳模式
         analyzeEnvironment();
         current_cinematography_mode_ = environment_analysis_.recommended_mode;
         
         ROS_INFO("Selected mode based on spatial analysis: %d", current_cinematography_mode_);
         
         // 预定位机械臂
         prePositionArm();
 
         // 启动运镜执行线程
         std::thread motion_thread(&AdvancedCinematography::executeShot, this);
         motion_thread.detach();
     }
 
     /**
      * @brief 执行运镜动作
      * 根据选定的模式执行相应的底盘运动和机械臂运动
      */
     void executeShot() {
         // 启动机械臂运动线程（如果已初始化）
         std::thread arm_thread;
         if (arm_initialized_) {
             arm_thread = std::thread(&AdvancedCinematography::executeArmMotion, this);
         }
 
         // 根据模式执行底盘运动
         if (current_cinematography_mode_ == LINEAR_TRACKING) {
             executeLinearTrackingDirect();
         } else if (current_cinematography_mode_ == CIRCULAR_MOTION || 
                    current_cinematography_mode_ == ORBIT_MOTION) {
             executeDynamicCircularShot();
         } else {
             executeLinearTrackingDirect(); // 默认使用线性追踪
         }
         
         // 等待机械臂运动完成
         if (arm_initialized_ && arm_thread.joinable()) {
             arm_thread.join();
         }
         
         // 完成运镜
         finishShot();
     }
 
     /**
      * @brief 完成运镜动作
      * 停止底盘运动，恢复机械臂初始位置，切换回跟随模式
      */
     void finishShot() {
         // 停止底盘运动
         cmd_vel_pub_.publish(geometry_msgs::Twist());
 
         // 平滑恢复机械臂到初始位置
         if (arm_initialized_ && !start_joints_.empty()) {
             ROS_INFO("Returning arm to initial pose...");
             const double return_duration = 2.0; // 2秒返回时间
             ros::Time return_start_time = ros::Time::now();
             ros::Rate rate(30);
 
             std::vector<double> last_pose = end_joints_.empty() ? start_joints_ : end_joints_;
 
             while(ros::ok() && (ros::Time::now() - return_start_time).toSec() < return_duration) {
                 double t = (ros::Time::now() - return_start_time).toSec() / return_duration;
                 trajectory_msgs::JointTrajectoryPoint point;
                 point.positions.resize(5);
                 
                 // 线性插值返回初始位置
                 for (int i = 0; i < 5; ++i) {
                     point.positions[i] = last_pose[i] + t * (start_joints_[i] - last_pose[i]);
                 }
                 publishArmCommand(point);
                 rate.sleep();
             }
             
             // 确保最终位置
             trajectory_msgs::JointTrajectoryPoint final_point;
             final_point.positions = start_joints_;
             publishArmCommand(final_point);
             ROS_INFO("Arm returned to initial pose.");
         }
 
         // 切换回跟随模式
         ROS_INFO("=== Advanced Shot Finished. Returning to Follow Mode. ===");
         is_executing_cinematography_ = false;
         std_msgs::Int8 mode_msg;
         mode_msg.data = 2;
         mode_pub_.publish(mode_msg);
         current_mode_ = 2;
     }
     
     /**
      * @brief 执行线性追踪运镜
      * 在保持跟踪的同时，执行前后或左右的线性运动
      */
     void executeLinearTrackingDirect() {
         ROS_INFO("Executing Dynamic Linear Tracking for %.1f seconds...", motion_duration_);
         ros::Rate rate(20);
         ros::Time start_time = ros::Time::now();
         
         // 在指定时间内执行跟随逻辑
         while(ros::ok() && is_executing_cinematography_ && 
               (ros::Time::now() - start_time).toSec() < motion_duration_) {
             executeFollowingLogic();  // 复用基础跟随逻辑
             rate.sleep();
         }
         
         ROS_INFO("Dynamic Linear Tracking finished.");
     }
 
     /**
      * @brief 规划机械臂运动轨迹
      * 生成从起始位置到结束位置的平滑轨迹
      * 使用S曲线插值确保运动平滑
      */
     void planArmTrajectory() {
         ROS_INFO("Planning arm motion...");
         const double arm_motion_duration = 10.0; // 机械臂运动持续10秒
 
         // 定义起始和结束姿态
         // 关节顺序：[旋转, 肩部, 肘部, 腕部俯仰, 腕部旋转]
         start_joints_ = {0.0, -0.65, 0.15, 0.0, 0.0};  // 较高位置（仰视角度）
         end_joints_   = {0.0, -0.45, 0.1, 0.0, 0.0};   // 较低位置（平视角度）
         
         arm_trajectory_.clear();
         int num_points = static_cast<int>(arm_motion_duration * 30); // 30Hz采样率
 
         // 生成轨迹点
         for (int i = 0; i < num_points; ++i) {
             trajectory_msgs::JointTrajectoryPoint point;
             double t = (num_points > 1) ? static_cast<double>(i) / (num_points - 1) : 1.0;
             
             // S曲线插值：3t² - 2t³，提供平滑的加减速
             double smooth_t = 3 * t * t - 2 * t * t * t;
             // S曲线导数：用于计算速度
             double smooth_t_deriv = (6 * t - 6 * t * t) / arm_motion_duration;
             
             point.positions.resize(5);
             point.velocities.resize(5);
             
             // 计算每个关节的位置和速度
             for (int j = 0; j < 5; ++j) {
                 point.positions[j] = start_joints_[j] + smooth_t * (end_joints_[j] - start_joints_[j]);
                 point.velocities[j] = smooth_t_deriv * (end_joints_[j] - start_joints_[j]);
             }
             
             point.time_from_start = ros::Duration((num_points > 1) ? 
                                                  i * arm_motion_duration / (num_points - 1) : 
                                                  arm_motion_duration);
             arm_trajectory_.push_back(point);
         }
         
         ROS_INFO("Arm trajectory planned with %zu points for %.1f seconds.", 
                  arm_trajectory_.size(), arm_motion_duration);
     }
 
     /**
      * @brief 执行机械臂运动
      * 按照规划的轨迹控制机械臂，前10秒运动，之后保持最终姿态
      */
     void executeArmMotion() {
         if (arm_trajectory_.empty()) {
             ROS_ERROR("Arm trajectory is empty, aborting arm motion.");
             return;
         }
 
         ros::Time arm_motion_start_time = ros::Time::now();
         const double arm_movement_duration = 10.0; // 实际运动时长
         ROS_INFO("Starting arm motion sequence (move for %.1fs, hold for the rest).", 
                  arm_movement_duration);
         
         ros::Rate rate(30); // 30Hz控制频率
         
         while (is_executing_cinematography_ && ros::ok()) {
             double elapsed = (ros::Time::now() - arm_motion_start_time).toSec();
             
             // 确保不超过总运镜时长
             if (elapsed >= motion_duration_) {
                 break;
             }
 
             trajectory_msgs::JointTrajectoryPoint current_point;
             
             if (elapsed < arm_movement_duration) {
                 // 前10秒：沿轨迹运动
                 if (interpolateTrajectory(elapsed, current_point)) {
                     publishArmCommand(current_point);
                 }
             } else {
                 // 10秒后：保持最终姿态
                 publishArmCommand(arm_trajectory_.back());
             }
             
             rate.sleep();
         }
         ROS_INFO("Arm motion sequence finished.");
     }
 
     /**
      * @brief 发布机械臂控制命令
      * @param point 轨迹点，包含关节位置和速度
      * 
      * 特殊处理：
      * - joint4自动补偿，保持相机相对地面的角度恒定
      * - 添加关节限位保护
      */
     void publishArmCommand(const trajectory_msgs::JointTrajectoryPoint& point) {
         double j1 = point.positions[0];  // 底座旋转
         double j2 = point.positions[1];  // 肩部
         double j3 = point.positions[2];  // 肘部
         double j5 = point.positions[4];  // 腕部旋转
 
         // 计算joint4补偿角度，保持相机角度恒定
         double accumulated_angle = j2 + j3;  // 前面关节的累积角度
         double j4_compensated = -accumulated_angle + joint4_ground_angle_;
 
         // 关节限位保护
         j4_compensated = std::max(-0.6, std::min(1.2, j4_compensated));
 
         // 构建关节状态消息
         sensor_msgs::JointState joint_state;
         joint_state.header.stamp = ros::Time::now();
         joint_state.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
         joint_state.position = {j1, j2, j3, j4_compensated, j5, 0.0};  // joint6不使用
         
         // 如果有速度信息，一并发布（提供更平滑的控制）
         if (!point.velocities.empty()) {
             joint_state.velocity = {point.velocities[0], point.velocities[1], 
                                   point.velocities[2], 0.0, point.velocities[4], 0.0};
         }
         
         joint_pub_.publish(joint_state);
     }
     
     /**
      * @brief 执行动态圆弧运镜
      * 使用麦克纳姆轮的全向移动能力，围绕目标做弧形轨迹
      * 
      * 控制策略：
      * 1. 保持与目标的固定半径（circle_radius_）
      * 2. 横向移动产生弧形轨迹
      * 3. 始终面向目标
      */
     void executeDynamicCircularShot() {
         ROS_INFO("Executing Corrected Dynamic Circular Shot...");
         ros::Rate rate(20);
         ros::Time start_time = ros::Time::now();
 
         while(ros::ok() && (ros::Time::now() - start_time).toSec() < motion_duration_) {
             if (!person_detected_ || !pose_received_) {
                 cmd_vel_pub_.publish(geometry_msgs::Twist());
                 rate.sleep();
                 continue;
             }
 
             // 将目标位置转换到地图坐标系
             geometry_msgs::PointStamped person_map_pos;
             try {
                 geometry_msgs::TransformStamped transform = 
                     tf_buffer_.lookupTransform("map", target_person_position_.header.frame_id, 
                                              ros::Time(0), ros::Duration(0.2));
                 tf2::doTransform(target_person_position_, person_map_pos, transform);
             } catch (tf2::TransformException& ex) {
                 ROS_WARN("TF failed in circular shot: %s", ex.what());
                 rate.sleep();
                 continue;
             }
             
             // 计算控制变量
             double dist_to_person = std::hypot(person_map_pos.point.x - current_robot_pose_.pose.position.x,
                                              person_map_pos.point.y - current_robot_pose_.pose.position.y);
             double target_yaw = atan2(person_map_pos.point.y - current_robot_pose_.pose.position.y,
                                     person_map_pos.point.x - current_robot_pose_.pose.position.x);
             double robot_yaw = tf2::getYaw(current_robot_pose_.pose.orientation);
             
             // 计算误差
             double distance_error = dist_to_person - circle_radius_;          // 半径误差
             double angle_error_to_person = angles::normalize_angle(target_yaw - robot_yaw);  // 朝向误差
 
             geometry_msgs::Twist cmd_vel;
 
             // 前后运动：P控制器保持半径
             double Kp_radius = 1.0;
             cmd_vel.linear.x = Kp_radius * distance_error;
 
             // 横向运动：恒定速度产生弧形轨迹
             cmd_vel.linear.y = arc_speed_;
 
             // 旋转运动：P控制器保持面向目标
             double Kp_angle = 2.5;
             cmd_vel.angular.z = -Kp_angle * angle_error_to_person;
 
             // 速度限幅
             cmd_vel.linear.x = std::max(-0.5, std::min(0.5, cmd_vel.linear.x));
             cmd_vel.linear.y = std::max(-0.5, std::min(0.5, cmd_vel.linear.y));
             cmd_vel.angular.z = std::max(-1.5, std::min(1.5, cmd_vel.angular.z));
 
             cmd_vel_pub_.publish(cmd_vel);
             rate.sleep();
         }
     }
     
     // ========== 环境分析功能 ==========
     /**
      * @brief 分析周围环境
      * 基于地图和传感器数据，评估可用空间并推荐最佳运镜模式
      */
     void analyzeEnvironment() {
         if (!map_received_ || !pose_received_) return;
         
         ROS_INFO("Analyzing environment for optimal cinematography...");
         
         // 将机器人位置转换为栅格坐标
         int robot_x_grid = (current_robot_pose_.pose.position.x - map_data_.info.origin.position.x) 
                           / map_data_.info.resolution;
         int robot_y_grid = (current_robot_pose_.pose.position.y - map_data_.info.origin.position.y) 
                           / map_data_.info.resolution;
 
         // 分析四个方向的可用空间
         environment_analysis_.available_space_front = analyzeDirectionalSpace(robot_x_grid, robot_y_grid, 0.0);
         environment_analysis_.available_space_back = analyzeDirectionalSpace(robot_x_grid, robot_y_grid, M_PI);
         environment_analysis_.available_space_left = analyzeDirectionalSpace(robot_x_grid, robot_y_grid, M_PI/2);
         environment_analysis_.available_space_right = analyzeDirectionalSpace(robot_x_grid, robot_y_grid, -M_PI/2);
 
         // 计算房间尺寸
         calculateRoomDimensions();
 
         // 判断空间类型
         environment_analysis_.has_circular_space = 
             (environment_analysis_.available_space_front > 2.0 && 
              environment_analysis_.available_space_back > 2.0 && 
              environment_analysis_.available_space_left > 2.0 && 
              environment_analysis_.available_space_right > 2.0);
              
         environment_analysis_.has_linear_space = 
             (environment_analysis_.available_space_front > 3.0 || 
              environment_analysis_.available_space_back > 3.0 || 
              environment_analysis_.available_space_left > 3.0 || 
              environment_analysis_.available_space_right > 3.0);
         
         // 选择最佳模式
         selectOptimalCinematographyMode();
 
         ROS_INFO("Environment analysis complete: Front: %.1fm, Back: %.1fm, Left: %.1fm, Right: %.1fm", 
                  environment_analysis_.available_space_front, 
                  environment_analysis_.available_space_back, 
                  environment_analysis_.available_space_left, 
                  environment_analysis_.available_space_right);
         ROS_INFO("Circular space: %s, Linear space: %s", 
                  environment_analysis_.has_circular_space ? "Yes" : "No", 
                  environment_analysis_.has_linear_space ? "Yes" : "No");
         ROS_INFO("Recommended mode: %d", environment_analysis_.recommended_mode);
     }
 
     /**
      * @brief 分析特定方向的可用空间
      * @param robot_x 机器人在栅格地图中的X坐标
      * @param robot_y 机器人在栅格地图中的Y坐标
      * @param direction 分析方向（弧度）
      * @return 该方向上的可用距离（米）
      */
     double analyzeDirectionalSpace(int robot_x, int robot_y, double direction) {
         double max_distance = 0.0;
         double step_size = map_data_.info.resolution;
         
         // 沿指定方向逐步检查，直到遇到障碍物或边界
         for (double distance = 0.0; distance < 10.0; distance += step_size) {
             int check_x = robot_x + static_cast<int>(distance * cos(direction) / map_data_.info.resolution);
             int check_y = robot_y + static_cast<int>(distance * sin(direction) / map_data_.info.resolution);
             
             // 边界检查
             if (check_x < 0 || check_x >= (int)map_data_.info.width || 
                 check_y < 0 || check_y >= (int)map_data_.info.height) {
                 break;
             }
             
             // 障碍物检查（占据概率>50表示有障碍）
             int index = check_y * map_data_.info.width + check_x;
             if (index >= 0 && index < (int)map_data_.data.size()) {
                 if (map_data_.data[index] > 50) break;
                 max_distance = distance;
             }
         }
         return max_distance;
     }
 
     /**
      * @brief 计算房间尺寸
      * 基于四个方向的可用空间估算房间大小
      */
     void calculateRoomDimensions() {
         environment_analysis_.room_width = environment_analysis_.available_space_left + 
                                           environment_analysis_.available_space_right;
         environment_analysis_.room_length = environment_analysis_.available_space_front + 
                                            environment_analysis_.available_space_back;
     }
 
     /**
      * @brief 选择最佳运镜模式
      * 根据空间分析结果推荐合适的拍摄模式
      */
     void selectOptimalCinematographyMode() {
         if (environment_analysis_.has_circular_space) {
             // 空间充足，推荐圆弧运动
             environment_analysis_.recommended_mode = CIRCULAR_MOTION;
         } else if (environment_analysis_.has_linear_space) {
             // 有线性空间，推荐线性追踪
             environment_analysis_.recommended_mode = LINEAR_TRACKING;
         } else {
             // 空间受限，使用纵深追踪
             environment_analysis_.recommended_mode = DEPTH_TRACKING;
         }
     }
 
     /**
      * @brief 轨迹插值函数
      * @param elapsed_time 已经过的时间（秒）
      * @param result 输出的插值结果
      * @return 是否成功插值
      * 
      * 在轨迹点之间进行线性插值，生成平滑的运动
      */
     bool interpolateTrajectory(double elapsed_time, trajectory_msgs::JointTrajectoryPoint& result) {
         if (arm_trajectory_.empty()) return false;
         
         // 如果超过轨迹时长，返回最后一个点
         if (elapsed_time >= arm_trajectory_.back().time_from_start.toSec()) {
             result = arm_trajectory_.back();
             return true;
         }
         
         // 查找插值区间
         for (size_t i = 0; i < arm_trajectory_.size() - 1; ++i) {
             double t1 = arm_trajectory_[i].time_from_start.toSec();
             double t2 = arm_trajectory_[i+1].time_from_start.toSec();
             
             if (elapsed_time >= t1 && elapsed_time <= t2) {
                 // 计算插值系数
                 double alpha = (t2 > t1) ? (elapsed_time - t1) / (t2 - t1) : 0.0;
                 
                 result.positions.resize(5);
                 result.velocities.resize(5);
                 
                 // 对每个关节进行插值
                 for(int j = 0; j < 5; ++j) {
                     // 位置插值
                     result.positions[j] = arm_trajectory_[i].positions[j] + 
                                         alpha * (arm_trajectory_[i+1].positions[j] - 
                                                arm_trajectory_[i].positions[j]);
                     
                     // 速度插值（如果有速度数据）
                     if (!arm_trajectory_[i].velocities.empty() && 
                         !arm_trajectory_[i+1].velocities.empty()) {
                         result.velocities[j] = arm_trajectory_[i].velocities[j] + 
                                              alpha * (arm_trajectory_[i+1].velocities[j] - 
                                                     arm_trajectory_[i].velocities[j]);
                     }
                 }
                 return true;
             }
         }
         return false;
     }
 };
 
 /**
  * @brief 主函数
  * 初始化ROS节点并启动摄影控制系统
  */
 int main(int argc, char** argv) {
     ros::init(argc, argv, "advanced_cinematography");
     AdvancedCinematography controller;
     controller.run();
     return 0;
 }