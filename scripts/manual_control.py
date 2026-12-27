#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
import sys

class ManualControl:
    def __init__(self):
        rospy.init_node('manual_control', anonymous=True)
        
        # 发布器
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.arm_pub = rospy.Publisher('/arm_teleop', JointState, queue_size=1)
        
        # 当前状态
        self.base_twist = Twist()
        self.arm_positions = [0.0, 0.0, 0.0, 1.57, 0.0, 0.0]  # 6个关节的位置
        
        print("手动控制启动成功！")
        print("可用命令：")
        print("底盘控制：")
        print("  w/s - 前进/后退")
        print("  a/d - 左移/右移") 
        print("  q/e - 左转/右转")
        print("  space - 停止底盘")
        print("机械臂控制：")
        print("  1-6 + 数字 - 设置关节角度（例如：1 0.5）")
        print("  home - 机械臂回到初始位置")
        print("  stop - 停止所有运动")
        print("  quit - 退出程序")
        print("=" * 50)
        
    def publish_base_cmd(self):
        """发布底盘控制命令"""
        self.cmd_vel_pub.publish(self.base_twist)
        
    def publish_arm_cmd(self):
        """发布机械臂控制命令"""
        joint_cmd = JointState()
        joint_cmd.header.stamp = rospy.Time.now()
        joint_cmd.name = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        joint_cmd.position = self.arm_positions
        joint_cmd.velocity = [0.0] * 6
        joint_cmd.effort = [0.0] * 6
        
        self.arm_pub.publish(joint_cmd)
        
    def stop_all(self):
        """停止所有运动"""
        self.base_twist = Twist()  # 全零
        self.publish_base_cmd()
        print("所有运动已停止")
        
    def arm_home(self):
        """机械臂回到初始位置"""
        self.arm_positions = [0.0, 0.0, 0.0, 1.57, 0.0, 0.0]
        self.publish_arm_cmd()
        print("机械臂回到初始位置")
        
    def process_command(self, cmd):
        """处理用户输入的命令"""
        cmd = cmd.strip().lower()
        
        if cmd == 'quit' or cmd == 'q':
            return False
            
        elif cmd == 'w':
            self.base_twist.linear.x = 0.2
            self.base_twist.linear.y = 0.0
            self.base_twist.angular.z = 0.0
            self.publish_base_cmd()
            print("底盘前进")
            
        elif cmd == 's':
            self.base_twist.linear.x = -0.2
            self.base_twist.linear.y = 0.0
            self.base_twist.angular.z = 0.0
            self.publish_base_cmd()
            print("底盘后退")
            
        elif cmd == 'a':
            self.base_twist.linear.x = 0.0
            self.base_twist.linear.y = 0.2
            self.base_twist.angular.z = 0.0
            self.publish_base_cmd()
            print("底盘左移")
            
        elif cmd == 'd':
            self.base_twist.linear.x = 0.0
            self.base_twist.linear.y = -0.2
            self.base_twist.angular.z = 0.0
            self.publish_base_cmd()
            print("底盘右移")
            
        elif cmd == 'q':
            self.base_twist.linear.x = 0.0
            self.base_twist.linear.y = 0.0
            self.base_twist.angular.z = 0.5
            self.publish_base_cmd()
            print("底盘左转")
            
        elif cmd == 'e':
            self.base_twist.linear.x = 0.0
            self.base_twist.linear.y = 0.0
            self.base_twist.angular.z = -0.5
            self.publish_base_cmd()
            print("底盘右转")
            
        elif cmd == ' ' or cmd == 'space':
            self.base_twist = Twist()
            self.publish_base_cmd()
            print("底盘停止")
            
        elif cmd == 'stop':
            self.stop_all()
            
        elif cmd == 'home':
            self.arm_home()
            
        elif len(cmd.split()) == 2:
            # 处理关节控制命令，如 "1 0.5"
            try:
                parts = cmd.split()
                joint_num = int(parts[0])
                angle = float(parts[1])
                
                if 1 <= joint_num <= 6:
                    self.arm_positions[joint_num-1] = angle
                    self.publish_arm_cmd()
                    print(f"关节{joint_num}设置为{angle}弧度")
                else:
                    print("关节编号必须在1-6之间")
            except ValueError:
                print("命令格式错误，请使用：关节编号 角度值")
                
        else:
            print("未知命令，请输入help查看帮助")
            
        return True
        
    def run(self):
        """主循环"""
        try:
            while not rospy.is_shutdown():
                try:
                    cmd = input("请输入命令 (quit退出): ")
                    if not self.process_command(cmd):
                        break
                except KeyboardInterrupt:
                    print("\n检测到Ctrl+C，正在退出...")
                    break
                except EOFError:
                    print("\n输入结束，正在退出...")
                    break
                    
        finally:
            # 退出前停止所有运动
            self.stop_all()
            print("手动控制已退出")

if __name__ == '__main__':
    try:
        controller = ManualControl()
        controller.run()
    except rospy.ROSInterruptException:
        print("ROS节点被中断")
    except Exception as e:
        print(f"程序出错: {e}") 