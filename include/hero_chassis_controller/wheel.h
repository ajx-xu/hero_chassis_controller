#pragma once

#include <ros/ros.h>
#include <control_toolbox/pid.h>
#include <hardware_interface/joint_command_interface.h>
#include <std_msgs/Float64.h>

namespace hero_chassis_controller {

    class Wheel {
    public:
        Wheel() = default;

        // 初始化：绑定硬件接口，读取PID参数
        bool init(hardware_interface::JointHandle joint_handle,
                  const ros::NodeHandle& controller_nh,
                  const std::string& wheel_name) {
            joint_handle_ = joint_handle;


            nh_ =ros::NodeHandle(controller_nh, wheel_name);
            target_vel_pub_ =nh_.advertise<std_msgs::Float64>("/motor_target_vel", 10);


            // 初始化该轮子的 PID (从 yaml 文件读取该轮子的独立参数)
            if (!pid_.init(ros::NodeHandle(controller_nh, wheel_name))) {
                ROS_ERROR("Failed to initialize PID for %s", wheel_name.c_str());
                return false;
            }
            target_velocity_ = 0.0;
            return true;
        }

        // 设置期望速度
        void setTargetVelocity(double vel) {
            target_velocity_ = vel;
        }

        // 核心执行函数
        void update(const ros::Duration& period) {
            double current_vel = joint_handle_.getVelocity();
            double effort_cmd = pid_.computeCommand(target_velocity_ - current_vel, period);
            joint_handle_.setCommand(effort_cmd);  // 写的是 effort

            std_msgs::Float64 target_msg;
            target_msg.data = target_velocity_;
            target_vel_pub_.publish(target_msg);

            ROS_INFO_STREAM_THROTTLE(0.5, "target=" << target_velocity_ << " current=" << current_vel << " effort=" << effort_cmd);

        }

        void stop() {
            target_velocity_ = 0.0;
            joint_handle_.setCommand(0.0);
        }
        double getVelocity() const {
            return joint_handle_.getVelocity();
        }
        // 新增：用于动态更新 PID 参数
        // 新增：用于动态更新 PID 参数
        void setPID(double p, double i, double d) {
            // 强制重置 PID 参数（p, i, d, i_max, i_min）
            pid_.setGains(p, i, d, 0.1, -0.1);
        }
    private:
        hardware_interface::JointHandle joint_handle_;
        control_toolbox::Pid pid_;
        double target_velocity_ = 0.0;


        ros::Publisher target_vel_pub_;
        ros::NodeHandle nh_;
    };

} // namespace hero_chassis_controller
