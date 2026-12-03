//
// Created by kang on 2026/11/29.
//
#pragma once

#include <ros/ros.h>
#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>
#include <control_toolbox/pid.h>
#include <std_msgs/Float64.h>
#include <dynamic_reconfigure/server.h>
#include <motor_test/SingleMotorConfig.h>

namespace motor_test
{

    class SingleMotorController
      : public controller_interface::Controller<
            hardware_interface::EffortJointInterface>
    {
    public:
        bool init(hardware_interface::EffortJointInterface* effort,
                  ros::NodeHandle& root_nh,
                  ros::NodeHandle& nh) override;

        void update(const ros::Time& time,
                    const ros::Duration& dt) override;

        ~SingleMotorController() override
        {
            delete pid_server;
        }

    private:
        void cmdCallback(const std_msgs::Float64::ConstPtr& msg);

        void pidCallback(
            motor_test::SingleMotorConfig& cfg,
            uint32_t level);

        hardware_interface::JointHandle joint;
        control_toolbox::Pid pid;
        ros::Subscriber cmd_sub;

        dynamic_reconfigure::Server<
            motor_test::SingleMotorConfig>* pid_server = nullptr;

        double target = 0.0;
        double max_speed = 10.0;
        double max_effort = 1.0;
    };

}  // namespace motor_test