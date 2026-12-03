#include "single_motor_controller.h"
#include <pluginlib/class_list_macros.hpp>
#include <boost/bind.hpp>
#include <algorithm>

namespace motor_test
{

    bool SingleMotorController::init(
        hardware_interface::EffortJointInterface* effort,
        ros::NodeHandle& root_nh,
        ros::NodeHandle& nh)
    {
        joint = effort->getHandle("left_front_wheel_joint");

        max_speed = nh.param("max_speed", 20.0);

        pid_server = new dynamic_reconfigure::Server<
            motor_test::SingleMotorConfig>(nh);

        dynamic_reconfigure::Server<
            motor_test::SingleMotorConfig>::CallbackType cb;

        cb = boost::bind(&SingleMotorController::pidCallback, this, _1, _2);
        pid_server->setCallback(cb);

        cmd_sub = nh.subscribe<std_msgs::Float64>(
            "command", 1,
            &SingleMotorController::cmdCallback, this);

        ROS_INFO("SingleMotorController started");
        return true;
    }

    void SingleMotorController::cmdCallback(
        const std_msgs::Float64::ConstPtr& msg)
    {
        target = msg->data;
    }

    void SingleMotorController::pidCallback(
        motor_test::SingleMotorConfig& cfg,
        uint32_t level)
    {
        (void)level;
        pid.initPid(cfg.p, cfg.i, cfg.d,
                    cfg.i_clamp, -cfg.i_clamp);
    }

    void SingleMotorController::update(
        const ros::Time& time,
        const ros::Duration& dt)
    {
        (void)time;

        double target_clamped = target;

        if (target_clamped > max_speed)
            target_clamped = max_speed;
        if (target_clamped < -max_speed)
            target_clamped = -max_speed;

        double error = target_clamped - joint.getVelocity();
        double effort = pid.computeCommand(error, dt);

        joint.setCommand(effort);
    }

}  // namespace motor_test

PLUGINLIB_EXPORT_CLASS(
    motor_test::SingleMotorController,
    controller_interface::ControllerBase);