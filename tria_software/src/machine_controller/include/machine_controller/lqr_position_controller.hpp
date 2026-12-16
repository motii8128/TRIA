#ifndef LQR_POSITION_CONTROLLER_HPP_
#define LQR_POSITION_CONTROLLER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <std_msgs/msg/int16.hpp>
#include <tria_msgs/msg/motor_feedback.hpp>
#include <tria_auto_msgs/action/machine.hpp>

#include <chrono>
#include <memory>

#include "lqr_utils.hpp"

namespace machine_controller
{
    using MachineAction = tria_auto_msgs::action::Machine;
    using GoalHandleMachine = rclcpp_action::ServerGoalHandle<MachineAction>;

    /// @brief M2006 P36 を LQR で位置制御するノード
    ///  入力: /feedback (MotorFeedback: position=ロータ回転数[rev], rpm=ロータ回転速度[rpm])
    ///  出力: /target_current (Int16: C610 の電流指令 -10000〜10000 = -10A〜10A)
    ///  目標: machine_action (target_position はロータ回転数[rev])
    class LqrPositionController : public rclcpp::Node
    {
        public:
        LqrPositionController();

        void motor_feedback_callback(const tria_msgs::msg::MotorFeedback::SharedPtr msg);
        void timer_callback();

        rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &, std::shared_ptr<const MachineAction::Goal> goal);
        rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleMachine>);
        void handle_accepted(const std::shared_ptr<GoalHandleMachine> goal_handle);

        private:
        // ロータ回転数[rev] -> 出力軸角度[rad]
        double rev_to_rad(double rev) const { return rev * 2.0 * M_PI / gear_ratio_; }
        // ロータ回転速度[rpm] -> 出力軸角速度[rad/s]
        double rpm_to_rad_s(double rpm) const { return rpm * 2.0 * M_PI / 60.0 / gear_ratio_; }
        // 出力軸角度[rad] -> ロータ回転数[rev]
        double rad_to_rev(double rad) const { return rad * gear_ratio_ / (2.0 * M_PI); }

        void publish_current(double current_a);

        std::shared_ptr<GoalHandleMachine> active_goal_handle_;
        rclcpp_action::Server<MachineAction>::SharedPtr action_server_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Subscription<tria_msgs::msg::MotorFeedback>::SharedPtr motor_feedback_subscriber_;
        rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr target_current_publisher_;

        std::unique_ptr<lqr::LqrController> lqr_;
        lqr::TrapezoidalProfile profile_;

        tria_msgs::msg::MotorFeedback::SharedPtr motor_feedback_;
        rclcpp::Time last_feedback_time_;
        rclcpp::Time profile_start_time_;

        double gear_ratio_;
        double max_velocity_;       // 出力軸 [rad/s]
        double max_acceleration_;   // 出力軸 [rad/s²]
        double goal_threshold_;     // ロータ回転数 [rev]
        double feedback_timeout_;   // [s]
        double current_scale_;      // 1A あたりの指令値
        bool hold_position_;        // ゴール到達後も位置を保持するか
        bool has_target_;           // 保持すべき目標があるか
        double target_position_;    // 出力軸 [rad]
    };
}

#endif
