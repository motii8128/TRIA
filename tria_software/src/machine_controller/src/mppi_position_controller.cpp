#include "machine_controller/mppi_position_controller.hpp"

namespace machine_controller
{
    MppiPositionController::MppiPositionController() : rclcpp::Node("mppi_position_controller")
    {
        MotorParams motor_param;
        MppiParams mppi_param;

        gear_ratio_ = this->declare_parameter("gear_ratio", 36.0);

        motor_param.b = this->declare_parameter("motor.b", 0.0868);
        motor_param.j = this->declare_parameter("motor.j", 0.0868 * 0.05278);
        motor_param.coulomb = this->declare_parameter("motor.coulomb", 0.02);
        motor_param.coulomb_eps = this->declare_parameter("motor.coulomb_eps", 0.5);
        motor_param.i_max = this->declare_parameter("motor.i_max", 5.6);
        motor_param.omega_max = this->declare_parameter("motor.omega_max", 500.0) * RPM_TO_RADIAN;
        motor_param.kt = this->declare_parameter("motor.Kt", 0.18);

        mppi_param.accel_weight = this->declare_parameter("mppi.accel_weight", 0.01);
        mppi_param.dt = this->declare_parameter("mppi.dt", 0.01);
        mppi_param.horizon = this->declare_parameter("mppi.horizon", 100);
        mppi_param.i_max = motor_param.i_max;
        mppi_param.lambda = this->declare_parameter("mppi.lambda", 1.0);
        mppi_param.max_position = this->declare_parameter("mppi.max_position", 1.0) * 2.0 * M_PI / gear_ratio_;
        mppi_param.min_position = this->declare_parameter("mppi.min_position", -1.0) * 2.0 * M_PI / gear_ratio_;
        mppi_param.num_samples = this->declare_parameter("mppi.num_samples", 100);
        mppi_param.over_position_weight = this->declare_parameter("mppi.over_position_weight", 1000.0);
        mppi_param.sigma = this->declare_parameter("mppi.sigma", 1.0);
        mppi_param.stage_goal_weight = this->declare_parameter("mppi.stage_goal_weight", 10.0);
        mppi_param.stage_velocity_weight = this->declare_parameter("mppi.stage_velocity_weight", 0.0);
        mppi_param.terminal_goal_weight = this->declare_parameter("mppi.terminal_goal_weight", 100.0);
        mppi_param.terminal_velocity_weight =this->declare_parameter("mppi.terminal_velocity_weight", 10.0);

        t_load_ = this->declare_parameter("t_load", 0.0);
        lpf_alpha_ = this->declare_parameter("lpf_alpha", 0.7);
        goal_threshold_ = this->declare_parameter("goal_threshold", 1.0);
        last_output_ = 0.0;

        mppi_ = std::make_shared<MotorMppi>(motor_param, mppi_param);

        motor_feedback_ = nullptr;
        target_position_ = 0.0;

        target_current_publisher_ = this->create_publisher<std_msgs::msg::Int16>("/target_current", rclcpp::SystemDefaultsQoS());

        using std::placeholders::_1;

        using namespace std::chrono_literals;
        timer_ = this->create_wall_timer(1ms, std::bind(&MppiPositionController::timer_callback, this));


        motor_feedback_subscriber_ = this->create_subscription<tria_msgs::msg::MotorFeedback>(
            "/feedback",
            rclcpp::SystemDefaultsQoS(),
            std::bind(&MppiPositionController::motor_feedback_callback, this, _1)
        );

        action_server_ = rclcpp_action::create_server<MachineAction>(
            this,
            "machine_action",
            std::bind(&MppiPositionController::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&MppiPositionController::handle_cancel, this, std::placeholders::_1),
            std::bind(&MppiPositionController::handle_accepted, this, std::placeholders::_1)
        );

        active_goal_handle_ = nullptr;
        last_time_ = this->now();
        RCLCPP_INFO(this->get_logger(), "%sを起動しました", this->get_name());
    }

    void MppiPositionController::timer_callback()
    {
        // センサーの値が来てないなら制御を行わない
        if(motor_feedback_ == nullptr) return;

        const auto now_time = this->now();
        // const auto dt = (now_time - last_time_).seconds();

        const auto now_position = motor_feedback_->position;
        const auto abs_error = std::abs(target_position_ - now_position);

        // アクティブなGoalがない場合は電流０で待機
        if(active_goal_handle_ == nullptr || !active_goal_handle_->is_active())
        {
            auto current_msg = std_msgs::msg::Int16();
            current_msg.data = 0;
            target_current_publisher_->publish(current_msg);
            return;
        }

        // Goal判定
        if(abs_error < goal_threshold_)
        {
            auto current_msg = std_msgs::msg::Int16();
            current_msg.data = 0;
            target_current_publisher_->publish(current_msg);

            auto result = std::make_shared<MachineAction::Result>();
            result->error = abs_error;
            active_goal_handle_->succeed(result);
            active_goal_handle_ = nullptr;

            RCLCPP_INFO(this->get_logger(), "制御完了 誤差:%.4f", abs_error);

            return;
        }

        auto feedback = std::make_shared<MachineAction::Feedback>();
        feedback->now_error = abs_error;
        active_goal_handle_->publish_feedback(feedback);

        MotorState x0;
        x0.position = motor_feedback_->position * 2.0 * M_PI / gear_ratio_; // モーターの位置を軸先の位置に変換するためにギア比で割る
        // モーターの回転速度を軸先の速度に変換するためにギア比で割る
        x0.velocity = motor_feedback_->rpm * RPM_TO_RADIAN / gear_ratio_;

        const auto mppi_output = mppi_->compute(x0, t_load_);

        const auto output = low_path_filter(mppi_output * 1000.0, last_output_, lpf_alpha_);
        last_output_ = output;

        auto current_msg = std_msgs::msg::Int16();
        current_msg.data = static_cast<int16_t>(std::llround(output));
        target_current_publisher_->publish(current_msg);
    }

    
    void MppiPositionController::motor_feedback_callback(const tria_msgs::msg::MotorFeedback::SharedPtr msg)
    {
        motor_feedback_ = msg;
    }

    // Goalを受信した際に呼び出される
    rclcpp_action::GoalResponse MppiPositionController::handle_goal(
        const rclcpp_action::GoalUUID & /*uuid*/,
        std::shared_ptr<const MachineAction::Goal> goal
    )
    {
        if (!std::isfinite(goal->target_position)) {
            RCLCPP_WARN(this->get_logger(), "意味不明な目標位置なのでGoalを棄却しました");
            return rclcpp_action::GoalResponse::REJECT;
        }

        auto target = goal->target_position * 2.0 * M_PI / gear_ratio_; // モーターの位置を軸先の位置に変換するためにギア比で割る
        auto params = mppi_->get_mppi_params();
        if(target > params.max_position || target < params.min_position)
        {
            RCLCPP_WARN(this->get_logger(), "目標位置が制約を超えているのでGoalを棄却しました");
            return rclcpp_action::GoalResponse::REJECT;
        }
        
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    // GoalをAcceptした際に呼び出される
    void MppiPositionController::handle_accepted(const std::shared_ptr<GoalHandleMachine> goal_handle)
    {
        active_goal_handle_ = goal_handle;
        target_position_ = active_goal_handle_->get_goal()->target_position;
        target_position_ *= 2.0 * M_PI / gear_ratio_; // モーターの位置を軸先の位置に変換するためにギア比で割る

        const auto params = mppi_->get_mppi_params();
        if(target_position_ > params.max_position || target_position_ < params.min_position)
        {
            RCLCPP_WARN(this->get_logger(), "目標位置が制約を超えているのでGoalを棄却しました");
            auto result = std::make_shared<MachineAction::Result>();
            result->error = 100.0;
            active_goal_handle_->canceled(result);
            active_goal_handle_ = nullptr;
            return;
        }

        mppi_->reset();
        mppi_->set_goal(target_position_);

        RCLCPP_INFO(this->get_logger(), "新たな目標位置を取得しました: %.4f", target_position_);
    }

    // キャンセルを受信したら呼び出される
    rclcpp_action::CancelResponse MppiPositionController::handle_cancel(const std::shared_ptr<GoalHandleMachine>)
    {
        RCLCPP_INFO(this->get_logger(), "キャンセルのリクエストを受け付けました");
        auto result = std::make_shared<MachineAction::Result>();
        result->error = 100.0;
        active_goal_handle_->canceled(result);
        active_goal_handle_ = nullptr;
        return rclcpp_action::CancelResponse::ACCEPT;
    }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<machine_controller::MppiPositionController>());
  rclcpp::shutdown();
  return 0;
}