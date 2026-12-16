#include "machine_controller/lqr_position_controller.hpp"

namespace machine_controller
{
    LqrPositionController::LqrPositionController() : rclcpp::Node("lqr_position_controller")
    {
        lqr::MotorParams motor;
        lqr::LqrWeights weights;

        // モーターモデル（出力軸基準）
        gear_ratio_ = this->declare_parameter("gear_ratio", 36.0);
        motor.kt = this->declare_parameter("motor.Kt", 0.18);
        motor.j = this->declare_parameter("motor.j", 0.0868 * 0.05278);
        motor.b = this->declare_parameter("motor.b", 0.0868);
        motor.i_max = this->declare_parameter("motor.i_max", 5.6);

        // LQR の重み
        weights.q_position = this->declare_parameter("lqr.q_position", 100.0);
        weights.q_velocity = this->declare_parameter("lqr.q_velocity", 1.0);
        weights.q_integral = this->declare_parameter("lqr.q_integral", 100.0);
        weights.r_current = this->declare_parameter("lqr.r_current", 1.0);
        const auto max_integral = this->declare_parameter("lqr.max_integral", 1.0);

        // 目標軌道（出力軸 rpm と rad/s² で指定）
        max_velocity_ = this->declare_parameter("profile.max_velocity_rpm", 300.0) * 2.0 * M_PI / 60.0;
        max_acceleration_ = this->declare_parameter("profile.max_acceleration", 100.0);

        const auto control_period_ms = this->declare_parameter("control_period_ms", 1);
        goal_threshold_ = this->declare_parameter("goal_threshold", 1.0);
        feedback_timeout_ = this->declare_parameter("feedback_timeout_ms", 100) / 1000.0;
        current_scale_ = this->declare_parameter("current_scale", 1000.0);
        hold_position_ = this->declare_parameter("hold_position", true);

        const double dt = control_period_ms / 1000.0;
        lqr_ = std::make_unique<lqr::LqrController>(motor, weights, dt, max_integral);

        const auto& K = lqr_->gain();
        RCLCPP_INFO(this->get_logger(), "LQRゲイン K = [%.4f, %.4f, %.4f] (dt=%.4f s)", K(0), K(1), K(2), dt);

        motor_feedback_ = nullptr;
        has_target_ = false;
        target_position_ = 0.0;
        active_goal_handle_ = nullptr;
        last_feedback_time_ = this->now();
        profile_start_time_ = this->now();

        target_current_publisher_ = this->create_publisher<std_msgs::msg::Int16>("/target_current", rclcpp::SystemDefaultsQoS());

        using std::placeholders::_1;
        using std::placeholders::_2;

        motor_feedback_subscriber_ = this->create_subscription<tria_msgs::msg::MotorFeedback>(
            "/feedback",
            rclcpp::SystemDefaultsQoS(),
            std::bind(&LqrPositionController::motor_feedback_callback, this, _1)
        );

        action_server_ = rclcpp_action::create_server<MachineAction>(
            this,
            "machine_action",
            std::bind(&LqrPositionController::handle_goal, this, _1, _2),
            std::bind(&LqrPositionController::handle_cancel, this, _1),
            std::bind(&LqrPositionController::handle_accepted, this, _1)
        );

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(control_period_ms),
            std::bind(&LqrPositionController::timer_callback, this)
        );

        RCLCPP_INFO(this->get_logger(), "%sを起動しました", this->get_name());
    }

    void LqrPositionController::publish_current(double current_a)
    {
        auto msg = std_msgs::msg::Int16();
        msg.data = static_cast<int16_t>(std::clamp<long long>(std::llround(current_a * current_scale_), -10000, 10000));
        target_current_publisher_->publish(msg);
    }

    void LqrPositionController::timer_callback()
    {
        // センサー値が来ていない、または途絶えた場合は電流 0
        if(motor_feedback_ == nullptr) return;
        if((this->now() - last_feedback_time_).seconds() > feedback_timeout_)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "フィードバックが途絶えたため出力を停止します");
            publish_current(0.0);
            return;
        }

        const double position = rev_to_rad(motor_feedback_->position);
        const double velocity = rpm_to_rad_s(motor_feedback_->rpm);

        // キャンセル要求があれば現在位置で保持に切り替える
        if(active_goal_handle_ != nullptr && active_goal_handle_->is_canceling())
        {
            auto result = std::make_shared<MachineAction::Result>();
            result->error = std::abs(rad_to_rev(target_position_ - position));
            active_goal_handle_->canceled(result);
            active_goal_handle_ = nullptr;

            target_position_ = position;
            profile_.plan(position, position, 0.0, 0.0);
            profile_start_time_ = this->now();
        }

        const bool goal_active = active_goal_handle_ != nullptr && active_goal_handle_->is_active();

        // 目標がない場合は電流 0 で待機
        if(!goal_active && !(hold_position_ && has_target_))
        {
            publish_current(0.0);
            return;
        }

        const double t = (this->now() - profile_start_time_).seconds();
        const auto ref = profile_.sample(t);
        const double current = lqr_->compute(ref, position, velocity);

        if(goal_active)
        {
            const double abs_error = std::abs(rad_to_rev(target_position_ - position));

            // 軌道が終わり、誤差が閾値以内ならゴール
            if(t >= profile_.duration() && abs_error < goal_threshold_)
            {
                auto result = std::make_shared<MachineAction::Result>();
                result->error = abs_error;
                active_goal_handle_->succeed(result);
                active_goal_handle_ = nullptr;
                RCLCPP_INFO(this->get_logger(), "制御完了 誤差:%.4f", abs_error);

                if(!hold_position_)
                {
                    has_target_ = false;
                    publish_current(0.0);
                    return;
                }
            }
            else
            {
                auto feedback = std::make_shared<MachineAction::Feedback>();
                feedback->now_error = abs_error;
                active_goal_handle_->publish_feedback(feedback);
            }
        }

        publish_current(current);
    }

    void LqrPositionController::motor_feedback_callback(const tria_msgs::msg::MotorFeedback::SharedPtr msg)
    {
        motor_feedback_ = msg;
        last_feedback_time_ = this->now();
    }

    rclcpp_action::GoalResponse LqrPositionController::handle_goal(
        const rclcpp_action::GoalUUID & /*uuid*/,
        std::shared_ptr<const MachineAction::Goal> goal
    )
    {
        if(!std::isfinite(goal->target_position))
        {
            RCLCPP_WARN(this->get_logger(), "意味不明な目標位置なのでGoalを棄却しました");
            return rclcpp_action::GoalResponse::REJECT;
        }
        if(motor_feedback_ == nullptr)
        {
            RCLCPP_WARN(this->get_logger(), "フィードバック未受信のためGoalを棄却しました");
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    void LqrPositionController::handle_accepted(const std::shared_ptr<GoalHandleMachine> goal_handle)
    {
        // 実行中のGoalがあれば中断扱いにする
        if(active_goal_handle_ != nullptr && active_goal_handle_->is_active())
        {
            auto result = std::make_shared<MachineAction::Result>();
            result->error = -1.0;
            active_goal_handle_->abort(result);
        }

        active_goal_handle_ = goal_handle;
        target_position_ = rev_to_rad(goal_handle->get_goal()->target_position);
        has_target_ = true;

        // 現在位置から目標位置までの台形軌道を作る
        const double start = rev_to_rad(motor_feedback_->position);
        profile_.plan(start, target_position_, max_velocity_, max_acceleration_);
        profile_start_time_ = this->now();

        RCLCPP_INFO(this->get_logger(), "新たな目標位置を取得しました: %.4f (到達予定 %.3f s)",
            goal_handle->get_goal()->target_position, profile_.duration());
    }

    rclcpp_action::CancelResponse LqrPositionController::handle_cancel(const std::shared_ptr<GoalHandleMachine>)
    {
        // 実際のキャンセル処理は timer_callback で行う
        RCLCPP_INFO(this->get_logger(), "キャンセルのリクエストを受け付けました");
        return rclcpp_action::CancelResponse::ACCEPT;
    }
}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<machine_controller::LqrPositionController>());
    rclcpp::shutdown();
    return 0;
}
