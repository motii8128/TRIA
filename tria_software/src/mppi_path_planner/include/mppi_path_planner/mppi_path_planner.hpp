#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <tria_auto_msgs/action/wheel.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "costmap.hpp"
#include "mppi.hpp"

#include <chrono>

namespace mppi_path_planner
{
    using WheelAction = tria_auto_msgs::action::Wheel;
    using GoalHandleWheel = rclcpp_action::ServerGoalHandle<WheelAction>;

    class MppiPlanner : public rclcpp::Node
    {
        public:
        MppiPlanner();

        void timer_callback();
        void occupancy_grid_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

        // Actionで制御する目標値を受信する
        rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &, std::shared_ptr<const WheelAction::Goal> goal);
        rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleWheel>);
        void handle_accepted(const std::shared_ptr<GoalHandleWheel> goal_handle);

        void publish_sample(const rclcpp::Time& t);
        void publish_optimal_path(const rclcpp::Time& t);

        private:
        std::shared_ptr<GoalHandleWheel> active_goal_handle_;
        rclcpp_action::Server<WheelAction>::SharedPtr action_server_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr occupancy_grid_subscriber_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_publisher_;
        rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_publisher_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr sample_viz_publisher_;
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        std::unique_ptr<Mppi> mppi_;

        // 各種パラメータ
        double robot_radius_; // ロボットの外周半径
        double inflation_radius_; // 障害物を膨らませる際の半径
        double cost_scale_; // コストの倍率

        double lpf_alpha_;
        ControlInput last_output_;

        double linear_threshold_;
        double angular_threshold_;

        State goal_;
    };

    ControlInput low_path_filter(ControlInput now, ControlInput last, double alpha)
    {
        ControlInput out = {0.0, 0.0, 0.0};

        out.vx = alpha * last.vx + (1.0 - alpha) * now.vx;
        out.vy = alpha * last.vy + (1.0 - alpha) * now.vy;
        // out.omega = alpha * last.omega + (1.0 - alpha / 2.0) * now.omega;
        out.omega = now.omega;

        return out;
    }

    double to_radian(geometry_msgs::msg::Quaternion q)
    {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }
}