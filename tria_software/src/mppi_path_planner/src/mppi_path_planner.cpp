#include "mppi_path_planner/mppi_path_planner.hpp"

namespace mppi_path_planner
{
    MppiPlanner::MppiPlanner() : Node("mppi_path_planner")
    {
        robot_radius_ = this->declare_parameter("robot_radius", 0.25);
        inflation_radius_ = this->declare_parameter("inflation_radius", 0.8);
        cost_scale_ = this->declare_parameter("cost_scale", 4.0);

        lpf_alpha_ = this->declare_parameter("lpf_alpha", 0.7);
        last_output_ = {0.0, 0.0, 0.0};

        linear_threshold_ = this->declare_parameter("linear_threshold", 0.01);
        angular_threshold_ = this->declare_parameter("angular_threshold", 0.01);
        
        auto params = MppiParams();

        params.horizon = this->declare_parameter("horizon", 50);
        params.num_samples = this->declare_parameter("num_samples", 1500);
        params.dt = this->declare_parameter("dt", 0.1);
        params.lambda = this->declare_parameter("lambda", 10.0);

        params.sigma.vx = this->declare_parameter("sigma.vx", 0.3);
        params.sigma.vy = this->declare_parameter("sigma.vy", 0.3);
        params.sigma.omega = this->declare_parameter("sigma.w", 0.8);
        params.input_cost_gain = this->declare_parameter("input_cost_gain", 0.02);

        params.v_max = this->declare_parameter("v_max", 1.0);
        params.omega_max = this->declare_parameter("w_max", 1.0);

        params.stage_goal_weight = this->declare_parameter("weight.goal", 1.0);
        params.terminal_goal_weight = this->declare_parameter("weight.terminal", 10.0);
        params.stage_yaw_weight = this->declare_parameter("weight.yaw", 0.5);
        params.terminal_yaw_weight = this->declare_parameter("weight.terminal_yaw", 3.0);

        params.costmap_weight = this->declare_parameter("weight.costmap", 5.0);
        params.collision_cost = this->declare_parameter("collision_cost", 1000.0);

        mppi_ = std::make_unique<Mppi>(params);

        active_goal_handle_ = nullptr;

        using namespace std::chrono_literals;
        using namespace std::placeholders;

        action_server_ = rclcpp_action::create_server<WheelAction>(
            this,
            "wheel_action",
            std::bind(&MppiPlanner::handle_goal, this, _1, _2),
            std::bind(&MppiPlanner::handle_cancel, this, _1),
            std::bind(&MppiPlanner::handle_accepted, this, _1)
        );

        timer_ = this->create_wall_timer(100ms, std::bind(&MppiPlanner::timer_callback, this));

        occupancy_grid_subscriber_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(1).transient_local().reliable(),
            std::bind(&MppiPlanner::occupancy_grid_callback, this, _1)
        );

        twist_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", rclcpp::SystemDefaultsQoS());

        path_publisher_ = this->create_publisher<nav_msgs::msg::Path>("/optimal_path", rclcpp::SystemDefaultsQoS());

        sample_viz_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("/sample_path", rclcpp::SystemDefaultsQoS());

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this);
    }

    void MppiPlanner::timer_callback()
    {
        if(active_goal_handle_ == nullptr || !active_goal_handle_->is_active())
        {
            auto cmd_msg = geometry_msgs::msg::Twist();
            cmd_msg.linear.x = 0.0;
            cmd_msg.linear.y = 0.0;
            cmd_msg.angular.z = 0.0;

            twist_publisher_->publish(cmd_msg);
            return;
        }

        try
        {

            auto current_transform = geometry_msgs::msg::TransformStamped();
            current_transform = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);

            State state;
            state.x = current_transform.transform.translation.x;
            state.y = current_transform.transform.translation.y;
            state.theta = to_radian(current_transform.transform.rotation);

            const auto linear_error = std::hypot(goal_.x - state.x, goal_.y - state.y);
            const auto angular_error = std::abs(goal_.theta - state.theta);

            if(linear_error < linear_threshold_ && angular_error < angular_threshold_)
            {
                auto cmd_msg = geometry_msgs::msg::Twist();
                cmd_msg.linear.x = 0.0;
                cmd_msg.linear.y = 0.0;
                cmd_msg.angular.z = 0.0;

                twist_publisher_->publish(cmd_msg);

                auto result = std::make_shared<WheelAction::Result>();
                result->distance = linear_error;
                result->delta_theta = angular_error;
                active_goal_handle_->succeed(result);
                active_goal_handle_ = nullptr;

                return;
            }

            auto feedback = std::make_shared<WheelAction::Feedback>();
            feedback->distance = linear_error;
            feedback->delta_theta = angular_error;
            active_goal_handle_->publish_feedback(feedback);

            ControlInput u;
            u = mppi_->compute(state);

            last_output_ = low_path_filter(u, last_output_, lpf_alpha_);

            const auto stamp = this->get_clock()->now();
            // 可視化デバッグ用
            publish_sample(stamp);
            publish_optimal_path(stamp);

            auto cmd_msg = geometry_msgs::msg::Twist();
            cmd_msg.linear.x = last_output_.vx;
            cmd_msg.linear.y = last_output_.vy;
            cmd_msg.angular.z = last_output_.omega;

            // cmd_msg.linear.x = u.vx * cos_yaw + u.vy * sin_yaw;
            // cmd_msg.linear.y = -u.vx * sin_yaw + u.vy * cos_yaw;

            twist_publisher_->publish(cmd_msg);
        }
        catch(const tf2::TransformException& ex)
        {
            RCLCPP_WARN(this->get_logger(), "自己位置を取得できません。");
        }
    }

    void MppiPlanner::occupancy_grid_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
    {
        auto costmap = CostMap::fromGrid(
            msg->data, 
            msg->info.width,
            msg->info.height,
            msg->info.resolution,
            msg->info.origin.position.x,
            msg->info.origin.position.y        
        );

        // costmap.inflate(robot_radius_, inflation_radius_, cost_scale_);

        mppi_->set_costmap(std::make_shared<const CostMap>(std::move(costmap)));
    }

    rclcpp_action::GoalResponse MppiPlanner::handle_goal(
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const WheelAction::Goal>
    )
    {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    void MppiPlanner::handle_accepted(const std::shared_ptr<GoalHandleWheel> goal_handle)
    {
        active_goal_handle_ = goal_handle;
        const auto target_pose = active_goal_handle_->get_goal()->pose;

        goal_.x = target_pose.pose.position.x;
        goal_.y = target_pose.pose.position.y;
        goal_.theta = to_radian(target_pose.pose.orientation);
        
        mppi_->set_goal(goal_);
        mppi_->reset();
        last_output_ = {0.0, 0.0, 0.0};

        RCLCPP_INFO(this->get_logger(), "新たな目標位置を取得しました");
    }

    rclcpp_action::CancelResponse MppiPlanner::handle_cancel(const std::shared_ptr<GoalHandleWheel>)
    {
        RCLCPP_INFO(this->get_logger(), "キャンセルのリクエストを受け付けました");
        active_goal_handle_ = nullptr;
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void MppiPlanner::publish_sample(const rclcpp::Time& t)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";
        marker.header.stamp = t;
        marker.ns = "mppi_samples";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.01;
        marker.color.r = 0.0f;
        marker.color.g = 0.8f;
        marker.color.b = 1.0f;
        marker.color.a = 0.4f;

        const int num_samples = mppi_->num_samples();
        const int count = std::min(100, num_samples);
        const int stride = std::max(1, num_samples / std::max(1, count));
        for(int i = 0; i < count; i++)
        {
            const auto path = mppi_->get_sample_path(i * stride);
            for(size_t j = 0; j + 1 < path.size(); j++)
            {
                geometry_msgs::msg::Point p0, p1;
                p0.x = path[j].x;     p0.y = path[j].y;
                p1.x = path[j + 1].x; p1.y = path[j + 1].y;
                marker.points.push_back(p0);
                marker.points.push_back(p1);
            }
        }
        sample_viz_publisher_->publish(marker);
    }

    void MppiPlanner::publish_optimal_path(const rclcpp::Time& t)
    {
        nav_msgs::msg::Path path_msg;
        path_msg.header.frame_id = "map";
        path_msg.header.stamp = t;

        for(const auto& s : mppi_->get_optimal_path())
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path_msg.header;
            pose.pose.position.x = s.x;
            pose.pose.position.y = s.y;
            pose.pose.orientation.z = std::sin(s.theta * 0.5);
            pose.pose.orientation.w = std::cos(s.theta * 0.5);
            path_msg.poses.push_back(pose);
        }
        path_publisher_->publish(path_msg);
    }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mppi_path_planner::MppiPlanner>());
  rclcpp::shutdown();
  return 0;
}