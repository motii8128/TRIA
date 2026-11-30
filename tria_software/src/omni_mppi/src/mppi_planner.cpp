#include <omni_mppi/mppi_planner.hpp>

namespace omni_mppi
{
    MppiPlanner::MppiPlanner() : Node("mppi_planner")
    {
        robot_radius_ = this->declare_parameter("robot_radius", 0.25);
        inflation_radius_ = this->declare_parameter("inflation_radius", 0.1);
        cost_scale_ = this->declare_parameter("cost_scale", 1.0);

        linear_threshold_ = this->declare_parameter("linear_threshold", 0.01);
        angular_threshold_ = this->declare_parameter("angular_threshold", 0.01);
        
        auto params = omni_mppi::Params();

        params.horizon = this->declare_parameter("horizon", 50);
        params.num_samples = this->declare_parameter("num_samples", 1500);
        params.dt = this->declare_parameter("dt", 0.1);
        params.lambda = this->declare_parameter("lambda", 10.0);

        params.sigma_vx = this->declare_parameter("sigma.vx", 0.3);
        params.sigma_vy = this->declare_parameter("sigma.vy", 0.3);
        params.sigma_w = this->declare_parameter("sigma.w", 0.8);
        params.control_cost_gain = this->declare_parameter("control_cost_gain", 0.02);

        params.v_max = this->declare_parameter("v_max", 1.0);
        params.w_max = this->declare_parameter("w_max", 1.0);
        params.a_max = this->declare_parameter("a_max", 1.0);
        params.alpha_max = this->declare_parameter("alpha_max", 1.0);

        params.w_goal = this->declare_parameter("weight.goal", 1.0);
        params.w_terminal = this->declare_parameter("weight.terminal", 10.0);
        params.w_yaw = this->declare_parameter("weight.yaw", 0.5);
        params.w_terminal_yaw = this->declare_parameter("weight.terminal_yaw", 3.0);

        params.w_costmap = this->declare_parameter("weight.costmap", 5.0);
        params.collision_cost = this->declare_parameter("collision_cost", 1000.0);

        mppi_ = std::make_unique<MPPIController>(params);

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

        timer_ = this->create_wall_timer(1ms, std::bind(&MppiPlanner::timer_callback, this));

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
            const auto cos_yaw = std::cos(state.theta);
            const auto sin_yaw = std::sin(state.theta);

            const auto linear_error = mppi_->goalDist(state);
            const auto angular_error = mppi_->yawError(state);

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

            Control u;
            u = mppi_->compute(state);
            const auto stamp = this->get_clock()->now();
            // 可視化デバッグ用
            publish_sample(stamp);
            publish_optimal_path(stamp);

            auto cmd_msg = geometry_msgs::msg::Twist();
            cmd_msg.linear.x = u.vx;
            cmd_msg.linear.y = u.vy;
            cmd_msg.angular.z = u.w;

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

        costmap.inflate(robot_radius_, inflation_radius_, cost_scale_);

        mppi_->setCostMap(std::make_shared<const CostMap>(std::move(costmap)));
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

        mppi_->setGoal(
            target_pose.pose.position.x,
            target_pose.pose.position.y,
            to_radian(target_pose.pose.orientation)
        );

        RCLCPP_INFO(this->get_logger(), "新たな目標位置を取得しました");
    }

    rclcpp_action::CancelResponse MppiPlanner::handle_cancel(const std::shared_ptr<GoalHandleWheel>)
    {
        RCLCPP_INFO(this->get_logger(), "キャンセルのリクエストを受け付けました");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void MppiPlanner::publish_sample(const rclcpp::Time& t)
    {
        const auto& p = mppi_->params();
        const auto& w = mppi_->weights();
        const double wmax = *std::max_element(w.begin(), w.end());
        if (w.empty()) return;
        const int n = std::min(100, p.num_samples);
        const int stride = std::max(1, p.num_samples / std::max(1, n));

        visualization_msgs::msg::Marker m;
        m.header.stamp = t;
        m.header.frame_id = "base_link";
        m.ns = "samples";
        m.id = 0;
        m.type = visualization_msgs::msg::Marker::LINE_LIST;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.scale.x = 0.01;
        m.pose.orientation.w = 1.0;
        for (int k = 0; k < p.num_samples; k += stride) 
        {
            std_msgs::msg::ColorRGBA c;
            const double r = std::sqrt(w[k] / wmax);

            c.r = r; 
            c.g = 0.2f; 
            c.b = 1.0 - r; 
            c.a = 0.15 + 0.85 * r;

            for (int i = 0; i + 1 < p.horizon; ++i) 
            {
                const auto& a = mppi_->sampleState(k, i);
                const auto& b = mppi_->sampleState(k, i + 1);
                geometry_msgs::msg::Point pa, pb;
                pa.x = a.x; 
                pa.y = a.y; 
                pb.x = b.x; 
                pb.y = b.y;
                m.points.push_back(pa); 
                m.points.push_back(pb);
                m.colors.push_back(c);  
                m.colors.push_back(c);
            }
        }
        sample_viz_publisher_->publish(m);
    }

    void MppiPlanner::publish_optimal_path(const rclcpp::Time& t)
    {
        nav_msgs::msg::Path path;
        path.header.stamp = t;
        path.header.frame_id = "base_link";
        for (const auto& s : mppi_->optimalTrajectory()) 
        {
            geometry_msgs::msg::PoseStamped ps;
            ps.header = path.header;
            ps.pose.position.x = s.x;
            ps.pose.position.y = s.y;
            ps.pose.orientation.w = 1.0;
            path.poses.push_back(ps);
        }
        path_publisher_->publish(path);
    }
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<omni_mppi::MppiPlanner>());
  rclcpp::shutdown();
  return 0;
}