#include "smb_highlevel_controller/smb_highlevel_controller.hpp"

SmbHighlevelController::SmbHighlevelController() : Node("smb_highlevel_controller"), topicScan_("/scan"), subscriberQueueSize_(10), p_gain_(10.0)
{
   declare_parameter("topicName", topicScan_);
   declare_parameter("queueSize", subscriberQueueSize_);
   declare_parameter("P_Gain", p_gain_);
   readParameters();
   this->set_parameter(rclcpp::Parameter("use_sim_time", true));
   scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(topicScan_, subscriberQueueSize_, std::bind(&SmbHighlevelController::scanCallback, this, std::placeholders::_1));
   vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/key_vel", 1);
   marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/visualization_marker", 1);
}

SmbHighlevelController::~SmbHighlevelController()
{
    RCLCPP_INFO(this->get_logger(), "Shutting down SmbHighlevelController");
}

void SmbHighlevelController::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    scan_ = *msg;
    // Get the smallest distance measured
    double min = scan_.range_max;
    int min_index = 0;
    for (size_t i = 0; i < scan_.ranges.size(); i++) {
        if (scan_.ranges[i] < min)
        {
            min = scan_.ranges[i];
            min_index = i;
        }
    }

    float laser_limit_min = scan_.angle_min;
	float laser_angle_increment = scan_.angle_increment;

	float min_angle = laser_limit_min + laser_angle_increment*min_index;


    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 500, "Distance to pillar: " << min);
    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 500, "Angle to piller: " << min_angle*180/M_PI);

    // Publish key_vel
	geometry_msgs::msg::TwistStamped vel_message;
    vel_message.header.stamp =  rclcpp::Clock().now();
	vel_message.twist.linear.x = 0.2;
	vel_message.twist.angular.z = min_angle*p_gain_;

	vel_pub_->publish(vel_message);

    // Publish marker
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "rslidar";
    //marker.header.stamp = rclcpp::Clock().now();  // Does not work if active.
                                                    //This depends is using param use_sim_time in rviz use node->get_clock()->now();
    marker.header.stamp = this->get_clock()->now();

    marker.ns = "marker_position";
    marker.id = 0;

    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;

    marker.pose.position.x = cos(min_angle)*min;
	marker.pose.position.y = sin(min_angle)*min;
	marker.pose.position.z = 0;
    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;

	marker.scale.x = 0.5;
	marker.scale.y = 0.5;
	marker.scale.z = 0.5;

	marker.color.a = 1.0; // Don't forget to set the alpha!
    marker.color.r = 0.0f;
    marker.color.g = 1.0f;
    marker.color.b = 0.0f;
   
	marker_pub_->publish(marker);
}

void SmbHighlevelController::readParameters()
{
    try {
        this->get_parameter("topicName", topicScan_);
        this->get_parameter("queueSize", subscriberQueueSize_);
        this->get_parameter("P_Gain", p_gain_);
        RCLCPP_INFO(this->get_logger(), "Retrieved scanTopic: %s", topicScan_.c_str());
        RCLCPP_INFO(this->get_logger(), "Retrieved queueSize: %d", subscriberQueueSize_);
        RCLCPP_INFO(this->get_logger(), "Retrieved P_Gain: %f", p_gain_);
    } catch (const rclcpp::exceptions::ParameterNotDeclaredException &e) {
        RCLCPP_ERROR(this->get_logger(), "Parameter not declared: %s", e.what());
    } catch (const std::exception &e) {
        RCLCPP_ERROR(this->get_logger(), "Unexpected error: %s", e.what());
    }

}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SmbHighlevelController>();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}