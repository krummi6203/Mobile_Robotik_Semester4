#include "smb_highlevel_controller/smb_highlevel_controller.hpp"

SmbHighlevelController::SmbHighlevelController() : Node("smb_highlevel_controller"), topicScan_("/scan"), subscriberQueueSize_(10), p_gain_(10.0), is_running_(true) 
{
   declare_parameter("topicName", topicScan_);
   declare_parameter("queueSize", subscriberQueueSize_);
   declare_parameter("P_Gain", p_gain_);
   readParameters();
   this->set_parameter(rclcpp::Parameter("use_sim_time", true));
   scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(topicScan_, subscriberQueueSize_, std::bind(&SmbHighlevelController::scanCallback, this, std::placeholders::_1));
   image_sub_ = this->create_subscription<sensor_msgs::msg::Image>("/rgb_camera/image_raw",10, std::bind(&SmbHighlevelController::imageCallback, this, std::placeholders::_1));
   vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/key_vel", 1);
   marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/visualization_marker", 1);

   // Service Server erstellen
    service_server_ = this->create_service<std_srvs::srv::SetBool>(
        "start_stop_robot", 
        std::bind(&SmbHighlevelController::startStopCallback, this, std::placeholders::_1, std::placeholders::_2));
    
    RCLCPP_INFO(this->get_logger(), "Service 'start_stop_robot' is ready.");
}

SmbHighlevelController::~SmbHighlevelController()
{
    RCLCPP_INFO(this->get_logger(), "Shutting down SmbHighlevelController");
}

void SmbHighlevelController::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    if (!is_running_) {
        // Roboter soll stehen bleiben
        geometry_msgs::msg::TwistStamped stop_msg;
        stop_msg.header.stamp = this->get_clock()->now();
        stop_msg.header.frame_id = "base_link";
        stop_msg.twist.linear.x = 0.0;
        stop_msg.twist.angular.z = 0.0;
        vel_pub_->publish(stop_msg);
        return; // Funktion hier abbrechen
    }

    // 1. Die Mitte des Arrays finden (Blickrichtung nach vorne)
    int idx_front = msg->ranges.size() / 2;
    int idx_left  = msg->ranges.size() * 0.65; // 0.75 statt 3/4
    int idx_right = msg->ranges.size() * 0.35;

    float dist_front = msg->ranges[idx_front];
    float dist_left  = msg->ranges[idx_left];
    float dist_right = msg->ranges[idx_right];

    // Out-of-range Werte abfangen
    auto check_dist = [&](float d) { return (std::isnan(d) || std::isinf(d)) ? msg->range_max : d; };
    dist_front = check_dist(dist_front);
    dist_left  = check_dist(dist_left);
    dist_right = check_dist(dist_right);

    float speed = 0.6; // Standardgeschwindigkeit
    float angle = 0.0;


    // 2. Kontinuierliche Steuerung statt hartem Umschalten
    // Wenn rechts ein Hindernis ist (dist_right klein), wird 'angle' positiv -> Linkskurve
    float side_diff = (1.0 / dist_right) - (1.0 / dist_left);
    
    if (dist_front < 3.0) {
        speed = 0.2; // Bremsen
        // Stark ausweichen: P-Regler Logik
        angle = side_diff * p_gain_; 
    } else {
        // Leichtes korrigieren, falls man seitlich zu nah kommt
        angle = side_diff * (p_gain_ * 0.5);
        speed  = 0.6;
    }

    // Begrenzung (Winkel nicht explodieren lassen)
    angle = std::clamp(angle, -1.0f, 1.0f);

    // Get the smallest distance measured
    scan_ = *msg;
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


    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 500, "minimal distance: " << min);
    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 500, "at angel: " << min_angle*180/M_PI);

    // Publish key_vel
    geometry_msgs::msg::TwistStamped vel_message;
    vel_message.header.stamp = this->get_clock()->now();
    vel_message.header.frame_id = "base_link";
    vel_message.twist.linear.x = speed;
    vel_message.twist.angular.z = angle;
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


void SmbHighlevelController::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
    RCLCPP_INFO(this->get_logger(), "Received immage %u x %u", msg->height, msg->width);
    
    try
    {
        // 1. ROS-Image zu OpenCV (BGR) konvertieren
        img_color = cv_bridge::toCvCopy(msg, "bgr8")->image;
        
        // 2. Zu Graustufen konvertieren
        cv::cvtColor(img_color, img_grey, cv::COLOR_BGR2GRAY);

        // 3. Bild anzeigen
        cv::imshow("Kamera-Feed (Graustufen)", img_grey);
        cv::waitKey(1); // Notwendig für das Rendering des Fensters

        // 4. Zurück zu ROS konvertieren und in einer Variable speichern
        sensor_msgs::msg::Image::SharedPtr out_msg = cv_bridge::CvImage(msg->header, "mono8", img_grey).toImageMsg();

        // 5. (Optional) Publizieren, falls du einen Publisher dafür hast
        // image_pub_->publish(*out_msg);
    }
    catch (const cv_bridge::Exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "OpenCV conversion failed %s", e.what());
        return;
    }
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


void SmbHighlevelController::startStopCallback(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    is_running_ = request->data; // true oder false vom User übernehmen
    
    response->success = true;
    response->message = is_running_ ? "Robot STARTED" : "Robot STOPPED";
    
    RCLCPP_INFO(this->get_logger(), "Service call received: %s", response->message.c_str());
}