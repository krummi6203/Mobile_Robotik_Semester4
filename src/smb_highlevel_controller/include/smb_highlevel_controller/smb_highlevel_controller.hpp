#ifndef SMB_HIHGLEVEL_CONTROLLER_HPP
#define SMB_HIGHLEVEL_CONTROLLER_HPP

#include "rclcpp/rclcpp.hpp"
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include "std_srvs/srv/set_bool.hpp"
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/opencv.hpp>

class SmbHighlevelController : public rclcpp::Node
{
    public:
        SmbHighlevelController();
        ~SmbHighlevelController();
        void readParameters();

    private:
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
        rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr vel_pub_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
        rclcpp::TimerBase::SharedPtr timer_;
        void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
        void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);

        // Variables
        sensor_msgs::msg::LaserScan scan_;
        cv::Mat img_color;
        cv::Mat img_grey;
        //geometry_msgs::msg::TwistStamped vel_;
        std::string topicScan_;
        int subscriberQueueSize_;
        float p_gain_;

        
        bool is_running_; // "Hauptschalter"
        rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_server_;


        // Die Callback-Funktion für den Service
        void startStopCallback(
            const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
            std::shared_ptr<std_srvs::srv::SetBool::Response> response);
};




#endif // SMB_HIGHLEVEL_CONTROLLER_HPP