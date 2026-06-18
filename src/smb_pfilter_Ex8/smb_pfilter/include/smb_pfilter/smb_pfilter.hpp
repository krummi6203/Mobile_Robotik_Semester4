#ifndef SMB_PFILTER_HPP
#define SMB_PFILTER_HPP

#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include "smb_pfilter_interfaces/srv/set_initial_pose.hpp"

#include <random>
#include <Eigen/Core>




class SmbPFilter : public rclcpp::Node
{
    public:
        using SetInitialPose = smb_pfilter_interfaces::srv::SetInitialPose;
        SmbPFilter();
        ~SmbPFilter();
    private:
        void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
        void publish_new_pose(float x_cov, float y_cov, float w_cov);
        /**
         * \brief Returns a random free location inside the map.
         *
         * \return random free location in the map
         */
        Eigen::Vector3d get_free_pose();

        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
        nav_msgs::msg::OccupancyGrid::SharedPtr map_;

        rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;

        std::vector<int> free_indices_;
        std::vector<int> safe_free_indices_;
        bool map_received_;
        bool is_safe_pose(int idx, int width, int height, const std::vector<int8_t>& data, int radius_cells);

        rclcpp::Service<SetInitialPose>::SharedPtr pose_service_;

        void handle_pose_service(
            const std::shared_ptr<SetInitialPose::Request> request,
            std::shared_ptr<SetInitialPose::Response> response);
};

#endif