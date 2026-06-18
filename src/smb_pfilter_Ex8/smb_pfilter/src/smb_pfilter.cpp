#include "smb_pfilter/smb_pfilter.hpp"

SmbPFilter::SmbPFilter() : Node("smb_pfilter")
{
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

     map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map", qos,
            std::bind(&SmbPFilter::map_callback, this, std::placeholders::_1)
        );
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 1);
    pose_service_ = this->create_service<SetInitialPose>(
    "/set_initial_pose",
    std::bind(&SmbPFilter::handle_pose_service,
              this,
              std::placeholders::_1,
              std::placeholders::_2)
);
}

SmbPFilter::~SmbPFilter()
{
    RCLCPP_INFO(this->get_logger(), "Shutting down SmbPFilter");
}

void SmbPFilter::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    if (map_received_) return;  // ignore future updates

        map_ = msg;
        map_received_ = true;

        // Precompute free indices ONCE
        // Code here the part 1.

        // --- Teil 1: Freie Indizes berechnen ---
        for (size_t i = 0; i < map_->data.size(); ++i) {
            if (map_->data[i] == 0) {
                free_indices_.push_back(i); // Index speichern nich x und y Koordinaten
            }
        }
        // ---

        RCLCPP_INFO(this->get_logger(), "Map processed once. Size width: %d and height: %d", map_->info.width, map_->info.height);
        RCLCPP_INFO(this->get_logger(), "Size of free_indices_ : %ld", free_indices_.size());
}

void SmbPFilter::publish_new_pose(float x_cov, float y_cov, float w_cov)
{
    RCLCPP_INFO(this->get_logger(), "Publishing a new pose to /initialpose");

    Eigen::Vector3d pose;

    try
    {
        pose = get_free_pose();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Pose error: %s", e.what());
        throw (e);
        return;
    }

    // RCLCPP_INFO(this->get_logger(), "A new position was found");

    // Code here the part 2.

    RCLCPP_INFO(this->get_logger(), "A new position was found: x=%.2f, y=%.2f", pose.x(), pose.y());

    // --- Teil 2: Nachricht erstellen und publizieren ---
    auto pose_message = geometry_msgs::msg::PoseWithCovarianceStamped();



    // Header setzen
    pose_message.header.stamp = this->get_clock()->now();
    pose_message.header.frame_id = "map"; // Initialpose bezieht sich meist auf den Map-Frame

    // Position setzen
    pose_message.pose.pose.position.x = pose.x();
    pose_message.pose.pose.position.y = pose.y();
    pose_message.pose.pose.position.z = 0.0; // weil Bodenfahrzeug 

    // Orientierung (Yaw zu Quaternion konvertieren)
    pose_message.pose.pose.orientation.z = std::sin(pose.z() / 2.0);
    pose_message.pose.pose.orientation.w = std::cos(pose.z() / 2.0);

    // Kovarianz-Matrix (6x6 Matrix)
    // Die Indizes für x, y und yaw (um z) sind 0, 7 und 35
    pose_message.pose.covariance[0]  = x_cov;  // Kovarianz x
    pose_message.pose.covariance[7]  = y_cov;  // Kovarianz y
    pose_message.pose.covariance[35] = w_cov;  // Kovarianz yaw

    // publish
    pose_pub_->publish(pose_message);    

}

Eigen::Vector3d SmbPFilter::get_free_pose()
{
    RCLCPP_INFO(this->get_logger(), "Computing a free position in the map");

    int width = map_->info.width;
    int height = map_->info.height;
    float resolution = map_->info.resolution;
    float inflation_radius= 0.5;
    int radius_cells = std::ceil(inflation_radius / resolution);

    double origin_x = map_->info.origin.position.x;
    double origin_y = map_->info.origin.position.y;

    if (free_indices_.empty())
    {
        throw std::runtime_error("No free cells!");
    }

    for (int idx : free_indices_)
    {
        if (is_safe_pose(idx, width, height, map_->data, radius_cells) == true)
        {
            safe_free_indices_.push_back(idx);
        }
    }

    const auto& source_indices = safe_free_indices_.empty() ? free_indices_ : safe_free_indices_;
    
    // random selection
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> dist_idx(0, source_indices.size() - 1);

    // WICHTIG: Aus der sicheren Liste (source_indices) wählen!
    int idx = source_indices[dist_idx(gen)];

    // This converts the free position into a position in the map
    int grid_x = idx % width;
    int grid_y = idx / width;

    double world_x = origin_x + (grid_x + 0.5) * resolution;
    double world_y = origin_y + (grid_y + 0.5) * resolution;
    
    // Generate a random oritntation
    // Uniform distribution from -pi to +pi
    std::uniform_real_distribution<double> dist_yaw(-M_PI, M_PI);
    double yaw = dist_yaw(gen);

    return {
        world_x,
        world_y,
        yaw
    };
}

bool SmbPFilter::is_safe_pose(int idx, int width, int height, const std::vector<int8_t>& data, int radius_cells)
{
    int cx = idx % width;
    int cy = idx / width;

    for (int dx = -radius_cells; dx <= radius_cells; ++dx)
    {
        for (int dy = -radius_cells; dy <= radius_cells; ++dy)
        {
            int nx = cx + dx;
            int ny = cy + dy;

            if (nx < 0 || ny < 0 || nx >= width || ny >= height)
                return false;

            int nidx = ny * width + nx;

            if (data[nidx] != 0)  // not free
                return false;
        }
    }

    return true;
} 

void SmbPFilter::handle_pose_service(const std::shared_ptr<SetInitialPose::Request> request,
            std::shared_ptr<SetInitialPose::Response> response)
{
    try
    {
        publish_new_pose(request->x_var, request->y_var, request->yaw_var);
    }
    catch(const std::exception& e)
    {
        RCLCPP_ERROR(this->get_logger(), "Service error: %s", e.what());
        response->success = false;
        response->message = "Initial pose not published";
        return;
    }

    response->success = true;
    response->message = "Initial pose published";
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SmbPFilter>();

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}