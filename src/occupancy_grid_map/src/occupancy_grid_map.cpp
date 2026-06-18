#include "occupancy_grid_map/occupancy_grid_map.hpp"

#include <cmath>
#include <iostream>
#include <functional>

namespace occupancy_grid_map
{

OccupancyGridMap::OccupancyGridMap()
: Node("occupancy_grid_map")
{
    // Default constructor if needed
}

OccupancyGridMap::OccupancyGridMap(
    const std::string & node_name,
    float width,
    float height,
    float resolution,
    float default_value
)
: Node(node_name)
, scan_topic_("/scan")
, pose_topic_("/gazebo/model_states")
, subscriber_queue_size_(10)
, map_frame("map")
, m_map((width / resolution) * (height / resolution))
, m_cell_width(width / resolution)
, m_cell_height(height / resolution)
, m_resolution(resolution)
, m_default_value(default_value)
, m_world_origin(Eigen::Vector2f(-width/2, -height/2))
, m_cell_origin(Eigen::Vector2i(0, 0))
{
    // Subscribers
    scan_subscriber_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_,
        subscriber_queue_size_,
        std::bind(&OccupancyGridMap::scanCallback, this, std::placeholders::_1)
    );

    // Publisher
    map_publisher_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/occupancy_grid", rclcpp::QoS(1).transient_local()
    );

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    current_pose = {0, 0, 0};

    RCLCPP_INFO(this->get_logger(), "Initialized OccupancyGridMap");
}

float OccupancyGridMap::get_resolution() const
{
    return m_resolution;
}

Eigen::Vector2i OccupancyGridMap::cell_size() const
{
    return Eigen::Vector2i(m_cell_width, m_cell_height);
}

Eigen::Vector2f OccupancyGridMap::world_size() const
{
    return Eigen::Vector2f(
        m_cell_width * m_resolution,
        m_cell_height * m_resolution
    );
}

float OccupancyGridMap::operator()(CellCoord const& p) const
{
    auto cell = m_map[p.coord[1] * m_cell_width + p.coord[0]];
    return (cell.sum() > 0) ? cell.occupancy() : m_default_value;
}

float OccupancyGridMap::operator()(WorldCoord const& p) const
{
    return operator()(CellCoord(world_to_cell(p.coord)));
}

Cell const& OccupancyGridMap::get_cell(int x, int y) const
{
    return m_map[y * m_cell_width + x];
}

Eigen::Vector2f OccupancyGridMap::cell_to_world(Eigen::Vector2i const& coord) const
{
    return m_world_origin + ((coord - m_cell_origin).cast<float>() * m_resolution);
}

Eigen::Vector2i OccupancyGridMap::world_to_cell(Eigen::Vector2f const& coord) const
{
    return ((coord - m_world_origin) / m_resolution).cast<int>() + m_cell_origin;
}

void OccupancyGridMap::scanCallback(
    const sensor_msgs::msg::LaserScan::SharedPtr msg
)
{
    updatePoseFromTF(msg->header.stamp);

    integrate(*msg, current_pose);

    publish_map();
}

void OccupancyGridMap::updatePoseFromTF(const rclcpp::Time & time)
{
    const std::string target = "odom";
    const std::string source = "base_link";

    if (!tf_buffer_->canTransform(
            target,
            source,
            tf2::TimePointZero,
            tf2::durationFromSec(0.1)))   // small timeout
    {
        RCLCPP_WARN(this->get_logger(), "TF not available yet");
        return;
    }

    try
    {
        auto transform = tf_buffer_->lookupTransform(
            "odom",        // target frame
            "base_link",  // robot frame (or smb base)
            time, tf2::durationFromSec(0.1)
        );

        double x = transform.transform.translation.x;
        double y = transform.transform.translation.y;

        auto q = transform.transform.rotation;

        tf2::Quaternion quat(q.x, q.y, q.z, q.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

        current_pose[0] = x;
        current_pose[1] = y;
        current_pose[2] = yaw;
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
    }
}

void OccupancyGridMap::integrate(
    const sensor_msgs::msg::LaserScan & msg,
    const Eigen::Vector3f & pose
)
{
    // Insert here your code to integrate the scan measurements into the map

    // Pose: [x, y, theta] in der Welt
    float x_robot = pose[0];
    float y_robot = pose[1];
    float theta = pose[2];

    // Loop over all laser beams and process one after the other
    for (size_t i = 0; i < msg.ranges.size(); i++)
    {
        // For each beam, extract the angle from the laser message and express
        // it in the map frame by using the pose msg.
        // - The pose variable contains the position in 2D and planar orientation
        //   of the robot, i.e. [x, y, theta]
        // - The pose variable is in world frame already, but the msg containins
        //   the readings in the sensor coordinate frame
        
        double range = msg.ranges[i];


        // Extract the range measured by this lidar beam. Make sure to discard
        // invalid readings.
        // - Make use of std::isinf to check if a value is infinite
        
        // Ungültige Messungen filtern
        if (std::isinf(range) || std::isnan(range) || range < msg.range_min) { // undendlich? not a number? zu nahe?
            continue; // Bresenham wird auch ausgelassen -> keine Karte gezeichnet
        }

        // Winkel des Strahls im Laser-Frame berechnen
        double beam_angle = msg.angle_min + i * msg.angle_increment;

        // Koordinaten im Laser-Frame (l)
        float x_l = range * std::cos(beam_angle);
        float y_l = range * std::sin(beam_angle);

        // Transformation in den Robot-Frame (base_link) (b)
        float x_b = x_l + 0.025f;
        float y_b = y_l;

        // Transformation in den World-Frame (w)
        // Standard 2D Rotationsmatrix + Translation 
        float x_w = x_robot + std::cos(theta) * x_b - std::sin(theta) * y_b;
        float y_w = y_robot + std::sin(theta) * x_b + std::cos(theta) * y_b;
        
        // Ursprung des Lasers in Weltkoordinaten (für Bresenham als Startpunkt)
        float x_l_w = x_robot + std::cos(theta) * 0.025f;
        float y_l_w = y_robot + std::sin(theta) * 0.025f;
        
        // You might want to used some debugging information
        if (i == msg.ranges.size() / 2)
        {
            RCLCPP_INFO(this->get_logger(), "beam: angle=%f range=%f world=(%f,%f)", beam_angle, range, x_w, y_w);
            RCLCPP_INFO(this->get_logger(), "yaw = %f", pose[2]);
        }
        // Bresenham aufrufen
        // Prüfen, ob der Strahl ein Hindernis getroffen hat oder "Max Range" ist
        bool is_max_range = (range >= msg.range_max - 0.1);

        bresenham(
            {x_l_w, y_l_w}, // Startpunkt: Position des Sensors
            {x_w, y_w},     // Endpunkt: Getroffener Punkt
            is_max_range
        );
        
    }
}

Eigen::Vector2i OccupancyGridMap::bound_end_cell(
    Eigen::Vector2i end_cell_unbounded
)
{
    auto end_cell = end_cell_unbounded;

    if (end_cell[0] < 0) end_cell[0] = 0;
    if (end_cell[1] < 0) end_cell[1] = 0;

    if (end_cell[0] >= m_cell_width) end_cell[0] = m_cell_width - 1;
    if (end_cell[1] >= m_cell_height) end_cell[1] = m_cell_height - 1;

    return end_cell;
}

void OccupancyGridMap::bresenham(
    const Eigen::Vector2f & start_point,
    const Eigen::Vector2f & end_point,
    bool is_max_range
)
{
    // Variable defintions, no need to change anything.

    // Transform world coordinates to grid coordinates
    auto start_cell = world_to_cell(start_point);
    auto end_cell_unbounded = world_to_cell(end_point);

    // Limit end_cell to be within the map size 
    auto end_cell = bound_end_cell(end_cell_unbounded);
    if (end_cell != end_cell_unbounded)
        is_max_range = true;

    // Variables to decide the extent of the line
    auto dx = std::abs(end_cell[0] - start_cell[0]);
    auto dy = std::abs(end_cell[1] - start_cell[1]);

    // Variables storing the current cell being considered
    auto x = start_cell[0];
    auto y = start_cell[1];

    // Insert your code below to implement the Bresenham algorithm.
    
    // Assign a step value of either +1 or -1, depending on the direction
    // Schrittrichtung bestimmen (je nach Richtung der Messung muss im Weltkoordinatensystem addiert oder subtrahiert werden)
    int step_x = (start_cell[0] < end_cell[0]) ? 1 : -1; // Bedingung ? Ausdruck_wenn_wahr : Ausdruck_wenn_falsch
    int step_y = (start_cell[1] < end_cell[1]) ? 1 : -1; // Bedingung ? Ausdruck_wenn_wahr : Ausdruck_wenn_falsch


    // The goal of this if/else is to mark all but the last cells hit by the
    // beam as misses (= free space).
    if (dx > dy)
    {
        auto error = dx / 2.0;

        while (x != end_cell[0])
        {
            // In the map object (m_map), increase the number of misses for
            // the current cell by one.
            // - The current cell index should be stored in the x and y
            //   variables
            // - Make use of the cell_to_index method to convert a cell
            //   coordinate into an array (m_map) index
            
            // Zelle als "miss" (frei) markieren
            m_map[y * m_cell_width + x].misses++;

            error -= dy;
            if (error < 0)
            {
                y += step_y;
                error += dx;
            }
            x += step_x;
        }
    }
    else
    {
        auto error = dy / 2.0;
        while (y != end_cell[1])
        {
            // Zelle als "miss" (frei) markieren
            m_map[y * m_cell_width + x].misses++;

            error -= dx;
            if (error < 0)
            {
                x += step_x;
                error += dy;
            }
            y += step_y;
        }
    }

     // Mark the last cell as hit if it wasn't a max range reading and as
    // a miss otherwise.
    
    // Letzte Zelle markieren
    int last_idx = end_cell[1] * m_cell_width + end_cell[0];
    if (!is_max_range)
        m_map[last_idx].hits++;   // Belegt
    else
        m_map[last_idx].misses++; // Auch hier frei, da Strahl ins Leere lief
}

nav_msgs::msg::OccupancyGrid OccupancyGridMap::publish_map() const
{
    nav_msgs::msg::OccupancyGrid msg;

    msg.header.frame_id = "map";
    msg.header.stamp = this->now();

    msg.info.resolution = m_resolution;
    msg.info.width = m_cell_width;
    msg.info.height = m_cell_height;

    msg.info.origin.position.x = m_world_origin[0];
    msg.info.origin.position.y = m_world_origin[1];
    msg.info.origin.position.z = 0.0;

    for (size_t i = 0; i < m_map.size(); ++i)
    {
        if (m_map[i].sum() == 0)
            msg.data.push_back(-1);
        else
            msg.data.push_back(static_cast<int8_t>(m_map[i].occupancy() * 100.0));
    }

    map_publisher_->publish(msg);

    return msg;
}

} // namespace occupancy_grid_map
