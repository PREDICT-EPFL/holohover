#include "optitrack_interface_node.hpp"

OptitrackInterfaceNode::OptitrackInterfaceNode() : 
    Node("optitrack_interface"),
    simulation_settings(load_simulation_settings(*this)),
    // the real table's marker is on a corner, the simulator's table pose is the centre
    table_center(declare_parameter<std::vector<double>>("table_center", {0.0, 0.0})),
    puck_z_plane(declare_parameter<std::vector<double>>("puck_z_plane", std::vector<double>{})),
    puck_z_tolerance(declare_parameter<double>("puck_z_tolerance", 0.02))
{
    if (!puck_z_plane.empty() && puck_z_plane.size() != 3)
        throw std::invalid_argument("puck_z_plane: [z0, a, b] or empty");
    init_topics();
}

void OptitrackInterfaceNode::init_topics()
{
    for(size_t i = 0; i < simulation_settings.hovercraft_ids.size(); i++) {
        RCLCPP_INFO(get_logger(), "Hovercraft id: %ld", simulation_settings.hovercraft_ids[i]);

        // pose_raw subscriptions
        auto topic_name = "/optitrack/" + simulation_settings.hovercraft_names[i] + "_pose_raw";

        std::function<void(const geometry_msgs::msg::PoseStamped::SharedPtr)> callback = 
                 std::bind(&OptitrackInterfaceNode::hovercraft_raw_pose_callback, this, std::placeholders::_1, i);

        auto sub = this->create_subscription<geometry_msgs::msg::PoseStamped>(topic_name, rclcpp::SensorDataQoS(), callback);

        hovercraft_raw_pose_subscriptions.push_back(sub);

        // pose publishers
        topic_name = "/" + simulation_settings.hovercraft_names[i] + "/pose";
        hovercraft_pose_publishers.push_back(this->create_publisher<geometry_msgs::msg::PoseStamped>(topic_name, 10));
        hovercraft_shifted_publishers.push_back(create_shifted_publishers(simulation_settings.hovercraft_names[i]));
    }

    table_raw_pose_subscription = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/optitrack/table_pose_raw", rclcpp::SensorDataQoS(),
        std::bind(&OptitrackInterfaceNode::table_raw_pose_callback, this, std::placeholders::_1));

    // Update Sep 30: puck simulation
    puck_raw_pose_subscription = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/optitrack/puck_pose_raw", rclcpp::SensorDataQoS(),
        std::bind(&OptitrackInterfaceNode::puck_raw_pose_callback, this, std::placeholders::_1));
    puck_pose_publisher = this->create_publisher<geometry_msgs::msg::PoseStamped>("/puck/pose", 10);
    puck_shifted_publishers = create_shifted_publishers("puck");
}

OptitrackInterfaceNode::ShiftedPublishers OptitrackInterfaceNode::create_shifted_publishers(const std::string &name)
{
    return {create_publisher<geometry_msgs::msg::PoseStamped>("/optitrack/" + name + "_pose_raw_shifted", 10),
            create_publisher<geometry_msgs::msg::Vector3Stamped>("/optitrack/" + name + "_rpy_shifted", 10)};
}

// Same x, y as to_table_frame; z relative to the table marker; the raw orientation less the table's yaw (roll
// and pitch kept). rpy: x = roll, y = pitch, z = yaw [rad], z compares with the EKF's yaw.
void OptitrackInterfaceNode::publish_shifted(const geometry_msgs::msg::PoseStamped &raw_pose,
                                             const ShiftedPublishers &publishers) const
{
    auto pose = to_table_frame(raw_pose);
    pose.pose.position.z = raw_pose.pose.position.z - table_pose.pose.position.z;
    tf2::Quaternion q_raw, q_table;
    tf2::fromMsg(raw_pose.pose.orientation, q_raw);
    q_table.setRPY(0, 0, tf2::getYaw(table_pose.pose.orientation));
    const tf2::Quaternion q = (q_table.inverse() * q_raw).normalized();
    pose.pose.orientation = tf2::toMsg(q);
    publishers.pose->publish(pose);

    geometry_msgs::msg::Vector3Stamped rpy;
    rpy.header = pose.header;
    tf2::Matrix3x3(q).getRPY(rpy.vector.x, rpy.vector.y, rpy.vector.z);
    publishers.rpy->publish(rpy);
}

// Express a raw OptiTrack pose in the table frame (table origin, table yaw as x axis).
geometry_msgs::msg::PoseStamped OptitrackInterfaceNode::to_table_frame(const geometry_msgs::msg::PoseStamped &raw_pose) const
{
    double y_raw = tf2::getYaw(raw_pose.pose.orientation);
    double y_table = tf2::getYaw(table_pose.pose.orientation);

    double dx = raw_pose.pose.position.x - table_pose.pose.position.x;
    double dy = raw_pose.pose.position.y - table_pose.pose.position.y;
    double c = std::cos(y_table), s = std::sin(y_table);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = raw_pose.header;
    pose.pose.position.x =  c * dx + s * dy - table_center[0];
    pose.pose.position.y = -s * dx + c * dy - table_center[1];
    pose.pose.position.z = 0;

    tf2::Quaternion q;
    q.setRPY(0, 0, y_raw - y_table);
    q.normalize();
    tf2::convert(q, pose.pose.orientation);
    return pose;
}

// Update Sep 30: puck simulation
void OptitrackInterfaceNode::puck_raw_pose_callback(const geometry_msgs::msg::PoseStamped &raw_pose)
{
    if (!is_initialized)
        return;

    publish_shifted(raw_pose, puck_shifted_publishers);  // every sample, the rejected ones included
    const auto pose = to_table_frame(raw_pose);
    if (!puck_z_plane.empty()) {
        const double z = raw_pose.pose.position.z - table_pose.pose.position.z;
        const double z_table = puck_z_plane[0] + puck_z_plane[1] * pose.pose.position.x
                                               + puck_z_plane[2] * pose.pose.position.y;
        if (std::abs(z - z_table) > puck_z_tolerance) {
            puck_rejected++;
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "puck: %zu OptiTrack poses rejected (height %.0f mm off the table)",
                                 puck_rejected, 1e3 * (z - z_table));
            return;
        }
    }
    puck_pose_publisher->publish(pose);
}



void OptitrackInterfaceNode::table_raw_pose_callback(const geometry_msgs::msg::PoseStamped &raw_pose)
{
    if (!is_initialized)
        is_initialized = true;
    
    table_pose = raw_pose;
}

void OptitrackInterfaceNode::hovercraft_raw_pose_callback(std::shared_ptr<geometry_msgs::msg::PoseStamped> raw_pose, long int hovercraft_id)
{
    if (!is_initialized)
        return;

    hovercraft_pose_publishers[hovercraft_id]->publish(to_table_frame(*raw_pose));
    publish_shifted(*raw_pose, hovercraft_shifted_publishers[hovercraft_id]);
}


int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OptitrackInterfaceNode>());
    rclcpp::shutdown();
    return 0;
}
