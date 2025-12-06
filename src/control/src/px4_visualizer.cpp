#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <Eigen/Dense>
#include <string>
#include <vector>
#include <array>

class PX4Visualizer : public rclcpp::Node
{
public:
  PX4Visualizer() : Node("px4_visualizer_multi")
  {
    using namespace std::placeholders;

    // ---------------------------
    // Init FIVE drones
    // ---------------------------
    init_drone(drones_[0], "drone_1", "/px4_1", {0.1, 0.4, 1.0, 1.0}); // BLUE
    init_drone(drones_[1], "drone_2", "/px4_2", {1.0, 0.2, 0.2, 1.0}); // RED
    init_drone(drones_[2], "drone_3", "/px4_3", {0.2, 1.0, 0.2, 1.0}); // GREEN
    init_drone(drones_[3], "drone_4", "/px4_4", {1.0, 1.0, 0.2, 1.0}); // YELLOW
    init_drone(drones_[4], "drone_5", "/px4_5", {0.7, 0.2, 1.0, 1.0}); // PURPLE

    // Timer to publish RViz data
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&PX4Visualizer::timer_callback, this));
  }

private:
  struct DroneData
  {
    // Subscribers
    rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr sub_att;
    rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_lpos;
    rclcpp::Subscription<px4_msgs::msg::TrajectorySetpoint>::SharedPtr sub_setpoint;

    // Publishers
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_sp_path;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_vel_marker;

    // State
    Eigen::Vector3f pos = Eigen::Vector3f::Zero();
    Eigen::Vector3f vel = Eigen::Vector3f::Zero();
    Eigen::Quaternionf quat = Eigen::Quaternionf::Identity();
    Eigen::Vector3f setpoint = Eigen::Vector3f::Zero();
    nav_msgs::msg::Path path;
    nav_msgs::msg::Path sp_path;

    // Color RGBA
    std::array<float, 4> color;
  };

  std::array<DroneData, 5> drones_;
  rclcpp::TimerBase::SharedPtr timer_;
  size_t trail_size_ = 800;

  // -----------------------------------------------------------
  // Initialize one drone instance
  // -----------------------------------------------------------
  void init_drone(DroneData &D,
                  const std::string &name,
                  const std::string &ns,
                  std::array<float, 4> color)
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    D.color = color;

    // -------- Vehicle Attitude --------
    D.sub_att = this->create_subscription<px4_msgs::msg::VehicleAttitude>(
        ns + "/fmu/out/vehicle_attitude",
        qos,
        [&D](const px4_msgs::msg::VehicleAttitude::SharedPtr msg)
        {
          D.quat = Eigen::Quaternionf(msg->q[0], msg->q[1], msg->q[2], msg->q[3]);
        });

    // -------- Local Position --------
    D.sub_lpos = this->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        ns + "/fmu/out/vehicle_local_position",
        qos,
        [&D](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg)
        {
          D.pos = {msg->y, msg->x, -msg->z};
          D.vel = {msg->vy, msg->vx, -msg->vz};
        });

    // -------- Trajectory Setpoint --------
    D.sub_setpoint = this->create_subscription<px4_msgs::msg::TrajectorySetpoint>(
        ns + "/fmu/in/trajectory_setpoint",
        qos,
        [&D](const px4_msgs::msg::TrajectorySetpoint::SharedPtr msg)
        {
          D.setpoint = {msg->position[1], msg->position[0], -msg->position[2]};
        });

    // -------- Publishers --------
    D.pub_pose = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/px4_visualizer/" + name + "/pose", 30);

    D.pub_path = this->create_publisher<nav_msgs::msg::Path>(
        "/px4_visualizer/" + name + "/path", 30);

    D.pub_sp_path = this->create_publisher<nav_msgs::msg::Path>(
        "/px4_visualizer/" + name + "/setpoint_path", 30);

    D.pub_vel_marker = this->create_publisher<visualization_msgs::msg::Marker>(
        "/px4_visualizer/" + name + "/velocity", 30);

    D.path.header.frame_id = "map";
    D.sp_path.header.frame_id = "map";
  }

  // -----------------------------------------------------------
  // Make pose message
  // -----------------------------------------------------------
  geometry_msgs::msg::PoseStamped make_pose(
      const Eigen::Vector3f &p,
      const Eigen::Quaternionf &q)
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "map";
    msg.pose.position.x = p.x();
    msg.pose.position.y = p.y();
    msg.pose.position.z = p.z();
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();
    return msg;
  }

  // -----------------------------------------------------------
  // Publish RViz visualization for each drone
  // -----------------------------------------------------------
  void publish_drone_visuals(DroneData &D)
  {
    auto pose_msg = make_pose(D.pos, D.quat);
    D.pub_pose->publish(pose_msg);

    // --- PATH ---
    D.path.poses.push_back(pose_msg);
    if (D.path.poses.size() > trail_size_)
      D.path.poses.erase(D.path.poses.begin());
    D.path.header.stamp = pose_msg.header.stamp;
    D.pub_path->publish(D.path);

    // --- SETPOINT PATH ---
    auto sp_pose = make_pose(D.setpoint, D.quat);
    D.sp_path.poses.push_back(sp_pose);
    if (D.sp_path.poses.size() > trail_size_)
      D.sp_path.poses.erase(D.sp_path.poses.begin());
    D.sp_path.header.stamp = pose_msg.header.stamp;
    D.pub_sp_path->publish(D.sp_path);

    // --- VELOCITY ARROW MARKER ---
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "map";
    m.header.stamp = this->now();
    m.ns = "velocity";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::ARROW;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = 0.1;
    m.scale.y = 0.2;
    m.scale.z = 0.2;
    m.color.r = D.color[0];
    m.color.g = D.color[1];
    m.color.b = D.color[2];
    m.color.a = D.color[3];

    geometry_msgs::msg::Point tail, head;
    tail.x = D.pos.x();
    tail.y = D.pos.y();
    tail.z = D.pos.z();
    head.x = tail.x + 0.4 * D.vel.x();
    head.y = tail.y + 0.4 * D.vel.y();
    head.z = tail.z + 0.4 * D.vel.z();

    m.points = {tail, head};
    D.pub_vel_marker->publish(m);
  }

  // -----------------------------------------------------------
  // Timer: update visuals for all drones
  // -----------------------------------------------------------
  void timer_callback()
  {
    for (auto &D : drones_)
      publish_drone_visuals(D);
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PX4Visualizer>());
  rclcpp::shutdown();
  return 0;
}
