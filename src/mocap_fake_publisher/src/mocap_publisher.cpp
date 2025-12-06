#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <random>

class DronePosePublisher : public rclcpp::Node
{
public:
  DronePosePublisher() : Node("mocap_fake_publisher")
  {
    using std::placeholders::_1;

    pub_drone1_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/fake_mocap/drone_1/pose", 100);

    pub_drone2_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/fake_mocap/drone_2/pose", 100);

    tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "/world/default/dynamic_pose/info", 100,
      std::bind(&DronePosePublisher::tf_callback, this, _1));

    noise_gen_ = std::mt19937(rd_());
    noise_dist_ = std::normal_distribution<double>(0.0, 0.001);  // 1cm noise

    RCLCPP_INFO(this->get_logger(), "Publishing noisy mocap pose for 2 drones...");
  }

private:
  void tf_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg)
  {
    if (msg->transforms.size() < 2)
    {
      RCLCPP_WARN(this->get_logger(), "Need at least 2 transforms for 2 drones.");
      return;
    }

    publish_drone_pose(msg->transforms[0], pub_drone1_, "drone_1");
    publish_drone_pose(msg->transforms[1], pub_drone2_, "drone_2");
  }

  void publish_drone_pose(
    const geometry_msgs::msg::TransformStamped &tf,
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub,
    const std::string &name)
  {
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = this->now();
    pose_msg.header.frame_id = "world";

    // Add noise to position
    pose_msg.pose.position.x = tf.transform.translation.x + noise_dist_(noise_gen_);
    pose_msg.pose.position.y = tf.transform.translation.y + noise_dist_(noise_gen_);
    pose_msg.pose.position.z = tf.transform.translation.z + noise_dist_(noise_gen_);

    // Copy orientation
    pose_msg.pose.orientation = tf.transform.rotation;

    pub->publish(pose_msg);
  }

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_drone1_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_drone2_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;

  std::random_device rd_;
  std::mt19937 noise_gen_;
  std::normal_distribution<double> noise_dist_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DronePosePublisher>());
  rclcpp::shutdown();
  return 0;
}
