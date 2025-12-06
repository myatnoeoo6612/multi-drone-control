#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <random>
#include <string>

class DronePosePublisher : public rclcpp::Node
{
public:
  DronePosePublisher() : Node("mocap_fake_publisher")
  {
    using std::placeholders::_1;

    // -------------------------------
    // Create publishers for 5 drones
    // -------------------------------
    for (int i = 1; i <= 5; i++)
    {
      std::string topic = "/fake_mocap/drone_" + std::to_string(i) + "/pose";
      pubs_[i] = this->create_publisher<geometry_msgs::msg::PoseStamped>(topic, 100);
    }

    // -------------------------------
    // Subscribe TF mocap topic
    // -------------------------------
    tf_sub_ = this->create_subscription<tf2_msgs::msg::TFMessage>(
      "/world/default/dynamic_pose/info",
      100,
      std::bind(&DronePosePublisher::tf_callback, this, _1));

    // Noise setup
    noise_gen_ = std::mt19937(rd_());
    noise_dist_ = std::normal_distribution<double>(0.0, 0.001);  // 1 cm noise

    RCLCPP_INFO(this->get_logger(), "Publishing noisy mocap pose for 5 drones...");
  }

private:

  // ---------------------------------------------------
  // Callback: Receive all TFs and publish 5 drone poses
  // ---------------------------------------------------
  void tf_callback(const tf2_msgs::msg::TFMessage::SharedPtr msg)
  {
    if (msg->transforms.size() < 6)
    {
      RCLCPP_WARN(this->get_logger(),
                  "Need at least 5 transforms for 5 drones (received %zu).",
                  msg->transforms.size());
      return;
    }

    // Publish drone_1 .. drone_5 poses
    for (int i = 1; i <= 5; i++)
    {
      publish_drone_pose(msg->transforms[i - 1], pubs_[i], "drone_" + std::to_string(i));
    }
  }

  // ---------------------------------------------------
  // Single drone publisher with added noise
  // ---------------------------------------------------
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

    // Copy orientation directly
    pose_msg.pose.orientation = tf.transform.rotation;

    pub->publish(pose_msg);
  }

  // ---------------------------------------------------
  // Members
  // ---------------------------------------------------
  std::map<int, rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> pubs_;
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
