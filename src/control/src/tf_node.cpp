#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>

using std::placeholders::_1;

class MultiDroneTFNode : public rclcpp::Node
{
public:
    MultiDroneTFNode() : Node("multi_drone_tf_node")
    {
        // PX4 drone 1
        sub_odom_drone1_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            "/px4_1/fmu/out/vehicle_odometry",
            rclcpp::SensorDataQoS(),
            std::bind(&MultiDroneTFNode::odometry_callback_drone1, this, _1));

        pub_drone1_base_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/drone_1/base_link", 50);

        pub_drone1_cam_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/drone_1/camera_link", 50);

        // PX4 drone 2
        sub_odom_drone2_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            "/px4_2/fmu/out/vehicle_odometry",
            rclcpp::SensorDataQoS(),
            std::bind(&MultiDroneTFNode::odometry_callback_drone2, this, _1));

        pub_drone2_base_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/drone_2/base_link", 50);

        pub_drone2_cam_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/drone_2/camera_link", 50);

        // Shared TF broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Timer to broadcast TF
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(33),
            std::bind(&MultiDroneTFNode::broadcast_transforms, this));
    }

private:
    // ----------------------------
    // ODOMETRY CALLBACKS
    // ----------------------------
    void odometry_callback_drone1(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
    {
        handle_odometry(msg, last_pose_drone1_, valid_drone1_);
    }

    void odometry_callback_drone2(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
    {
        handle_odometry(msg, last_pose_drone2_, valid_drone2_);
    }

    void handle_odometry(
        const px4_msgs::msg::VehicleOdometry::SharedPtr msg,
        geometry_msgs::msg::Pose &store_pose,
        bool &valid_flag)
    {
        geometry_msgs::msg::Pose pose;

        // NED → ENU
        pose.position.x = msg->position[1];
        pose.position.y = msg->position[0];
        pose.position.z = -msg->position[2];

        // Quaternion NED → ENU
        tf2::Quaternion q_ned(msg->q[1], msg->q[2], msg->q[3], msg->q[0]);
        tf2::Quaternion q_rot;
        q_rot.setRPY(0, 0, 0);  // (No rotation needed if your original intention was identity)
        tf2::Quaternion q_enu = q_rot * q_ned;
        q_enu.normalize();

        pose.orientation = tf2::toMsg(q_enu);

        store_pose = pose;
        valid_flag = true;
    }

    // ----------------------------
    // TF BROADCAST LOOP
    // ----------------------------
    void broadcast_transforms()
    {
        auto now = this->now();

        if (valid_drone1_)
            process_drone("drone_1", last_pose_drone1_, pub_drone1_base_, pub_drone1_cam_, now);

        if (valid_drone2_)
            process_drone("drone_2", last_pose_drone2_, pub_drone2_base_, pub_drone2_cam_, now);
    }

    void process_drone(
        const std::string &name,
        const geometry_msgs::msg::Pose &base_pose,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_base,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_cam,
        const rclcpp::Time &stamp)
    {
        // Base link pose
        publish_pose(pub_base, base_pose, stamp, "world");

        // world → <drone>/base_link
        publish_tf("world", name + "/base_link", base_pose, stamp);

        // static offset to camera
        geometry_msgs::msg::Pose cam_rel;
        cam_rel.position.x = 0.066;
        cam_rel.position.y = 0.0;
        cam_rel.position.z = -0.053;

        tf2::Quaternion q;
        q.setRPY(0, M_PI_2, 0);
        cam_rel.orientation = tf2::toMsg(q);

        // base_link → camera_link
        publish_tf(name + "/base_link", name + "/camera_link", cam_rel, stamp);

        // Compose world → camera_link pose
        geometry_msgs::msg::Pose world_cam = compose_poses(base_pose, cam_rel);
        publish_pose(pub_cam, world_cam, stamp, "world");

        publish_tf("world", name + "/camera_link", world_cam, stamp);
    }

    // ----------------------------
    // MATH
    // ----------------------------
    geometry_msgs::msg::Pose compose_poses(
        const geometry_msgs::msg::Pose &p1,
        const geometry_msgs::msg::Pose &p2)
    {
        tf2::Transform t1, t2;
        t1.setOrigin({p1.position.x, p1.position.y, p1.position.z});
        t1.setRotation({p1.orientation.x, p1.orientation.y, p1.orientation.z, p1.orientation.w});

        t2.setOrigin({p2.position.x, p2.position.y, p2.position.z});
        t2.setRotation({p2.orientation.x, p2.orientation.y, p2.orientation.z, p2.orientation.w});

        tf2::Transform t = t1 * t2;

        geometry_msgs::msg::Pose out;
        out.position.x = t.getOrigin().x();
        out.position.y = t.getOrigin().y();
        out.position.z = t.getOrigin().z();

        tf2::Quaternion q = t.getRotation();
        out.orientation = tf2::toMsg(q);

        return out;
    }

    void publish_pose(
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub,
        const geometry_msgs::msg::Pose &pose,
        const rclcpp::Time &stamp,
        const std::string &frame)
    {
        geometry_msgs::msg::PoseStamped msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = frame;
        msg.pose = pose;
        pub->publish(msg);
    }

    void publish_tf(
        const std::string &parent,
        const std::string &child,
        const geometry_msgs::msg::Pose &pose,
        const rclcpp::Time &stamp)
    {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp = stamp;
        tf.header.frame_id = parent;
        tf.child_frame_id = child;
        tf.transform.translation.x = pose.position.x;
        tf.transform.translation.y = pose.position.y;
        tf.transform.translation.z = pose.position.z;
        tf.transform.rotation = pose.orientation;
        tf_broadcaster_->sendTransform(tf);
    }

    // ----------------------------
    // MEMBERS
    // ----------------------------
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr sub_odom_drone1_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr sub_odom_drone2_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_drone1_base_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_drone1_cam_;

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_drone2_base_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_drone2_cam_;

    geometry_msgs::msg::Pose last_pose_drone1_;
    geometry_msgs::msg::Pose last_pose_drone2_;
    bool valid_drone1_ = false;
    bool valid_drone2_ = false;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MultiDroneTFNode>());
    rclcpp::shutdown();
    return 0;
}
