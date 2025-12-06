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
        // ---------- Create subscribers + publishers for 5 drones ----------
        init_drone(1);
        init_drone(2);
        init_drone(3);
        init_drone(4);
        init_drone(5);

        // Shared TF broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Timer (30 Hz)
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(33),
            std::bind(&MultiDroneTFNode::broadcast_transforms, this));
    }

private:

    // ============================================================
    //  CREATE ALL SUB & PUB FOR A DRONE
    // ============================================================
    void init_drone(int id)
    {
        std::string px4_ns = "/px4_" + std::to_string(id);
        std::string drone_ns = "/drone_" + std::to_string(id);

        // Subscriber
        auto sub = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            px4_ns + "/fmu/out/vehicle_odometry",
            rclcpp::SensorDataQoS(),
            [this, id](const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
            {
                handle_odometry(msg, last_pose_[id], valid_[id]);
            });

        subs_.push_back(sub);

        // Publishers
        pubs_base_[id] = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            drone_ns + "/base_link", 50);

        pubs_cam_[id] = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            drone_ns + "/camera_link", 50);
    }

    // ============================================================
    // ODOMETRY PROCESSING
    // ============================================================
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
        tf2::Quaternion q_enu = q_ned;
        q_enu.normalize();

        pose.orientation = tf2::toMsg(q_enu);

        store_pose = pose;
        valid_flag = true;
    }

    // ============================================================
    // BROADCAST TRANSFORMS FOR ALL DRONES
    // ============================================================
    void broadcast_transforms()
    {
        auto now = this->now();

        for (int id = 1; id <= 5; id++)
        {
            if (valid_[id])
            {
                process_drone(
                    id,
                    last_pose_[id],
                    pubs_base_[id],
                    pubs_cam_[id],
                    now);
            }
        }
    }

    // ============================================================
    // PROCESS SINGLE DRONE
    // ============================================================
    void process_drone(
        int id,
        const geometry_msgs::msg::Pose &base_pose,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_base,
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_cam,
        const rclcpp::Time &stamp)
    {
        std::string drone_ns = "drone_" + std::to_string(id);

        // Publish base pose
        publish_pose(pub_base, base_pose, stamp, "world");

        // TF: world -> drone_i/base_link
        publish_tf("world", drone_ns + "/base_link", base_pose, stamp);

        // Camera relative offset
        geometry_msgs::msg::Pose cam_rel;
        cam_rel.position.x = 0.066;
        cam_rel.position.y = 0.0;
        cam_rel.position.z = -0.053;

        tf2::Quaternion q;
        q.setRPY(0, M_PI_2, 0);
        cam_rel.orientation = tf2::toMsg(q);

        // base_link -> camera_link
        publish_tf(drone_ns + "/base_link", drone_ns + "/camera_link", cam_rel, stamp);

        // Compose world → camera pose
        geometry_msgs::msg::Pose world_cam = compose_poses(base_pose, cam_rel);

        publish_pose(pub_cam, world_cam, stamp, "world");

        publish_tf("world", drone_ns + "/camera_link", world_cam, stamp);
    }

    // ============================================================
    // POSE MATH
    // ============================================================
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
        out.orientation = tf2::toMsg(t.getRotation());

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

    // ============================================================
    // MEMBERS
    // ============================================================
    std::vector<rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr> subs_;

    std::map<int, rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> pubs_base_;
    std::map<int, rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> pubs_cam_;

    std::map<int, geometry_msgs::msg::Pose> last_pose_;
    std::map<int, bool> valid_;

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
