// === TWO-DRONE SNAKE FOLLOWING WITH LANDING (D2 → D3) ===
// Leader: D2 (STRAIGHT TRAJECTORY)
// Follower: D3 (snake following with yaw-rotated offset)

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <Eigen/Dense>
#include <vector>
#include <chrono>
#include <cmath>

using namespace std::chrono_literals;

struct DroneHandle
{
    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_pub;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr traj_pub;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr cmd_pub;

    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr odom_sub;
    rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub;

    Eigen::Vector3f pos = Eigen::Vector3f::Zero();
    Eigen::Vector3f vel = Eigen::Vector3f::Zero();    // <-- velocity added
    float yaw = 0.0f;

    uint8_t arm_state = 0;
    std::string state = "WARMUP";
    int warmup_counter = 0;

    int system_id;
    std::string prefix;

    int traj_index = 0;
    std::vector<Eigen::Vector3f> trajectory_points;
};

class TwoDroneSnake : public rclcpp::Node
{
public:
    TwoDroneSnake()
        : Node("two_drone_snake_following"), clock_(RCL_STEADY_TIME)
    {
        init_drone(d2, "/px4_1", 2);   // leader
        init_drone(d3, "/px4_2", 3);   // follower

        leader_history.reserve(HISTORY_SIZE);
        leader_yaw_history.reserve(HISTORY_SIZE);

        timer_ = create_wall_timer(
            100ms, std::bind(&TwoDroneSnake::control_loop, this));

        RCLCPP_INFO(this->get_logger(),
                    "=== TWO-DRONE SNAKE FOLLOWING (STRAIGHT) STARTED ===");
    }

private:
    static constexpr int HISTORY_SIZE = 20000;
    static constexpr float FOLLOW_DIST = 0.2f;

    std::vector<Eigen::Vector3f> leader_history;
    std::vector<float> leader_yaw_history;

    // ======================== INIT ================================
    void init_drone(DroneHandle &d, const std::string &prefix, int system_id)
    {
        d.prefix = prefix;
        d.system_id = system_id;

        auto qos = rclcpp::SensorDataQoS();

        // ODOMETRY SUBSCRIBER (position + velocity)
        d.odom_sub = create_subscription<px4_msgs::msg::VehicleOdometry>(
            prefix + "/fmu/out/vehicle_odometry",
            qos,
            [&d](const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
            {
                d.pos.x() = msg->position[0];
                d.pos.y() = msg->position[1];
                d.pos.z() = msg->position[2];

                d.vel.x() = msg->velocity[0];   // <---- velocity added
                d.vel.y() = msg->velocity[1];
                d.vel.z() = msg->velocity[2];

                float q0 = msg->q[0], q1 = msg->q[1], q2 = msg->q[2], q3 = msg->q[3];
                d.yaw = atan2(2 * (q0*q3 + q1*q2),
                               1 - 2 * (q2*q2 + q3*q3));
            });

        // STATUS SUBSCRIBER
        d.status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(
            prefix + "/fmu/out/vehicle_status",
            qos,
            [&d](const px4_msgs::msg::VehicleStatus::SharedPtr msg)
            {
                d.arm_state = msg->arming_state;
            });

        // PUBLISHERS
        d.offboard_pub = create_publisher<px4_msgs::msg::OffboardControlMode>(
            prefix + "/fmu/in/offboard_control_mode", 50);

        d.traj_pub = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            prefix + "/fmu/in/trajectory_setpoint", 50);

        d.cmd_pub = create_publisher<px4_msgs::msg::VehicleCommand>(
            prefix + "/fmu/in/vehicle_command", 50);
    }

    // ======================== LOOP ================================
    void control_loop()
    {
        // Debug velocity printing (leader + follower)
        RCLCPP_INFO(this->get_logger(),
                    "[%s] vel=(%.2f %.2f %.2f) pos=(%.2f %.2f %.2f)",
                    d2.prefix.c_str(),
                    d2.vel.x(), d2.vel.y(), d2.vel.z(),
                    d2.pos.x(), d2.pos.y(), d2.pos.z());

        RCLCPP_INFO(this->get_logger(),
                    "[%s] vel=(%.2f %.2f %.2f) pos=(%.2f %.2f %.2f)",
                    d3.prefix.c_str(),
                    d3.vel.x(), d3.vel.y(), d3.vel.z(),
                    d3.pos.x(), d3.pos.y(), d3.pos.z());

        run_leader_d2();
        run_follower_d3();
    }

    // ==================== STRAIGHT LINE PATH ==========================
    void generate_straight_trajectory(DroneHandle &d)
    {
        const int N = 180;
        d.trajectory_points.clear();

        for (int i = 0; i <= N; i++)
        {
            float y = float(i) * (15.0f / N);
            float x = 0.0f;
            float z = -4.0f;

            d.trajectory_points.emplace_back(x, y, z);
        }

        RCLCPP_INFO(this->get_logger(), "[Leader] Straight trajectory generated");
    }

    // ==================== FIND SNAKE INDEX ========================
    int find_snake_index()
    {
        if (leader_history.size() < 3)
            return -1;

        Eigen::Vector3f head = leader_history.back();

        for (int i = leader_history.size() - 2; i >= 0; i--)
        {
            if ((head - leader_history[i]).norm() >= FOLLOW_DIST)
                return i;
        }
        return -1;
    }

    // ======================== LEADER ===============================
    void run_leader_d2()
    {
        DroneHandle &d = d2;
        publish_offboard(d);

        if (d.state == "WARMUP")
        {
            publish_sp(d, 0,0,-0.3, 0);
            if (++d.warmup_counter > 15) d.state = "OFFBOARD";
            return;
        }

        if (d.state == "OFFBOARD")
        {
            publish_sp(d, 0,0,-0.3,0);
            set_offboard(d);
            rclcpp::sleep_for(100ms);
            arm(d);
            d.state = "TAKEOFF";
            return;
        }

        if (d.state == "TAKEOFF")
        {
            publish_sp(d, 0,0,-4,0);
            if (fabs(d.pos.z() - (-4)) < 0.5f)
            {
                generate_straight_trajectory(d);
                d.traj_index = 0;
                d.state = "STRAIGHT";
            }
            return;
        }

        if (d.state == "STRAIGHT")
        {
            if (d.traj_index >= d.trajectory_points.size())
            {
                d.state = "LAND";
                return;
            }

            auto p  = d.trajectory_points[d.traj_index];
            auto p2 = (d.traj_index+1 < d.trajectory_points.size())
                      ? d.trajectory_points[d.traj_index+1]
                      : p;

            float yaw = atan2(p2.y() - p.y(), p2.x() - p.x());

            publish_sp(d, p.x(), p.y(), p.z(), yaw);

            leader_history.push_back(p);
            leader_yaw_history.push_back(yaw);

            if (leader_history.size() > HISTORY_SIZE)
            {
                leader_history.erase(leader_history.begin());
                leader_yaw_history.erase(leader_yaw_history.begin());
            }

            d.traj_index++;
            return;
        }

        if (d.state == "LAND")
        {
            publish_sp(d, d.pos.x(), d.pos.y(), -0.1, d.yaw);
            land_cmd(d);
        }
    }

    // ======================== FOLLOWER ===============================
    void run_follower_d3()
    {
        DroneHandle &d = d3;
        publish_offboard(d);

        if (d.state == "WARMUP")
        {
            publish_sp(d,0,0,-0.3,0);
            if (++d.warmup_counter > 15) d.state = "OFFBOARD";
            return;
        }

        if (d.state == "OFFBOARD")
        {
            publish_sp(d,0,0,-0.3,0);
            set_offboard(d);
            rclcpp::sleep_for(100ms);
            arm(d);
            d.state = "TAKEOFF";
            return;
        }

        if (d.state == "TAKEOFF")
        {
            publish_sp(d,0,0,-4,0);
            if (fabs(d.pos.z() - (-4)) < 0.5f)
                d.state = "FOLLOW";
            return;
        }

        if (d.state == "FOLLOW")
        {
            if (d2.state == "LAND")
            {
                d.state = "LAND";
                return;
            }

            int idx = find_snake_index();
            if (idx < 0) return;

            Eigen::Vector3f lead = leader_history[idx];
            float lead_yaw = leader_yaw_history[idx];

            float dx = -FOLLOW_DIST * cos(lead_yaw);
            float dy = -FOLLOW_DIST * sin(lead_yaw);

            Eigen::Vector3f target;
            target.x() = lead.x() + dx;
            target.y() = lead.y() + dy;
            target.z() = -4;

            publish_sp(d, target.x(), target.y(), target.z(), lead_yaw);
            return;
        }

        if (d.state == "LAND")
        {
            publish_sp(d, d.pos.x(), d.pos.y(), -0.1, d.yaw);
            land_cmd(d);
        }
    }

    // ====================== PX4 HELPERS ======================
    void publish_offboard(DroneHandle &d)
    {
        px4_msgs::msg::OffboardControlMode msg;
        msg.timestamp = now().nanoseconds()/1000;
        msg.position = true;
        d.offboard_pub->publish(msg);
    }

    void publish_sp(DroneHandle &d, float x,float y,float z,float yaw)
    {
        px4_msgs::msg::TrajectorySetpoint msg;
        msg.timestamp = now().nanoseconds()/1000;
        msg.position = {x,y,z};
        msg.yaw = yaw;
        d.traj_pub->publish(msg);
    }

    void set_offboard(DroneHandle &d)
    {
        send_cmd(d, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
                 1,6);
    }

    void arm(DroneHandle &d)
    {
        send_cmd(d,
                 px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
                 1);
    }

    void land_cmd(DroneHandle &d)
    {
        send_cmd(d, px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
    }

    void send_cmd(DroneHandle &d, uint16_t cmd, float p1=0, float p2=0)
    {
        px4_msgs::msg::VehicleCommand msg;
        msg.timestamp = now().nanoseconds()/1000;
        msg.command = cmd;
        msg.param1 = p1;
        msg.param2 = p2;
        msg.target_system = d.system_id;
        msg.target_component = 1;
        msg.from_external = true;
        d.cmd_pub->publish(msg);
    }

    DroneHandle d2, d3;
    rclcpp::Clock clock_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char**argv)
{
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<TwoDroneSnake>());
    rclcpp::shutdown();
    return 0;
}
