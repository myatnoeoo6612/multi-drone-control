// === FIVE-DRONE WAVE SNAKE FORMATION ===
// Leader: D2 (wave trajectory)
// Followers: D3 → D4 → D5 → D6
// Each follower uses different follow distance + history delay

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
    float yaw = 0.0f;

    uint8_t arm_state = 0;
    std::string state = "WARMUP";
    int warmup_counter = 0;

    int system_id;
    std::string prefix;

    int traj_index = 0;
    std::vector<Eigen::Vector3f> trajectory_points;
};

class FiveDroneSnake : public rclcpp::Node
{
public:
    FiveDroneSnake() : Node("five_drone_wave_snake"), clock_(RCL_STEADY_TIME)
    {
        // Leader
        init_drone(d2, "/px4_1", 2);

        // Followers
        init_drone(d3, "/px4_2", 3);
        init_drone(d4, "/px4_3", 4);
        init_drone(d5, "/px4_4", 5);
        init_drone(d6, "/px4_5", 6);

        // Reserve history
        leader_history.reserve(HISTORY_SIZE);
        leader_yaw_history.reserve(HISTORY_SIZE);

        // Timer
        timer_ = create_wall_timer(
            100ms, std::bind(&FiveDroneSnake::loop, this));

        RCLCPP_INFO(this->get_logger(),
                    "=== FIVE DRONE WAVE SNAKE FORMATION STARTED ===");
    }

private:
    static constexpr int HISTORY_SIZE = 20000;

    float follow_dist[5] = {
        0.0f,
        0.05f, // D3
        0.10f, // D4
        0.15f, // D5
        0.20f  // D6
    };

    int history_delay[5] = {
        0,
        10, // D3
        20, // D4
        30, // D5
        40  // D6
    };

    std::vector<Eigen::Vector3f> leader_history;
    std::vector<float> leader_yaw_history;

    // ==========================================================
    // INIT
    // ==========================================================
    void init_drone(DroneHandle &d, const std::string &prefix, int system_id)
    {
        d.prefix = prefix;
        d.system_id = system_id;

        auto qos = rclcpp::SensorDataQoS();

        // Odometry subscriber
        d.odom_sub = create_subscription<px4_msgs::msg::VehicleOdometry>(
            prefix + "/fmu/out/vehicle_odometry",
            qos,
            [&d](const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
            {
                d.pos.x() = msg->position[0];
                d.pos.y() = msg->position[1];
                d.pos.z() = msg->position[2];

                float q0 = msg->q[0], q1 = msg->q[1],
                      q2 = msg->q[2], q3 = msg->q[3];

                d.yaw = atan2(2 * (q0 * q3 + q1 * q2),
                              1 - 2 * (q2 * q2 + q3 * q3));
            });

        // Status subscriber
        d.status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(
            prefix + "/fmu/out/vehicle_status",
            qos,
            [&d](const px4_msgs::msg::VehicleStatus::SharedPtr msg)
            { d.arm_state = msg->arming_state; });

        // Publishers
        d.offboard_pub = create_publisher<px4_msgs::msg::OffboardControlMode>(
            prefix + "/fmu/in/offboard_control_mode", 50);

        d.traj_pub = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            prefix + "/fmu/in/trajectory_setpoint", 50);

        d.cmd_pub = create_publisher<px4_msgs::msg::VehicleCommand>(
            prefix + "/fmu/in/vehicle_command", 50);
    }

    // ==========================================================
    // LOOP
    // ==========================================================
    void loop()
    {
        run_leader(d2);

        run_follower(d3, 1);
        run_follower(d4, 2);
        run_follower(d5, 3);
        run_follower(d6, 4);
    }

    // ==========================================================
    // TRAJECTORY GENERATOR
    // ==========================================================
    void generate_wave_trajectory(DroneHandle &d)
    {
        const int N = 200;
        d.trajectory_points.clear();

        for (int i = 0; i <= N; i++)
        {
            float t = float(i) / N;

            float x = 1.5f * sin(4 * M_PI * t);
            float y = t * 12.0f;
            float z = -4.0f;

            d.trajectory_points.emplace_back(x, y, z);
        }
        RCLCPP_INFO(this->get_logger(), "[Leader] Wave trajectory generated");
    }

    // ==========================================================
    // LEADER
    // ==========================================================
    void run_leader(DroneHandle &d)
    {
        publish_offboard(d);

        if (d.state == "WARMUP")
        {
            publish_sp(d, 0, 0, -0.3, 0);
            if (++d.warmup_counter > 15)
                d.state = "OFFBOARD";
            return;
        }

        if (d.state == "OFFBOARD")
        {
            publish_sp(d, 0, 0, -0.3, 0);
            set_offboard(d);
            rclcpp::sleep_for(100ms);
            arm(d);
            d.state = "TAKEOFF";
            return;
        }

        if (d.state == "TAKEOFF")
        {
            publish_sp(d, 0, 0, -4, 0);
            if (fabs(d.pos.z() - (-4)) < 0.5f)
            {
                generate_wave_trajectory(d);
                d.traj_index = 0;
                d.state = "WAVE";
            }
            return;
        }

        if (d.state == "WAVE")
        {
            if (d.traj_index >= d.trajectory_points.size())
            {
                d.state = "LAND";
                return;
            }

            auto p = d.trajectory_points[d.traj_index];
            auto p2 = (d.traj_index + 1 < d.trajectory_points.size())
                          ? d.trajectory_points[d.traj_index + 1]
                          : p;

            float yaw = atan2(p2.y() - p.y(), p2.x() - p.x());

            publish_sp(d, p.x(), p.y(), p.z(), yaw);

            leader_history.push_back(p);
            leader_yaw_history.push_back(yaw);

            d.traj_index++;
            return;
        }

        if (d.state == "LAND")
        {
            publish_sp(d, d.pos.x(), d.pos.y(), -0.1f, d.yaw);
            land_cmd(d);
        }
    }

    // ==========================================================
    // FOLLOWER
    // ==========================================================
    void run_follower(DroneHandle &F, int idx)
    {
        publish_offboard(F);

        if (F.state == "WARMUP")
        {
            publish_sp(F, 0, 0, -0.3, 0);
            if (++F.warmup_counter > 15)
                F.state = "OFFBOARD";
            return;
        }

        if (F.state == "OFFBOARD")
        {
            publish_sp(F, 0, 0, -0.3, 0);
            set_offboard(F);
            rclcpp::sleep_for(100ms);
            arm(F);
            F.state = "TAKEOFF";
            return;
        }

        if (F.state == "TAKEOFF")
        {
            publish_sp(F, 0, 0, -4, 0);
            if (fabs(F.pos.z() - (-4)) < 0.5f)
                F.state = "FOLLOW";
            return;
        }

        if (F.state == "FOLLOW")
        {
            if (d2.state == "LAND")
            {
                F.state = "LAND";
                return;
            }

            int hist_i = leader_history.size() - history_delay[idx];
            if (hist_i < 0 || hist_i >= (int)leader_history.size())
                return;

            Eigen::Vector3f lead = leader_history[hist_i];
            float yaw = leader_yaw_history[hist_i];

            float dist = follow_dist[idx];

            float dx = -dist * cos(yaw);
            float dy = -dist * sin(yaw);

            publish_sp(F,
                       lead.x() + dx,
                       lead.y() + dy,
                       -4.0f,
                       yaw);
            return;
        }

        if (F.state == "LAND")
        {
            publish_sp(F, F.pos.x(), F.pos.y(), -0.1f, F.yaw);
            land_cmd(F);
        }
    }

    // ==========================================================
    // PX4 HELPERS
    // ==========================================================
    void publish_offboard(DroneHandle &d)
    {
        px4_msgs::msg::OffboardControlMode msg;
        msg.timestamp = now().nanoseconds() / 1000;
        msg.position = true;
        d.offboard_pub->publish(msg);
    }

    void publish_sp(DroneHandle &d, float x, float y, float z, float yaw)
    {
        px4_msgs::msg::TrajectorySetpoint msg;
        msg.timestamp = now().nanoseconds() / 1000;
        msg.position = {x, y, z};
        msg.yaw = yaw;
        d.traj_pub->publish(msg);
    }

    void set_offboard(DroneHandle &d)
    {
        send_cmd(d,
                 px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
                 1, 6);
    }

    void arm(DroneHandle &d)
    {
        send_cmd(d,
                 px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM,
                 1);
    }

    void land_cmd(DroneHandle &d)
    {
        send_cmd(d,
                 px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
    }

    void send_cmd(DroneHandle &d, uint16_t cmd, float p1 = 0, float p2 = 0)
    {
        px4_msgs::msg::VehicleCommand msg;
        msg.timestamp = now().nanoseconds() / 1000;
        msg.command = cmd;
        msg.param1 = p1;
        msg.param2 = p2;
        msg.target_system = d.system_id;
        msg.target_component = 1;
        msg.from_external = true;
        d.cmd_pub->publish(msg);
    }

    DroneHandle d2, d3, d4, d5, d6;

    rclcpp::Clock clock_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FiveDroneSnake>());
    rclcpp::shutdown();
    return 0;
}
