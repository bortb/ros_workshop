// Aula 1 — obstacle_avoider
// Lê o lidar (/scan) e publica velocidades (/cmd_vel): anda para frente e
// gira no lugar quando há um obstáculo dentro de um cone à frente do robô.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

class ObstacleAvoider : public rclcpp::Node {
public:
  ObstacleAvoider() : Node("obstacle_avoider") {
    max_speed_     = declare_parameter("max_speed", 0.15);      // m/s (o Burger vai até ~0.22)
    turn_speed_    = declare_parameter("turn_speed", 0.8);      // rad/s
    safe_distance_ = declare_parameter("safe_distance", 0.5);   // m
    cone_deg_      = declare_parameter("cone_deg", 30.0);       // meia-abertura do cone frontal
    use_stamped_   = declare_parameter("use_stamped", true);    // TwistStamped (true) ou Twist (false)

    // TODO 1: publisher de cmd_vel do tipo que o robô espera
    if (use_stamped_) {
      pub_stamped_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    } else {
      pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    }

    // TODO 2: assinar o lidar com QoS de sensor e tratar cada leitura em on_scan
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { on_scan(*msg); });

    RCLCPP_INFO(get_logger(), "obstacle_avoider pronto (use_stamped=%s)",
                use_stamped_ ? "true" : "false");
  }

private:
  void on_scan(const sensor_msgs::msg::LaserScan & scan) {
    const double half_cone = cone_deg_ * M_PI / 180.0;
    float min_dist = std::numeric_limits<float>::infinity();

    // TODO 3: menor leitura válida dentro do cone frontal
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) {
        continue;  // leitura inválida: ignora
      }
      double a = scan.angle_min + i * scan.angle_increment;
      a = std::atan2(std::sin(a), std::cos(a));  // normaliza para [-pi, pi]
      if (std::abs(a) <= half_cone) {
        min_dist = std::min(min_dist, r);
      }
    }

    geometry_msgs::msg::Twist cmd;
    // TODO 4: obstáculo perto -> gira no lugar; caminho livre -> anda para frente
    if (min_dist < safe_distance_) {
      cmd.angular.z = turn_speed_;
    } else {
      cmd.linear.x = max_speed_;
    }

    publish(cmd);
  }

  // Pronto: publica cmd no tipo certo para o robô
  void publish(const geometry_msgs::msg::Twist & cmd) {
    if (use_stamped_) {
      if (!pub_stamped_) return;
      geometry_msgs::msg::TwistStamped msg;
      msg.header.stamp = now();
      msg.header.frame_id = "base_link";
      msg.twist = cmd;
      pub_stamped_->publish(msg);
    } else {
      if (!pub_) return;
      pub_->publish(cmd);
    }
  }

  double max_speed_, turn_speed_, safe_distance_, cone_deg_;
  bool use_stamped_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_stamped_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleAvoider>());
  rclcpp::shutdown();
  return 0;
}
