// Aula 3 — route_mapper
// Faz o robô percorrer uma lista de pontos (waypoints) usando a odometria, para o
// Cartographer mapear a sala sozinho.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

class RouteMapper : public rclcpp::Node {
public:
  RouteMapper() : Node("route_mapper") {
    // TODO 1: parâmetros (mudam sem recompilar, com -p nome:=valor)
    const auto wp = declare_parameter<std::vector<double>>(
      "waypoints", std::vector<double>{6.0, 0.0, 6.0, 6.0, 0.0, 6.0, 0.0, 0.0});
    v_max_ = declare_parameter("v_max", 0.3);       // m/s
    w_max_ = declare_parameter("w_max", 0.5);       // rad/s
    tol_   = declare_parameter("tolerance", 0.10);  // m: distância para dar o ponto por alcançado
    k_lin_ = declare_parameter("k_lin", 0.5);       // ganho proporcional da velocidade linear
    k_ang_ = declare_parameter("k_ang", 1.5);       // ganho proporcional da velocidade angular

    // TODO 2: cada par (x, y) do vetor vira um ponto da rota
    for (size_t i = 0; i + 1 < wp.size(); i += 2) {
      route_.push_back({wp[i], wp[i + 1]});
    }
    RCLCPP_INFO(get_logger(), "Percurso com %zu pontos", route_.size());

    // TODO 3: odometria -> posição (x, y) e rumo (yaw) do robô
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;
        const auto & q = msg->pose.pose.orientation;
        yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        have_odom_ = true;
      });

    // TODO 4: publisher de velocidade (o robô do grupo usa Twist)
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // TODO 9 (extensão): menor distância à frente do robô, lida do lidar
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        float m = std::numeric_limits<float>::infinity();
        const double half_cone = 45.0 * M_PI / 180.0;
        for (size_t i = 0; i < msg->ranges.size(); ++i) {
          const float r = msg->ranges[i];
          if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) continue;
          double a = msg->angle_min + i * msg->angle_increment;
          a = std::atan2(std::sin(a), std::cos(a));
          if (std::abs(a) <= half_cone) m = std::min(m, r);
        }
        front_dist_ = m;
      });

    // TODO 5: laço de controle a cada 100 ms
    timer_ = create_wall_timer(100ms, [this]() { step(); });
  }

private:
  struct Point { double x, y; };

  void step() {
    geometry_msgs::msg::Twist cmd;  // começa zerado = robô parado

    // TODO 6: sem odometria ou percurso terminado -> fica parado
    if (!have_odom_ || idx_ >= route_.size()) {
      if (have_odom_ && !done_) {
        RCLCPP_INFO(get_logger(), "Percurso concluído");
        done_ = true;
      }
      cmd_pub_->publish(cmd);
      return;
    }

    // TODO 7: distância e erro de rumo até o ponto atual
    const Point & p = route_[idx_];
    const double dx = p.x - x_;
    const double dy = p.y - y_;
    const double dist = std::hypot(dx, dy);
    double err = std::atan2(dy, dx) - yaw_;
    err = std::atan2(std::sin(err), std::cos(err));  // normaliza para [-pi, pi]

    // TODO 8: alcançou -> próximo ponto; rumo muito errado -> gira; senão -> anda corrigindo
    if (dist < tol_) {
      RCLCPP_INFO(get_logger(), "Ponto %zu alcançado (%.1f, %.1f)", idx_ + 1, p.x, p.y);
      ++idx_;
    } else if (std::abs(err) > 0.2) {
      cmd.angular.z = std::clamp(k_ang_ * err, -w_max_, w_max_);
    } else {
      cmd.linear.x = std::min(k_lin_ * dist, v_max_);
      cmd.angular.z = std::clamp(k_ang_ * err, -w_max_, w_max_);
    }

    // TODO 9 (extensão): não avança se houver algo a menos de 0,3 m à frente
    if (cmd.linear.x > 0.0 && front_dist_ < 0.3) {
      cmd.linear.x = 0.0;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Obstáculo a %.2f m: parado", front_dist_);
    }

    cmd_pub_->publish(cmd);
  }

  std::vector<Point> route_;
  size_t idx_ = 0;
  double x_ = 0, y_ = 0, yaw_ = 0;
  double v_max_ = 0, w_max_ = 0, tol_ = 0, k_lin_ = 0, k_ang_ = 0;
  float front_dist_ = std::numeric_limits<float>::infinity();
  bool have_odom_ = false, done_ = false;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RouteMapper>());
  rclcpp::shutdown();
  return 0;
}
