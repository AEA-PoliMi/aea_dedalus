// Path tracking controller (Pure Pursuit, Stanley, LQR or MPC), same logic as the Simulink model.
// In: odometry + reference path (map frame). Out: /control/cmd, steering [rad] and speed [m/s].
// e_y > 0 when the car is left of the path, delta > 0 steers left.
// speed_test:=true replaces the speed profile with a sequence of speed steps.

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "lqr_ctrl.h"
#include "mpc_ctrl.h"

namespace
{
double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class PPController : public rclcpp::Node
{
public:
  PPController()
  : Node("pp_controller")
  {
    // Controller choice and gains
    controller_ = declare_parameter<std::string>("controller", "pure_pursuit");
    L_ = declare_parameter<double>("wheelbase", 3.005);
    delta_max_ = declare_parameter<double>("delta_max", 0.6);
    rear_axle_offset_ = declare_parameter<double>("rear_axle_offset", 0.0);
    kv_ = declare_parameter<double>("k_v", 0.3);
    L0_ = declare_parameter<double>("L_0", 3.0);
    k_s_ = declare_parameter<double>("k_s", 1.0);
    v_min_stanley_ = declare_parameter<double>("v_min_stanley", 0.5);

    // Speed profile limits
    a_lat_max_ = declare_parameter<double>("a_lat_max", 2.0);
    a_acc_ = declare_parameter<double>("a_long_acc", 2.0);
    a_dec_ = declare_parameter<double>("a_long_dec", 3.0);
    v_max_ = declare_parameter<double>("v_max", 8.0);
    path_closed_param_ = declare_parameter<std::string>("path_closed", "auto");  // auto | true | false

    // Local search window around the previous nearest index
    win_back_ = declare_parameter<int>("search_back", 5);
    win_ahead_ = declare_parameter<int>("search_ahead", 40);

    // Topics and timing
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/estimation/odom");
    const auto path_topic = declare_parameter<std::string>("path_topic", "/planning/trajectory");
    const auto cmd_topic = declare_parameter<std::string>("cmd_topic", "/control/cmd");
    const auto debug_topic = declare_parameter<std::string>("debug_topic", "/pc/debug");
    frame_id_ = declare_parameter<std::string>("frame_id", "base_link");
    const double rate_hz = declare_parameter<double>("rate_hz", 100.0);
    odom_timeout_ = declare_parameter<double>("odom_timeout", 0.5);
    
    // Initialize lqr controller
    lqr_.initialize();
    mpc_.initialize();

    // Speed step test: v_ref = speed_steps[k] for speed_step_duration seconds each, then holds the last one
    speed_test_ = declare_parameter<bool>("speed_test", false);
    speed_steps_ = declare_parameter<std::vector<double>>("speed_steps", {2.0, 5.0, 8.0, 3.0});
    step_duration_ = declare_parameter<double>("speed_step_duration", 15.0);
    if (speed_test_) {
      RCLCPP_INFO(
        get_logger(), "SPEED STEP TEST: %zu steps of %.1f s (v_ref from the steps, not from the profile)",
        speed_steps_.size(), step_duration_);
    }

    // Obstacle stop parameters
    stop_margin_ = declare_parameter<double>("stop_margin", 5.0);
    s_obs_ = declare_parameter<double>("s_obs", 1e6);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, [this](nav_msgs::msg::Odometry::SharedPtr m) {odom_ = m; odom_stamp_ = now();});

    // Transient local: also receive a path that was published before we started
    auto path_qos = rclcpp::QoS(1).reliable().transient_local();
    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      path_topic, path_qos, [this](nav_msgs::msg::Path::SharedPtr m) {onPath(*m);});

    cmd_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(cmd_topic, 10);
    debug_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(debug_topic, 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz), [this]() {step();});

    RCLCPP_INFO(
      get_logger(), "controller=%s L=%.3f delta_max=%.3f odom=%s path=%s cmd=%s",
      controller_.c_str(), L_, delta_max_, odom_topic.c_str(), path_topic.c_str(), cmd_topic.c_str());
  }

private:
  // path + speed profile
  void onPath(const nav_msgs::msg::Path & msg)
  {
    const size_t n = msg.poses.size();
    if (n < 3) {
      RCLCPP_WARN(get_logger(), "path with %zu points ignored", n);
      return;
    }
    wx_.resize(n);
    wy_.resize(n);
    for (size_t i = 0; i < n; ++i) {
      wx_[i] = msg.poses[i].pose.position.x;
      wy_[i] = msg.poses[i].pose.position.y;
    }

    // Arc length
    s_.assign(n, 0.0);
    for (size_t i = 1; i < n; ++i) {
      s_[i] = s_[i - 1] + std::hypot(wx_[i] - wx_[i - 1], wy_[i] - wy_[i - 1]);
    }
    const double ds_mean = s_.back() / static_cast<double>(n - 1);
    const double gap = std::hypot(wx_.front() - wx_.back(), wy_.front() - wy_.back());
    if (path_closed_param_ == "true") {
      closed_ = true;
    } else if (path_closed_param_ == "false") {
      closed_ = false;
    } else {
      closed_ = gap < 3.0 * ds_mean;
    }

    computeSpeedProfile(gap);
    i_prev_ = -1;  // force a global search on the next step
    have_path_ = true;
    RCLCPP_INFO(
      get_logger(), "path: %zu points, %.1f m, %s, v_ref in [%.2f, %.2f] m/s",
      n, s_.back(), closed_ ? "closed" : "open",
      *std::min_element(v_ref_.begin(), v_ref_.end()), *std::max_element(v_ref_.begin(), v_ref_.end()));
  }

  // Curvature from three consecutive points (circle through them), signed.
  double curvatureAt(size_t i) const
  {
    const size_t n = wx_.size();
    size_t a, c;
    if (closed_) {
      a = (i + n - 1) % n;
      c = (i + 1) % n;
    } else {
      a = (i == 0) ? 0 : i - 1;
      c = (i + 1 >= n) ? n - 1 : i + 1;
      if (a == i || c == i) {return 0.0;}
    }
    const double x1 = wx_[a], y1 = wy_[a], x2 = wx_[i], y2 = wy_[i], x3 = wx_[c], y3 = wy_[c];
    const double cross = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1);
    const double d12 = std::hypot(x2 - x1, y2 - y1);
    const double d23 = std::hypot(x3 - x2, y3 - y2);
    const double d13 = std::hypot(x3 - x1, y3 - y1);
    const double den = d12 * d23 * d13;
    return den > 1e-9 ? 2.0 * cross / den : 0.0;
  }

  void computeSpeedProfile(double gap)
  {
    const size_t n = wx_.size();
    v_ref_.assign(n, v_max_);

    // 1. Lateral acceleration (cornering) limit
    for (size_t i = 0; i < n; ++i) {
      const double k = std::fabs(curvatureAt(i));
      if (k > 1e-6) {v_ref_[i] = std::min(v_max_, std::sqrt(a_lat_max_ / k));}
    }
    // Open path: stop at the end
    if (!closed_) {v_ref_.back() = 0.0;}

    // 2. Forward pass (acceleration) and 3. backward pass (braking); twice for a closed loop
    const int passes = closed_ ? 2 : 1;
    for (int p = 0; p < passes; ++p) {
      for (size_t i = 1; i < n; ++i) {
        const double ds = s_[i] - s_[i - 1];
        v_ref_[i] = std::min(v_ref_[i], std::sqrt(v_ref_[i - 1] * v_ref_[i - 1] + 2.0 * a_acc_ * ds));
      }
      if (closed_) {
        v_ref_[0] = std::min(v_ref_[0], std::sqrt(v_ref_[n - 1] * v_ref_[n - 1] + 2.0 * a_acc_ * gap));
      }
      for (size_t i = n - 1; i-- > 0; ) {
        const double ds = s_[i + 1] - s_[i];
        v_ref_[i] = std::min(v_ref_[i], std::sqrt(v_ref_[i + 1] * v_ref_[i + 1] + 2.0 * a_dec_ * ds));
      }
      if (closed_) {
        v_ref_[n - 1] = std::min(v_ref_[n - 1], std::sqrt(v_ref_[0] * v_ref_[0] + 2.0 * a_dec_ * gap));
      }
    }
  }

  // nearest point (local search)
  size_t nearestIndex(double x, double y)
  {
    const int n = static_cast<int>(wx_.size());
    int best = 0;
    double d_best = std::numeric_limits<double>::max();
    auto check = [&](int i) {
        const double d = (wx_[i] - x) * (wx_[i] - x) + (wy_[i] - y) * (wy_[i] - y);
        if (d < d_best) {d_best = d; best = i;}
      };
    if (i_prev_ < 0) {
      for (int i = 0; i < n; ++i) {check(i);}  // first call: global search
    } else {
      for (int k = -win_back_; k <= win_ahead_; ++k) {
        int i = i_prev_ + k;
        if (closed_) {
          i = ((i % n) + n) % n;
        } else if (i < 0 || i >= n) {
          continue;
        }
        check(i);
      }
    }
    i_prev_ = best;
    return static_cast<size_t>(best);
  }

  size_t nextIndex(size_t i) const
  {
    const size_t n = wx_.size();
    if (i + 1 < n) {return i + 1;}
    return closed_ ? 0 : i;
  }

  // control step
  void step()
  {
    ackermann_msgs::msg::AckermannDriveStamped cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = frame_id_;

    const bool odom_ok = odom_ && (now() - odom_stamp_).seconds() < odom_timeout_;
    if (!have_path_ || !odom_ok) {
      // No data: stop the car with straight wheels
      cmd.drive.steering_angle = 0.0;
      cmd.drive.speed = 0.0;
      cmd_pub_->publish(cmd);
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000, "waiting for %s%s",
        have_path_ ? "" : "path ", odom_ok ? "" : "odometry");
      return;
    }

    // State: pose of the rear axle (odometry may refer to another point of the car)
    const auto & p = odom_->pose.pose;
    const double psi = yawFromQuaternion(p.orientation);
    const double x = p.position.x - rear_axle_offset_ * std::cos(psi);
    const double y = p.position.y - rear_axle_offset_ * std::sin(psi);
    const double v = std::hypot(odom_->twist.twist.linear.x, odom_->twist.twist.linear.y);

    // Lateral and heading error at the rear axle
    const size_t i = nearestIndex(x, y);
    size_t j = nextIndex(i);
    size_t i0 = i;
    if (j == i) {i0 = i - 1;}  // end of an open path: use the last segment
    double tx = wx_[j == i ? i : j] - wx_[i0];
    double ty = wy_[j == i ? i : j] - wy_[i0];
    const double tn = std::hypot(tx, ty);
    tx /= tn;
    ty /= tn;
    const double dx = x - wx_[i0];
    const double dy = y - wy_[i0];
    const double e_y = tx * dy - ty * dx;
    const double e_psi = wrapAngle(psi - std::atan2(ty, tx));

    double delta = 0.0;
    // STANLEY
    if (controller_ == "stanley") {
      const double e_f = e_y + L_ * std::sin(e_psi);  // error moved to the front axle
      delta = -e_psi - std::atan(k_s_ * e_f / std::max(v, v_min_stanley_)) + std::atan(L_ * curvatureAt(i));
    // LQR  
    } else if (controller_ == "lqr") {
      lqr_ctrl::ExtU_lqr_ctrl_T u;
      u.e_y = e_y;
      u.e_psi = e_psi;
      u.kappa = curvatureAt(i);
      u.v = v;
      u.L = L_;
      lqr_.setExternalInputs(&u);
      lqr_.step();
      delta = lqr_.getExternalOutputs().delta_ref;
    // MPC
    } else if (controller_ == "mpc") {
      if (mpc_count_ % 5 == 0) {
        mpc_ctrl::ExtU_mpc_ctrl_T u;
        u.e_y = e_y;
        u.e_psi = e_psi;
        u.kappa = curvatureAt(i);
        u.v = v;
        u.L = L_;
        mpc_.setExternalInputs(&u);
        mpc_.step();
        mpc_delta_ = mpc_.getExternalOutputs().delta_ref;
      }
      mpc_count_++;
      delta = mpc_delta_;
    // PURE PERSUIT  
    } else {
      // Pure Pursuit: first point ahead at distance >= L_d
      const double Ld = kv_ * v + L0_;
      size_t it = i;
      const size_t n = wx_.size();
      for (size_t k = 0; k < n; ++k) {
        const size_t idx = closed_ ? (i + k) % n : std::min(i + k, n - 1);
        it = idx;
        if (std::hypot(wx_[idx] - x, wy_[idx] - y) >= Ld) {break;}
      }
      const double alpha = wrapAngle(std::atan2(wy_[it] - y, wx_[it] - x) - psi);
      delta = std::atan(2.0 * L_ * std::sin(alpha) / Ld);
    }
    delta = std::clamp(delta, -delta_max_, delta_max_);

    double v_cmd = v_ref_[i];
    if (speed_test_ && !speed_steps_.empty()) {
      v_cmd = stepSpeed();
    }
    
    double d = s_obs_ - s_[i];
    if (closed_ && d < 0) {
      d += s_.back();
    }

    if (d >= 0) {
      v_cmd = std::min(v_cmd, obstacleSpeedLimit(d));
    }
    

    cmd.drive.steering_angle = static_cast<float>(delta);
    cmd.drive.speed = static_cast<float>(v_cmd);
    cmd_pub_->publish(cmd);

    std_msgs::msg::Float64MultiArray dbg;
    dbg.data = {e_y, e_psi, v_cmd, delta, v, s_[i]};
    debug_pub_->publish(dbg);
  }

  // Parameters
  std::string controller_, path_closed_param_, frame_id_;
  double L_, delta_max_, rear_axle_offset_, kv_, L0_, k_s_, v_min_stanley_;
  double a_lat_max_, a_acc_, a_dec_, v_max_, odom_timeout_;
  int win_back_, win_ahead_;

  // Path and profile
  std::vector<double> wx_, wy_, s_, v_ref_;
  bool closed_ = false;
  bool have_path_ = false;

  // Max speed to stop stop_margin_ before an obstacle d metres ahead
  double obstacleSpeedLimit(double d) const
  {
    return std::sqrt(2.0 * a_dec_ * std::max(0.0, d - stop_margin_));
  }

  // Speed step test
  double stepSpeed()
  {
    if (!test_started_) {          // the clock starts at the first step with path and odometry
      test_start_ = now();
      test_started_ = true;
    }
    const double t = (now() - test_start_).seconds();
    size_t k = static_cast<size_t>(t / step_duration_);
    k = std::min(k, speed_steps_.size() - 1);
    return std::clamp(speed_steps_[k], 0.0, v_max_);
  }

  bool speed_test_ = false;
  std::vector<double> speed_steps_;
  double step_duration_ = 15.0;
  double stop_margin_;
  double s_obs_;
  bool test_started_ = false;
  rclcpp::Time test_start_;
  int i_prev_ = -1;

  // State
  nav_msgs::msg::Odometry::SharedPtr odom_;
  rclcpp::Time odom_stamp_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  lqr_ctrl lqr_;   // generated with Embedded Coder from lqr_ctrl.slx (P&C repo)
  mpc_ctrl mpc_;
  int mpc_count_ = 0;
  double mpc_delta_ = 0.0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PPController>());
  rclcpp::shutdown();
  return 0;
}
