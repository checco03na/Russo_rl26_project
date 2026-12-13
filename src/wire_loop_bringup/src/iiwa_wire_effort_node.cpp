#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "ros_gz_interfaces/msg/contacts.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "wire_loop_interfaces/action/wire_follow.hpp"

using WireFollow = wire_loop_interfaces::action::WireFollow;
using GoalHandleWireFollow = rclcpp_action::ServerGoalHandle<WireFollow>;

namespace {
double yaw_from_quat(const geometry_msgs::msg::Quaternion & q) {
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny, cosy);
}
double pitch_from_quat(const geometry_msgs::msg::Quaternion & q) {
  const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
  return std::asin(sinp);
}
}  // namespace

class IiwaWireEffortNode : public rclcpp::Node {
public:
  IiwaWireEffortNode()
  : Node("iiwa_wire_effort_node"),
    q_(7), dq_(7), q_home_(7), has_state_(false),
    has_odom_(false), has_wire_target_(false),
    following_active_(false), base_done_(false),
    contact_count_(0), pub_div_(0),
    last_contact_time_(0, 0, RCL_ROS_TIME)
  {
    declare_parameter<std::string>("robot_description", "");
    declare_parameter<std::string>("base_link", "link_0");
    declare_parameter<std::string>("ee_link", "ring_link");
    // Tuned for zero 19 Hz limit cycle (zero-lag dq_, crisp Cartesian stiffness + damping)
    declare_parameter<double>("kp_pos", 460.0);
    declare_parameter<double>("kd_pos", 26.0);
    declare_parameter<double>("ki_pos", 55.0);
    declare_parameter<double>("kp_rot", 16.0);
    declare_parameter<double>("kd_rot", 1.1);
    declare_parameter<double>("kp_null", 4.0);
    declare_parameter<double>("kd_null", 0.5);
    // Parameterized kinematic / geometric constants
    declare_parameter<double>("iiwa_base_x", -0.02);
    declare_parameter<double>("iiwa_base_z", 0.204);
    declare_parameter<double>("nominal_reach_x", 0.70);
    declare_parameter<double>("wire_start_z", 0.90);
    declare_parameter<bool>("enable_pitch_align", false);
    declare_parameter<double>("max_pitch_align", 0.18);

    kp_pos_ = get_parameter("kp_pos").as_double();
    kd_pos_ = get_parameter("kd_pos").as_double();
    ki_pos_ = get_parameter("ki_pos").as_double();
    kp_rot_ = get_parameter("kp_rot").as_double();
    kd_rot_ = get_parameter("kd_rot").as_double();
    kp_null_ = get_parameter("kp_null").as_double();
    kd_null_ = get_parameter("kd_null").as_double();
    iiwa_base_x_ = get_parameter("iiwa_base_x").as_double();
    iiwa_base_z_ = get_parameter("iiwa_base_z").as_double();
    nominal_reach_x_ = get_parameter("nominal_reach_x").as_double();
    wire_start_z_ = get_parameter("wire_start_z").as_double();
    enable_pitch_align_ = get_parameter("enable_pitch_align").as_bool();
    max_pitch_align_ = get_parameter("max_pitch_align").as_double();
    ep_int_.setZero();

    // Home posture matching initial_values in URDF (elbow-down: arm stays 35-45cm below wire and 15-30cm above obstacles)
    double init_q[7] = {0.0, 1.90, 0.0, 1.75, 0.0, 1.42, 0.0};
    for (int i = 0; i < 7; ++i) {
      q_(i) = init_q[i];
      q_home_(i) = init_q[i];
      dq_(i) = 0.0;
    }

    init_kdl();

    effort_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "/effort_controller/commands", 10);
    threaded_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/wire_follow/threaded", 10);
    err_pub_ = create_publisher<std_msgs::msg::Float64>(
      "/wire_follow/tracking_error", 10);

    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&IiwaWireEffortNode::joint_cb, this, std::placeholders::_1));

    target_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/wire_vision/local_target", 10,
      std::bind(&IiwaWireEffortNode::target_cb, this, std::placeholders::_1));

    contact_sub_ = create_subscription<ros_gz_interfaces::msg::Contacts>(
      "/ring/contact", 10,
      std::bind(&IiwaWireEffortNode::contact_cb, this, std::placeholders::_1));

    base_done_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/base_wire_driver/done", 10,
      std::bind(&IiwaWireEffortNode::base_done_cb, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 20,
      std::bind(&IiwaWireEffortNode::odom_cb, this, std::placeholders::_1));

    action_server_ = rclcpp_action::create_server<WireFollow>(
      this, "wire_follow",
      std::bind(&IiwaWireEffortNode::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&IiwaWireEffortNode::handle_cancel, this, std::placeholders::_1),
      std::bind(&IiwaWireEffortNode::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "IiwaWireEffortNode ready (200 Hz odom-compensated Cartesian Effort, pitch_align=%s). Home FK=(%.3f, %.3f, %.3f)",
      enable_pitch_align_ ? "true" : "false",
      x_des_.p.x(), x_des_.p.y(), x_des_.p.z());
  }

private:
  void init_kdl() {
    std::string urdf_str = get_parameter("robot_description").as_string();
    if (urdf_str.empty()) {
      auto param_client = std::make_shared<rclcpp::SyncParametersClient>(this, "/robot_state_publisher");
      while (!param_client->wait_for_service(std::chrono::seconds(1))) {
        if (!rclcpp::ok()) throw std::runtime_error("Interrupted waiting for robot_state_publisher");
        RCLCPP_INFO(get_logger(), "Waiting for /robot_state_publisher...");
      }
      urdf_str = param_client->get_parameter<std::string>("robot_description");
    }

    KDL::Tree tree;
    if (!kdl_parser::treeFromString(urdf_str, tree)) {
      throw std::runtime_error("Failed to build KDL tree");
    }
    base_link_ = get_parameter("base_link").as_string();
    ee_link_ = get_parameter("ee_link").as_string();
    if (!tree.getChain(base_link_, ee_link_, chain_)) {
      throw std::runtime_error("Failed to get KDL chain from " + base_link_ + " to " + ee_link_);
    }

    fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
    jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    dyn_param_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0.0, 0.0, -9.81));

    fk_solver_->JntToCart(q_home_, x_des_);
    x_des_.M = KDL::Rotation::Identity();
  }

  void joint_cb(const sensor_msgs::msg::JointState::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    bool updated = false;
    for (size_t i = 0; i < msg->name.size(); ++i) {
      for (int j = 0; j < 7; ++j) {
        if (msg->name[i] == joint_names_[j]) {
          if (i < msg->position.size()) {
            q_(j) = msg->position[i];
            updated = true;
          }
          if (i < msg->velocity.size()) {
            dq_(j) = msg->velocity[i];
          }
        }
      }
    }
    if (updated) {
      has_state_ = true;
      control_loop_locked();
    }
  }

  void base_done_cb(const std_msgs::msg::Bool::SharedPtr msg) {
    if (msg->data) {
      base_done_ = true;
    }
  }

  void odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    base_x_ = msg->pose.pose.position.x;
    base_y_ = msg->pose.pose.position.y;
    base_yaw_ = yaw_from_quat(msg->pose.pose.orientation);
    has_odom_ = true;
  }

  void target_cb(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    if (!following_active_) return;
    std::lock_guard<std::mutex> lock(mtx_);
    if (msg->header.frame_id == "odom") {
      const double wy = msg->pose.position.y;
      const double wz = msg->pose.position.z;
      const double wyaw = yaw_from_quat(msg->pose.orientation);
      const double wpitch = pitch_from_quat(msg->pose.orientation);
      const double alpha = has_wire_target_ ? 0.55 : 1.0;
      wire_x_odom_ = msg->pose.position.x;
      wire_y_odom_ = has_wire_target_ ? ((1.0 - alpha) * wire_y_odom_ + alpha * wy) : wy;
      wire_z_odom_ = has_wire_target_ ? ((1.0 - alpha) * wire_z_odom_ + alpha * wz) : wz;
      wire_yaw_odom_ = has_wire_target_ ? ((1.0 - 0.35) * wire_yaw_odom_ + 0.35 * wyaw) : wyaw;
      wire_pitch_odom_ = has_wire_target_ ? ((1.0 - 0.35) * wire_pitch_odom_ + 0.35 * wpitch) : wpitch;
      has_wire_target_ = true;
    }
  }

  void contact_cb(const ros_gz_interfaces::msg::Contacts::SharedPtr msg) {
    if (!following_active_ || msg->contacts.empty()) return;
    bool hit_wire = false;
    for (const auto & c : msg->contacts) {
      if (c.collision1.name.find("wire") != std::string::npos ||
          c.collision2.name.find("wire") != std::string::npos)
      {
        hit_wire = true;
        break;
      }
    }
    if (!hit_wire) return;
    rclcpp::Time now = get_clock()->now();
    std::lock_guard<std::mutex> lock(mtx_);
    if ((now - last_contact_time_).seconds() > 0.35) {
      ++contact_count_;
      last_contact_time_ = now;
      RCLCPP_WARN(get_logger(), "Ring-wire CONTACT detected! count=%d", contact_count_);
    }
  }

  void update_x_des_from_odom_locked() {
    if (!following_active_ || !has_wire_target_ || !has_odom_) return;

    const double c = std::cos(base_yaw_);
    const double s = std::sin(base_yaw_);
    const double lx = base_x_ + iiwa_base_x_ * c;
    const double ly = base_y_ + iiwa_base_x_ * s;
    const double lz = iiwa_base_z_;

    // Evaluate wire point along local tangent at comfortable reach x_odom = lx + nominal_reach_x_ * c
    const double x_nom = lx + nominal_reach_x_ * c;
    const double dx_along = std::clamp(x_nom - wire_x_odom_, -0.05, 0.05);
    const double dy_dx = std::clamp(std::tan(wire_yaw_odom_), -1.1, 1.1);
    const double dz_dx = std::clamp(-std::tan(wire_pitch_odom_), -0.5, 0.5);

    const double x_w = wire_x_odom_ + dx_along;
    const double y_w = wire_y_odom_ + dy_dx * dx_along;
    const double z_w = wire_z_odom_ + dz_dx * dx_along;

    // Exact 200 Hz transform from odom to link_0 (eliminates lateral drag during base yaw)
    const double dx = x_w - lx;
    const double dy = y_w - ly;
    const double tx = std::clamp(c * dx + s * dy, 0.58, 0.76);
    const double ty = std::clamp(-s * dx + c * dy, -0.45, 0.45);
    const double tz = std::clamp(z_w - lz, 0.55, 0.88);

    x_des_.p = KDL::Vector(tx, ty, tz);

    // Align ring plane perpendicular to local 3D wire tangent (Yaw + Pitch) and counter-rotate base yaw
    const double rel_yaw = std::clamp(wire_yaw_odom_ - base_yaw_, -0.60, 0.60);
    const double rel_pitch = enable_pitch_align_
      ? std::clamp(wire_pitch_odom_, -max_pitch_align_, max_pitch_align_)
      : 0.0;
    x_des_.M = KDL::Rotation::RotZ(rel_yaw) * KDL::Rotation::RotY(rel_pitch);
  }

  void control_loop_locked() {
    update_x_des_from_odom_locked();

    KDL::Frame x_curr;
    fk_solver_->JntToCart(q_, x_curr);

    KDL::Jacobian J_kdl(7);
    jac_solver_->JntToJac(q_, J_kdl);
    Eigen::Matrix<double, 6, 7> J = J_kdl.data;

    KDL::JntArray grav(7);
    dyn_param_->JntToGravity(q_, grav);

    // 6D Cartesian pose error (x_des - x_curr)
    Eigen::Matrix<double, 6, 1> e_cart;
    KDL::Vector ep = x_des_.p - x_curr.p;
    KDL::Vector er = 0.5 * (
      x_curr.M.UnitX() * x_des_.M.UnitX() +
      x_curr.M.UnitY() * x_des_.M.UnitY() +
      x_curr.M.UnitZ() * x_des_.M.UnitZ());
    e_cart << ep.x(), ep.y(), ep.z(), er.x(), er.y(), er.z();
    const double yz_err = std::hypot(ep.y(), ep.z());
    last_err_norm_ = yz_err;

    // Publish cross-sectional YZ tracking error at ~50 Hz for bidirectional base speed adaptation
    if (following_active_ && (++pub_div_ % 4 == 0)) {
      std_msgs::msg::Float64 err_msg;
      err_msg.data = yz_err;
      err_pub_->publish(err_msg);
    }

    // Anti-windup Cartesian integral for sub-centimeter steady-state tracking
    if (following_active_) {
      ep_int_ += e_cart.head<3>() * 0.005;
      for (int i = 0; i < 3; ++i) {
        ep_int_(i) = std::clamp(ep_int_(i), -0.035, 0.035);
      }
    } else {
      ep_int_ *= 0.95;
    }

    Eigen::Matrix<double, 7, 1> dq_eig;
    for (int i = 0; i < 7; ++i) dq_eig(i) = dq_(i);
    Eigen::Matrix<double, 6, 1> dx_curr = J * dq_eig;

    Eigen::Matrix<double, 6, 1> F_cart;
    F_cart.head<3>() = kp_pos_ * e_cart.head<3>() + ki_pos_ * ep_int_ - kd_pos_ * dx_curr.head<3>();
    F_cart.tail<3>() = kp_rot_ * e_cart.tail<3>() - kd_rot_ * dx_curr.tail<3>();

    Eigen::Matrix<double, 7, 1> tau_task = J.transpose() * F_cart;

    // Nullspace posture regulation towards q_home
    Eigen::Matrix<double, 7, 1> q_err;
    for (int i = 0; i < 7; ++i) q_err(i) = q_home_(i) - q_(i);
    Eigen::Matrix<double, 7, 1> tau_null_raw = kp_null_ * q_err - kd_null_ * dq_eig;
    Eigen::MatrixXd J_pinv = J.completeOrthogonalDecomposition().pseudoInverse();
    Eigen::Matrix<double, 7, 7> N = Eigen::Matrix<double, 7, 7>::Identity() - J_pinv * J;
    Eigen::Matrix<double, 7, 1> tau_null = N * tau_null_raw;

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.resize(7);
    const double max_tau[7] = {150.0, 150.0, 100.0, 100.0, 60.0, 30.0, 20.0};
    const double kd_j[7] = {2.5, 2.5, 1.8, 1.5, 0.4, 0.2, 0.08};
    for (int i = 0; i < 7; ++i) {
      double t = tau_task(i) + tau_null(i) + grav(i) - kd_j[i] * dq_eig(i);
      cmd.data[i] = std::clamp(t, -max_tau[i], max_tau[i]);
    }
    effort_pub_->publish(cmd);
  }

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const WireFollow::Goal>)
  {
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleWireFollow>) {
    following_active_ = false;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleWireFollow> goal_handle) {
    std::thread([this, goal_handle]() {
      const auto goal = goal_handle->get_goal();
      {
        std::lock_guard<std::mutex> lock(mtx_);
        contact_count_ = 0;
        ep_int_.setZero();
        has_wire_target_ = false;
        last_contact_time_ = get_clock()->now() - rclcpp::Duration::from_seconds(1.0);
      }
      base_done_ = false;
      auto result = std::make_shared<WireFollow::Result>();

      if (goal->thread_first) {
        KDL::Vector p_start;
        {
          std::lock_guard<std::mutex> lock(mtx_);
          p_start = x_des_.p;
        }
        KDL::Vector p_wire(nominal_reach_x_, 0.0, wire_start_z_ - iiwa_base_z_);
        const rclcpp::Time t_app_start = get_clock()->now();
        const double app_dur = 1.5;
        while (rclcpp::ok()) {
          if (goal_handle->is_canceling()) {
            following_active_ = false;
            result->success = false;
            result->contact_count = contact_count_;
            goal_handle->canceled(result);
            return;
          }
          double s = std::clamp((get_clock()->now() - t_app_start).seconds() / app_dur, 0.0, 1.0);
          {
            std::lock_guard<std::mutex> lock(mtx_);
            x_des_.p = p_start * (1.0 - s) + p_wire * s;
            x_des_.M = KDL::Rotation::Identity();
          }
          if (s >= 1.0) break;
          std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        following_active_ = true;
        const rclcpp::Time t_center = get_clock()->now();
        while (rclcpp::ok() && (get_clock()->now() - t_center).seconds() < 1.2) {
          if (goal_handle->is_canceling()) {
            following_active_ = false;
            result->success = false;
            result->contact_count = contact_count_;
            goal_handle->canceled(result);
            return;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
      }

      following_active_ = true;
      std_msgs::msg::Bool th_msg;
      th_msg.data = true;
      threaded_pub_->publish(th_msg);
      RCLCPP_INFO(get_logger(), "WireFollow active (ring visually centered on wire start, base ready).");

      auto feedback = std::make_shared<WireFollow::Feedback>();
      const double total = std::max(1.0, goal->duration_sec);
      const rclcpp::Time start = get_clock()->now();

      while (rclcpp::ok()) {
        if (goal_handle->is_canceling()) {
          following_active_ = false;
          result->success = false;
          result->contact_count = contact_count_;
          goal_handle->canceled(result);
          return;
        }
        double elapsed = (get_clock()->now() - start).seconds();
        feedback->progress = std::min(1.0, elapsed / total);
        feedback->tracking_error = last_err_norm_;
        feedback->current_contacts = contact_count_;
        goal_handle->publish_feedback(feedback);

        if (base_done_ || elapsed >= total) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }

      following_active_ = false;
      result->success = true;
      result->contact_count = contact_count_;
      goal_handle->succeed(result);
      RCLCPP_INFO(get_logger(), "WireFollow finished! contacts=%d, base_done=%d", contact_count_, (int)base_done_);
    }).detach();
  }

  const std::array<std::string, 7> joint_names_{
    "joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6", "joint_a7"};
  std::string base_link_, ee_link_;
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
  std::unique_ptr<KDL::ChainDynParam> dyn_param_;

  KDL::JntArray q_, dq_, q_home_;
  KDL::Frame x_des_;
  Eigen::Vector3d ep_int_;
  double kp_pos_, kd_pos_, ki_pos_, kp_rot_, kd_rot_, kp_null_, kd_null_;
  double iiwa_base_x_, iiwa_base_z_, nominal_reach_x_, wire_start_z_, max_pitch_align_;
  bool enable_pitch_align_;
  std::atomic<double> last_err_norm_{0.0};
  bool has_state_;
  bool has_odom_;
  bool has_wire_target_;
  double base_x_{0.0}, base_y_{0.0}, base_yaw_{0.0};
  double wire_x_odom_{0.5}, wire_y_odom_{0.0}, wire_z_odom_{0.90};
  double wire_yaw_odom_{0.0}, wire_pitch_odom_{0.0};
  std::atomic<bool> following_active_;
  std::atomic<bool> base_done_;
  int contact_count_;
  int pub_div_;
  rclcpp::Time last_contact_time_;
  std::mutex mtx_;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr effort_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr threaded_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr err_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr target_sub_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr contact_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr base_done_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp_action::Server<WireFollow>::SharedPtr action_server_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<IiwaWireEffortNode>());
  rclcpp::shutdown();
  return 0;
}
