// Experimental controller. Fake-hardware tests do not establish physical safety.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <ruckig/ruckig.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/u_int8.hpp>

namespace uarm_fr3_follow_controller {
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using Clock = std::chrono::steady_clock;
// Existing franka_description FR3 limits are more conservative than the FCI hard limits.
constexpr std::array<double, 7> lo{-2.7437,-1.7837,-2.9007,-3.0421,-2.8065,0.5445,-3.0159};
constexpr std::array<double, 7> hi{ 2.7437, 1.7837, 2.9007,-0.1518, 2.8065,4.5169, 3.0159};
constexpr double kMargin = 0.20;
constexpr std::array<double, 7> kKp{180.0, 180.0, 180.0, 180.0, 80.0, 50.0, 20.0};
constexpr std::array<double, 7> kKd{ 18.0,  18.0,  18.0,  18.0,  8.0,  5.0,  2.5};
constexpr std::array<double, 7> kMaxTau{20.0, 20.0, 20.0, 20.0, 8.0, 8.0, 5.0};
constexpr double kMaxTauRateStep = 0.5;
constexpr int64_t kTimeoutNs = 150000000;
struct Target {
  std::array<double, 7> q{};
  Clock::time_point received{};
  int64_t stamp_ns{0};
  bool present{false};
};
class RelativeFollower final : public controller_interface::ControllerInterface {
 public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    controller_interface::InterfaceConfiguration c;
    c.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (int i=1;i<=7;i++) c.names.push_back("fr3_joint"+std::to_string(i)+"/effort");
    return c;
  }
  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    controller_interface::InterfaceConfiguration c;
    c.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (int i=1;i<=7;i++) c.names.push_back("fr3_joint"+std::to_string(i)+"/position");
    for (int i=1;i<=7;i++) c.names.push_back("fr3_joint"+std::to_string(i)+"/velocity");
    return c;
  }
  CallbackReturn on_init() override {
    auto_declare<bool>("allow_real_hardware", false);
    auto_declare<double>("max_relative_rad", 0.35);
    auto_declare<std::vector<int64_t>>("allowed_joints", {1,2,3,4,5,6,7});
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    max_relative_=get_node()->get_parameter("max_relative_rad").as_double();
    const auto axes=get_node()->get_parameter("allowed_joints").as_integer_array();
    if (!std::isfinite(max_relative_) || max_relative_ < 0.21 || max_relative_ > 3.5 || axes.empty()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid relative limit or no allowed joints");
      return CallbackReturn::ERROR;
    }
    allowed_.fill(false);
    for (const auto axis : axes) {
      if (axis < 1 || axis > 7 || allowed_[axis-1]) return CallbackReturn::ERROR;
      allowed_[axis-1]=true;
    }
    auto client=std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "robot_state_publisher");
    if (!client->wait_for_service(std::chrono::seconds(5))) return CallbackReturn::ERROR;
    auto future=client->get_parameters({"robot_description"});
    if (future.wait_for(std::chrono::seconds(5))!=std::future_status::ready) return CallbackReturn::ERROR;
    auto params=future.get();
    if (params.empty()) return CallbackReturn::ERROR;
    const auto xml=params[0].as_string();
    const bool fake=xml.find("<plugin>fake_components/GenericSystem</plugin>")!=std::string::npos;
    const bool real=xml.find("franka_hardware/FrankaHardwareInterface")!=std::string::npos;
    if ((!fake || real) && !(real && !fake && get_node()->get_parameter("allow_real_hardware").as_bool())) {
      RCLCPP_ERROR(get_node()->get_logger(), "Refusing hardware: real operation disabled by default");
      return CallbackReturn::ERROR;
    }
    if (real) RCLCPP_WARN(get_node()->get_logger(), "EXPERIMENTAL: real FR3 execution not validated");
    sub_=get_node()->create_subscription<sensor_msgs::msg::JointState>(
      "~/target", rclcpp::QoS(1).reliable(), [this](sensor_msgs::msg::JointState::SharedPtr m) {
        if (!active_.load()) return;
        Target t; t.received=Clock::now(); t.present=true;
        t.stamp_ns=static_cast<int64_t>(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
        const auto now=get_node()->get_clock()->now().nanoseconds();
        const auto last=last_stamp_.load();
        bool valid=m->name.size()==7 && m->position.size()==7 && m->header.stamp.nanosec < 1000000000U &&
          t.stamp_ns>last && t.stamp_ns>activation_stamp_.load() &&
          now-t.stamp_ns<=kTimeoutNs && t.stamp_ns-now<=20000000;
        for (size_t i=0;i<7 && valid;i++) {
          const std::string name="fr3_joint"+std::to_string(i+1);
          auto it=std::find(m->name.begin(),m->name.end(),name);
          if (it==m->name.end() || std::count(m->name.begin(),m->name.end(),name)!=1) {valid=false; break;}
          t.q[i]=m->position[static_cast<size_t>(it-m->name.begin())];
          if (!std::isfinite(t.q[i]) || t.q[i]<lo[i]+kMargin || t.q[i]>hi[i]-kMargin) valid=false;
        }
        if (!valid) {fault_.store(true); return;}
        last_stamp_.store(t.stamp_ns);
        target_.writeFromNonRT(t);
      });
    stop_sub_=get_node()->create_subscription<std_msgs::msg::Empty>(
      "~/stop", rclcpp::QoS(1).reliable(), [this](std_msgs::msg::Empty::SharedPtr) { if (active_.load()) fault_.store(true); });
    auto pub=get_node()->create_publisher<std_msgs::msg::UInt8>("~/state", rclcpp::QoS(1));
    status_=std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::UInt8>>(pub);
    auto telemetry=get_node()->create_publisher<sensor_msgs::msg::JointState>("~/trajectory", rclcpp::QoS(10));
    trajectory_=std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(telemetry);
    trajectory_->msg_.name.reserve(7);
    for (int i=1;i<=7;i++) trajectory_->msg_.name.push_back("fr3_joint"+std::to_string(i));
    trajectory_->msg_.position.resize(7); trajectory_->msg_.velocity.resize(7);
    trajectory_->msg_.effort.resize(7); // Diagnostic acceleration, not torque.
    auto ref_pub=get_node()->create_publisher<sensor_msgs::msg::JointState>("~/reference", rclcpp::QoS(1).reliable().transient_local());
    reference_=std::make_shared<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(ref_pub);
    reference_->msg_.name=trajectory_->msg_.name;
    reference_->msg_.position.resize(7);
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    active_.store(false);
    initialized_=false; braking_=false; settled_=false; reference_sent_=false; first_target_=false;
    last_now_=0; last_status_=255; telemetry_counter_=0; last_tau_.fill(0.0);
    target_.writeFromNonRT(Target{});
    last_stamp_.store(0);
    activation_stamp_.store(get_node()->get_clock()->now().nanoseconds());
    activated_=Clock::now();
    fault_.store(false);
    active_.store(true);
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    active_.store(false);
    return CallbackReturn::SUCCESS;
  }
  controller_interface::return_type update(const rclcpp::Time& now, const rclcpp::Duration& period) override {
    if (!initialized_) {
      for (size_t i=0;i<7;i++) {
        const double q=state_interfaces_[i].get_value(), v=state_interfaces_[i+7].get_value();
        if (!std::isfinite(q) || !std::isfinite(v) || std::abs(v)>0.005 || q<lo[i]+kMargin || q>hi[i]-kMargin) {
          RCLCPP_ERROR(get_node()->get_logger(), "Initial state not stationary or inside margin");
          return controller_interface::return_type::ERROR;
        }
        in_.current_position[i]=q; in_.target_position[i]=q; filtered_[i]=q; origin_[i]=q;
        in_.current_velocity[i]=0.; in_.current_acceleration[i]=0.;
        in_.target_velocity[i]=0.; in_.target_acceleration[i]=0.;
        in_.max_velocity[i]=0.8; in_.max_acceleration[i]=2.5; in_.max_jerk[i]=15.0;
        last_tau_[i]=0.0; command_interfaces_[i].set_value(0.0);
      }
      initialized_=true;
      last_now_=now.nanoseconds();
      publish_status(0);
      return controller_interface::return_type::OK;
    }
    const double dt=period.seconds();
    if (!std::isfinite(dt) || dt<=0.0 || dt>0.020 || now.nanoseconds()<last_now_) fault_.store(true);
    last_now_=now.nanoseconds();
    const Target* t=target_.readFromRT();
    if (!reference_sent_ && reference_->trylock()) {
      const auto stamp=rclcpp::Time(activation_stamp_.load());
      reference_->msg_.header.stamp=stamp;
      for (size_t i=0;i<7;i++) reference_->msg_.position[i]=origin_[i];
      reference_->unlockAndPublish(); reference_sent_=true;
    }
    if (t->present && !first_target_) {
      for (size_t i=0;i<7;i++) if (t->q[i]!=origin_[i]) fault_.store(true);
      first_target_=true;
    }
    const auto steady_now=Clock::now();
    const auto elapsed=std::chrono::duration_cast<std::chrono::nanoseconds>(steady_now-(t->present?t->received:activated_)).count();
    if (elapsed>kTimeoutNs || (t->present && (now.nanoseconds()-t->stamp_ns>kTimeoutNs || t->stamp_ns-now.nanoseconds()>20000000))) fault_.store(true);
    for (size_t i=0;i<7;i++) {
      const double q=state_interfaces_[i].get_value();
      if (!std::isfinite(q) || q<=lo[i] || q>=hi[i] ||
          std::abs(q-origin_[i])>max_relative_ || std::abs(q-in_.current_position[i])>0.25) fault_.store(true);
    }
    if (fault_.load()) braking_=true;
    if (!braking_ && t->present) {
      const double alpha=0.001/(0.025+0.001);
      // Reserve 0.20 rad inside the requested envelope for bounded-jerk braking.
      const double command_limit=max_relative_-0.20;
      for (size_t i=0;i<7;i++) {
        const double desired=allowed_[i] ? std::clamp(t->q[i], origin_[i]-command_limit, origin_[i]+command_limit) : origin_[i];
        filtered_[i]+=alpha*(desired-filtered_[i]); in_.target_position[i]=filtered_[i];
      }
    }
    in_.control_interface=braking_ ? ruckig::ControlInterface::Velocity : ruckig::ControlInterface::Position;
    if (braking_) { in_.target_velocity.fill(0.); in_.target_acceleration.fill(0.); }
    // The measured cycle period drives the trajectory generator; an invalid/long cycle latches a stop.
    otg_.delta_time=0.001;
    const auto result=otg_.update(in_,out_);
    if (result!=ruckig::Result::Working && result!=ruckig::Result::Finished) return controller_interface::return_type::ERROR;
    for (size_t i=0;i<7;i++) {
      const double q_cmd=out_.new_position[i], v_cmd=out_.new_velocity[i];
      if (!std::isfinite(q_cmd) || q_cmd<=lo[i] || q_cmd>=hi[i] || std::abs(q_cmd-origin_[i])>max_relative_) return controller_interface::return_type::ERROR;
      const double q_meas=state_interfaces_[i].get_value(), dq_meas=state_interfaces_[i+7].get_value();
      double tau = kKp[i]*(q_cmd - q_meas) + kKd[i]*(v_cmd - dq_meas);
      tau = std::clamp(tau, -kMaxTau[i], kMaxTau[i]);
      tau = std::clamp(tau, last_tau_[i] - kMaxTauRateStep, last_tau_[i] + kMaxTauRateStep);
      last_tau_[i] = tau;
      command_interfaces_[i].set_value(tau);
    }
    out_.pass_to_input(in_);
    if (++telemetry_counter_ >= 10 && trajectory_->trylock()) {
      telemetry_counter_=0; trajectory_->msg_.header.stamp=now;
      for (size_t i=0;i<7;i++) {
        trajectory_->msg_.position[i]=out_.new_position[i];
        trajectory_->msg_.velocity[i]=out_.new_velocity[i];
        trajectory_->msg_.effort[i]=out_.new_acceleration[i];
      }
      trajectory_->unlockAndPublish();
    }
    if (braking_ && result==ruckig::Result::Finished) settled_=true;
    publish_status(braking_ ? (settled_?3:2) : (t->present?1:0));
    return controller_interface::return_type::OK;
  }
 private:
  void publish_status(uint8_t value) {
    if (value!=last_status_ && status_ && status_->trylock()) {
      status_->msg_.data=value; status_->unlockAndPublish(); last_status_=value;
    }
  }
  std::atomic<bool> active_{false},fault_{false};
  std::atomic<int64_t> last_stamp_{0},activation_stamp_{0};
  bool initialized_{false},braking_{false},settled_{false},reference_sent_{false},first_target_{false};
  uint8_t last_status_{255}; int64_t last_now_{0}; Clock::time_point activated_{};
  unsigned telemetry_counter_{0};
  double max_relative_{0.35};
  std::array<double,7> filtered_{},origin_{},last_tau_{};
  std::array<bool,7> allowed_{};
  ruckig::Ruckig<7> otg_{0.001};
  ruckig::InputParameter<7> in_{};
  ruckig::OutputParameter<7> out_{};
  realtime_tools::RealtimeBuffer<Target> target_{};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_sub_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::UInt8>> status_;
  std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> trajectory_;
  std::shared_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> reference_;
};
}
PLUGINLIB_EXPORT_CLASS(uarm_fr3_follow_controller::RelativeFollower, controller_interface::ControllerInterface)
