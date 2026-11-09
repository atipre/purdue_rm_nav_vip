// SPDX-License-Identifier: Apache-2.0
// Original Purdue proxy: planar body-wrench servo, not wheel/roller dynamics.
#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/Conversions.hh>
#include <ignition/msgs/odometry.pb.h>
#include <ignition/msgs/pose_v.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include "prm_sentry_interfaces/command_policy.hpp"
#include "prm_sentry_sim/planar.hpp"

namespace prm_sentry_sim
{
namespace gz = ignition::gazebo;
double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
class GuardedOmniDrive : public gz::System, public gz::ISystemConfigure,
  public gz::ISystemPreUpdate
{
public:
  ~GuardedOmniDrive() override
  {
    if (!command_topic_.empty()) {node_.Unsubscribe(command_topic_);}
  }
  void Configure(const gz::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::EntityComponentManager & ecm, gz::EventManager &) override
  {
    link_ = gz::Link(gz::Model(entity).LinkByName(ecm, "base_link"));
    if (!link_.Valid(ecm)) {throw std::runtime_error("GuardedOmniDrive requires base_link");}
    odom_child_frame_ = sdf->Get<std::string>("odom_child_frame", "base_link").first;
    if (odom_child_frame_ != "base_link" && odom_child_frame_ != "base_footprint") {
      throw std::invalid_argument("Unsupported odometry child frame");
    }
    const double max_v = sdf->Get<double>("max_linear_speed", 0.5).first;
    const double max_w = sdf->Get<double>("max_angular_speed", 1.0).first;
    policy_ = std::make_unique<prm_sentry::CommandPolicy>(max_v, max_w,
      sdf->Get<double>("command_timeout", 0.5).first, true);
    mass_ = sdf->Get<double>("total_mass", 20.0).first;
    gain_ = sdf->Get<double>("velocity_gain", 10.0).first;
    max_accel_ = sdf->Get<double>("max_acceleration", 1.0).first;
    yaw_gain_ = sdf->Get<double>("yaw_torque_gain", 10.0).first;
    max_torque_ = sdf->Get<double>("max_torque", 15.0).first;
    odom_linear_scale_ = sdf->Get<double>("odom_linear_scale", 1.0).first;
    odom_yaw_scale_ = sdf->Get<double>("odom_yaw_scale", 1.0).first;
    for (const double scale : {odom_linear_scale_, odom_yaw_scale_}) {
      if (!std::isfinite(scale) || scale < .5 || scale > 1.5) {throw std::invalid_argument("Invalid synthetic odometry scale");}
    }
    for (const double value : {mass_, gain_, max_accel_, yaw_gain_, max_torque_}) {
      if (!std::isfinite(value) || value <= 0) {throw std::invalid_argument("Invalid omni servo parameters");}
    }
    link_.EnableVelocityChecks(ecm);
    command_topic_ = sdf->Get<std::string>("topic", "/sim/chassis/cmd_vel").first;
    if (!node_.Subscribe(command_topic_, &GuardedOmniDrive::receive, this)) {
      throw std::runtime_error("Cannot subscribe to simulator chassis commands");
    }
    odom_pub_ = node_.Advertise<ignition::msgs::Odometry>("/sim/odom");
    tf_pub_ = node_.Advertise<ignition::msgs::Pose_V>("/sim/tf");
  }

  void clear_state()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (policy_) {policy_->clear();}
    pose_ = {}; last_publish_ = std::chrono::steady_clock::duration::zero();
  }

  void PreUpdate(const gz::UpdateInfo & info, gz::EntityComponentManager & ecm) override
  {
    if (!policy_) {return;}
    if (info.simTime < last_sim_time_ || info.dt < std::chrono::steady_clock::duration::zero()) {clear_state();}
    last_sim_time_ = info.simTime;
    if (info.paused || info.dt < std::chrono::steady_clock::duration::zero()) {return;}
    prm_sentry::Command command;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      command = policy_->sample(steady_seconds());
    }
    const auto rotation = gz::worldPose(link_.Entity(), ecm).Rot();
    const auto linear = link_.WorldLinearVelocity(ecm);
    const auto angular = link_.WorldAngularVelocity(ecm);
    if (!linear || !angular) {return;}  // Physics populates on its first update.
    const auto body = world_to_body(linear->X(), linear->Y(), rotation.Yaw());
    double fx = mass_*gain_*(command[0]-body.x);
    double fy = mass_*gain_*(command[1]-body.y);
    const double force = std::hypot(fx, fy), limit = mass_*max_accel_;
    if (force > limit) {fx *= limit/force; fy *= limit/force;}
    const auto world_force = body_to_world(fx, fy, rotation.Yaw());
    const double torque = std::clamp(yaw_gain_*(command[5]-angular->Z()), -max_torque_, max_torque_);
    link_.AddWorldWrench(ecm, {world_force.x, world_force.y, 0}, {0, 0, torque});

    // Open-loop command dead reckoning. This is explicitly NOT wheel feedback or truth.
    pose_ = integrate(pose_, command[0]*odom_linear_scale_, command[1]*odom_linear_scale_, command[5]*odom_yaw_scale_,
      std::chrono::duration<double>(info.dt).count());
    if (info.simTime-last_publish_ < std::chrono::milliseconds(20)) {return;}
    last_publish_ = info.simTime;
    ignition::msgs::Odometry odom;
    odom.mutable_header()->mutable_stamp()->CopyFrom(gz::convert<ignition::msgs::Time>(info.simTime));
    auto * parent = odom.mutable_header()->add_data(); parent->set_key("frame_id"); parent->add_value("odom");
    auto * child = odom.mutable_header()->add_data(); child->set_key("child_frame_id"); child->add_value(odom_child_frame_);
    odom.mutable_pose()->mutable_position()->set_x(pose_.x);
    odom.mutable_pose()->mutable_position()->set_y(pose_.y);
    odom.mutable_pose()->mutable_orientation()->set_w(std::cos(pose_.yaw/2));
    odom.mutable_pose()->mutable_orientation()->set_z(std::sin(pose_.yaw/2));
    odom.mutable_twist()->mutable_linear()->set_x(command[0]*odom_linear_scale_);
    odom.mutable_twist()->mutable_linear()->set_y(command[1]*odom_linear_scale_);
    odom.mutable_twist()->mutable_angular()->set_z(command[5]*odom_yaw_scale_);
    odom_pub_.Publish(odom);
    ignition::msgs::Pose_V tf;
    auto * transform = tf.add_pose(); transform->CopyFrom(odom.pose());
    transform->mutable_header()->CopyFrom(odom.header()); tf_pub_.Publish(tf);
  }
private:
  void receive(const ignition::msgs::Twist & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    policy_->receive({msg.linear().x(), msg.linear().y(), msg.linear().z(),
      msg.angular().x(), msg.angular().y(), msg.angular().z()}, steady_seconds());
  }
  gz::Link link_;
  ignition::transport::Node::Publisher odom_pub_, tf_pub_;
  std::mutex mutex_;
  std::unique_ptr<prm_sentry::CommandPolicy> policy_;
  PlanarPose pose_;
  std::chrono::steady_clock::duration last_publish_{0};
  std::chrono::steady_clock::duration last_sim_time_{0};
  double mass_{20}, gain_{10}, max_accel_{1}, yaw_gain_{10}, max_torque_{15};
  double odom_linear_scale_{1.0}, odom_yaw_scale_{1.0};
  std::string command_topic_;
  std::string odom_child_frame_{"base_link"};
  // Destroy transport before the callback's policy and mutex.
  ignition::transport::Node node_;
};
}  // namespace prm_sentry_sim
IGNITION_ADD_PLUGIN(prm_sentry_sim::GuardedOmniDrive, ignition::gazebo::System,
  prm_sentry_sim::GuardedOmniDrive::ISystemConfigure,
  prm_sentry_sim::GuardedOmniDrive::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(prm_sentry_sim::GuardedOmniDrive, "prm_sentry_sim::GuardedOmniDrive")
