// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Mounts a payload model on robots with vertical pivots (revolute joints),
// the way a real carrying rig is built.
//
// Why a mount: it is how a carrying rig is built, and it keeps the payload
// on the robots regardless of contact modelling. Each robot can still turn
// under the payload (the allocator holds their headings), but the payload
// goes where the robots go, and if the formation deforms the mounts push
// back like real ones would. The payload model must set
// <allow_auto_disable>false</allow_auto_disable>: ODE puts a resting body to
// sleep, a sleeping body behaves as static world, and the mounts then pin
// the robots in place (measured as ~75% wheel slip).
//
// Joints can only join links of different models at runtime through the
// physics engine, hence a plugin. Attached to the payload model:
//
//   <plugin name="mount" filename="libpayload_mount.so">
//     <robots>robot1 robot2</robots>        <!-- model names -->
//     <robot_link>base_footprint</robot_link>
//   </plugin>
//
// Pivots are placed at each robot's position when the payload spawns.

#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>

namespace robochief_gazebo
{

class PayloadMount : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    std::istringstream robots(sdf->Get<std::string>("robots"));
    for (std::string r; robots >> r;) {robots_.push_back(r);}
    robot_link_ = sdf->HasElement("robot_link") ?
      sdf->Get<std::string>("robot_link") : "base_footprint";
    // Attach on the first update, not in Load: the payload's own link is only
    // fully initialised in the physics engine by then.
    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      [this](const gazebo::common::UpdateInfo &) {Attach();});
  }

private:
  void Attach()
  {
    update_.reset();
    auto world = model_->GetWorld();
    auto payload = model_->GetLink();   // canonical link
    for (const auto & name : robots_) {
      auto robot = world->ModelByName(name);
      auto link = robot ? robot->GetLink(robot_link_) : nullptr;
      if (!link) {
        gzerr << "payload_mount: no link " << name << "::" << robot_link_ << "\n";
        continue;
      }
      // Pivot at the robot's position, expressed in the payload (child) frame.
      const auto pivot = payload->WorldPose().Inverse() *
        ignition::math::Pose3d(link->WorldPose().Pos(), ignition::math::Quaterniond::Identity);
      auto joint = world->Physics()->CreateJoint("revolute", model_);
      joint->SetName("mount_" + name);
      joint->Load(link, payload, ignition::math::Pose3d(pivot.Pos(), ignition::math::Quaterniond::Identity));
      joint->Init();
      joint->SetAxis(0, ignition::math::Vector3d::UnitZ);
      joints_.push_back(joint);
      gzmsg << "payload_mount: pivot on " << name << " at " << pivot.Pos() << "\n";
    }
  }

  gazebo::physics::ModelPtr model_;
  std::vector<std::string> robots_;
  std::string robot_link_;
  std::vector<gazebo::physics::JointPtr> joints_;
  gazebo::event::ConnectionPtr update_;
};

GZ_REGISTER_MODEL_PLUGIN(PayloadMount)

}  // namespace robochief_gazebo
