#include <algorithm>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

namespace go2_d1_bringup
{

class JointPositionControl : public gazebo::ModelPlugin
{
public:
  void Load(gazebo::physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    model_ = model;
    node_ = gazebo_ros::Node::Get(sdf);

    for (const auto & joint : model_->GetJoints()) {
      if (joint->GetType() == gazebo::physics::Joint::FIXED_JOINT) {
        continue;
      }
      joints_[joint->GetName()] = joint;
      targets_[joint->GetName()] = joint->Position(0);
    }

    const std::string topic = sdf->HasElement("topic") ?
      sdf->Get<std::string>("topic") : "/go2_d1/set_joint_trajectory";
    sub_ = node_->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      topic, rclcpp::QoS(10),
      [this](const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const size_t count = std::min(msg->joint_names.size(), msg->points.empty() ? 0 : msg->points.back().positions.size());
        if (msg->points.empty()) {
          return;
        }
        const auto & point = msg->points.back();
        for (size_t i = 0; i < count; ++i) {
          if (joints_.count(msg->joint_names[i]) == 0) {
            continue;
          }
          targets_[msg->joint_names[i]] = point.positions[i];
        }
      });

    update_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&JointPositionControl::OnUpdate, this));
    RCLCPP_INFO(node_->get_logger(), "Joint position control ready on %s", topic.c_str());
  }

private:
  void OnUpdate()
  {
    std::map<std::string, double> targets;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      targets = targets_;
    }

    for (auto & item : joints_) {
      auto joint = item.second;
      const double target = targets[item.first];
      const double position = joint->Position(0);
      const double velocity = joint->GetVelocity(0);
      const bool finger = item.first.find("Joint_L") != std::string::npos ||
        item.first.find("Joint_R") != std::string::npos;
      const bool head = item.first.find("Head_lower_joint") != std::string::npos ||
        item.first.find("front_camera_joint") != std::string::npos;
      const bool leg = item.first.find("_hip_joint") != std::string::npos ||
        item.first.find("_thigh_joint") != std::string::npos ||
        item.first.find("_calf_joint") != std::string::npos;

      double kp = 90.0;
      double kd = 2.4;
      double limit = 28.0;
      if (head) {
        // Pan/tilt head carrying the front camera: gentle gains keep it smooth.
        kp = 3.0;
        kd = 0.35;
        limit = 2.5;
      } else if (finger) {
        kp = 1400.0;
        kd = 14.0;
        limit = 22.0;
      } else if (leg) {
        kp = 70.0;
        kd = 2.0;
        limit = 40.0;
      }

      double effort = kp * (target - position) - kd * velocity;
      effort = std::max(-limit, std::min(limit, effort));
      const bool wrist = item.first.find("d1_Joint4") != std::string::npos ||
        item.first.find("d1_Joint5") != std::string::npos ||
        item.first.find("d1_Joint6") != std::string::npos;
      if (wrist) {
        // Wrist URDF effort is too small, but a huge fmax destabilizes the arm.
        joint->SetParam("fmax", 0, 4.0);
      }
      joint->SetForce(0, effort);
    }
  }

  gazebo::physics::ModelPtr model_;
  gazebo_ros::Node::SharedPtr node_;
  gazebo::event::ConnectionPtr update_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_;
  std::map<std::string, gazebo::physics::JointPtr> joints_;
  std::map<std::string, double> targets_;
  std::mutex mutex_;
};

}  // namespace go2_d1_bringup

GZ_REGISTER_MODEL_PLUGIN(go2_d1_bringup::JointPositionControl)
