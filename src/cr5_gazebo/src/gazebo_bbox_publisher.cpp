#include <cmath>
#include <functional>
#include <string>
#include <unordered_set>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <rclcpp/rclcpp.hpp>

namespace gazebo
{
class GazeboBBoxPublisher : public WorldPlugin
{
public:
  GazeboBBoxPublisher() : WorldPlugin() {}

  void Load(physics::WorldPtr _world, sdf::ElementPtr _sdf) override
  {
    world_ = _world;
    ros_node_ = gazebo_ros::Node::Get(_sdf);

    // The AABBs are expressed in the GAZEBO world frame (scene origin), which is NOT the
    // TF/MoveIt "world" frame: the latter is the URDF root link and sits where the robot is
    // spawned (e.g. (0.2, -0.6, 0) in Gazebo coordinates). Labelling the markers "world"
    // would make TF consumers (e.g. RViz) draw them shifted by the robot spawn offset, so a
    // distinct frame name is used by default. Override with <frame_id> in the plugin SDF.
    if (_sdf && _sdf->HasElement("frame_id")) {
      frame_id_ = _sdf->Get<std::string>("frame_id");
    }

    pub_ = ros_node_->create_publisher<visualization_msgs::msg::MarkerArray>("/gazebo/model_bboxes", 10);
    joint_state_pub_ = ros_node_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    update_connection_ = event::Events::ConnectWorldUpdateBegin(std::bind(&GazeboBBoxPublisher::OnUpdate, this));
    last_publish_time_ = world_->SimTime();
    max_sim_time_ = world_->SimTime();
    RCLCPP_INFO(ros_node_->get_logger(),
      "Gazebo BBox Publisher Plugin loaded (Gazebo world AABB, frame_id='%s').", frame_id_.c_str());
  }

  void OnUpdate()
  {
    common::Time current_time = world_->SimTime();
    double dt = (current_time - last_publish_time_).Double();
    if (dt >= 0.0 && dt < 0.1) return;
    last_publish_time_ = current_time;

    if (current_time > max_sim_time_) {
      max_sim_time_ = current_time;
    } else if (current_time < max_sim_time_) {
      // Workaround for upstream ROS 2 Humble gazebo_ros2_control bug:
      // GazeboRosControlPrivate::Update() stops updating controllers (including joint_state_broadcaster)
      // after a simulation time reset until SimTime catches back up to the pre-reset timestamp.
      // Publish /joint_states directly from the Gazebo robot model during this recovery window
      // so robot_state_publisher and RViz2 keep the TF tree (world -> ... -> zed_optical_link) alive.
      physics::ModelPtr robot_model = world_->ModelByName("dobot_cr5");
      if (robot_model) {
        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = ros_node_->now();
        for (const auto &joint : robot_model->GetJoints()) {
          if (joint && joint->DOF() > 0) {
            js_msg.name.push_back(joint->GetName());
            js_msg.position.push_back(joint->Position(0));
            js_msg.velocity.push_back(joint->GetVelocity(0));
          }
        }
        if (!js_msg.name.empty()) {
          joint_state_pub_->publish(js_msg);
        }
      }
    }

    visualization_msgs::msg::MarkerArray msg;
    physics::Model_V models = world_->Models();
    int id = 0;

    for (auto const &model : models) {
      if (!model) continue;
      
      // BoundingBox() returns the AABB in the GAZEBO world frame (scene origin), see frame_id_.
      ignition::math::AxisAlignedBox world_bbox = model->BoundingBox();
      const auto &bmin = world_bbox.Min();
      const auto &bmax = world_bbox.Max();

      // Sanity check: if collision shapes are missing, broken, or uninitialized,
      // Gazebo returns garbage, infinite, NaN, or inverted values (e.g., 2e17). We ignore these.
      if (IsInvalidBBox(world_bbox)) {
        if (warned_invalid_models_.find(model->GetName()) == warned_invalid_models_.end()) {
          bool has_collision = false;
          bool only_plane_shapes = true;
          std::string bad_links;
          for (const auto & link : model->GetLinks()) {
            if (!link) continue;
            for (const auto & col : link->GetCollisions()) {
              if (!col) continue;
              has_collision = true;
              const auto shape = col->GetShape();
              if (!shape || !shape->HasType(physics::Base::PLANE_SHAPE)) {
                only_plane_shapes = false;
              }
            }
            if (IsInvalidBBox(link->BoundingBox())) {
              if (!bad_links.empty()) bad_links += ", ";
              bad_links += link->GetName();
            }
          }
          if (!(has_collision && only_plane_shapes) &&
              warned_invalid_models_.insert(model->GetName()).second) {
            RCLCPP_WARN(
              ros_node_->get_logger(),
              "Ignoring model '%s' due to invalid AABB: min=(%.3g, %.3g, %.3g), max=(%.3g, %.3g, %.3g), bad_links=[%s]",
              model->GetName().c_str(),
              bmin.X(), bmin.Y(), bmin.Z(),
              bmax.X(), bmax.Y(), bmax.Z(),
              bad_links.empty() ? "none" : bad_links.c_str());
          }
        }
        continue;
      }
      
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = frame_id_;
      marker.header.stamp = ros_node_->now();
      marker.ns = model->GetName();
      marker.id = id++;
      marker.type = visualization_msgs::msg::Marker::POINTS;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.scale.x = 0.02;
      marker.scale.y = 0.02;
      marker.color.g = 1.0f;
      marker.color.a = 1.0f;
      
      geometry_msgs::msg::Point p_min, p_max;
      p_min.x = bmin.X();
      p_min.y = bmin.Y();
      p_min.z = bmin.Z();
      
      p_max.x = bmax.X();
      p_max.y = bmax.Y();
      p_max.z = bmax.Z();
      
      marker.points.push_back(p_min);
      marker.points.push_back(p_max);
      
      msg.markers.push_back(marker);
    }
    
    pub_->publish(msg);
  }

private:
  static bool IsInvalidBBox(const ignition::math::AxisAlignedBox & bbox)
  {
    const auto & bmin = bbox.Min();
    const auto & bmax = bbox.Max();
    return !std::isfinite(bmin.X()) || !std::isfinite(bmin.Y()) || !std::isfinite(bmin.Z()) ||
           !std::isfinite(bmax.X()) || !std::isfinite(bmax.Y()) || !std::isfinite(bmax.Z()) ||
           std::abs(bmin.X()) > 1000.0 || std::abs(bmin.Y()) > 1000.0 || std::abs(bmin.Z()) > 1000.0 ||
           std::abs(bmax.X()) > 1000.0 || std::abs(bmax.Y()) > 1000.0 || std::abs(bmax.Z()) > 1000.0 ||
           bmin.X() > bmax.X() || bmin.Y() > bmax.Y() || bmin.Z() > bmax.Z();
  }

  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  event::ConnectionPtr update_connection_;
  common::Time last_publish_time_;
  common::Time max_sim_time_;
  std::string frame_id_{"gazebo_world"};
  std::unordered_set<std::string> warned_invalid_models_;
};

GZ_REGISTER_WORLD_PLUGIN(GazeboBBoxPublisher)
}
