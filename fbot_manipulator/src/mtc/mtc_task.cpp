#include "fbot_manipulator/mtc/mtc_task.hpp"
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <moveit/collision_detection/collision_common.h>
#include <moveit/planning_scene/planning_scene.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <sstream>
#include <vector>

namespace fbot_manipulator
{

namespace
{
// Collapse a multi-line message into one line and cap its length, for logs and action results.
std::string oneLine(std::string text, std::size_t max_length = 200)
{
    std::replace(text.begin(), text.end(), '\n', ' ');
    if (text.size() > max_length)
        text = text.substr(0, max_length) + "...";
    return text;
}

// Failure comment without the leading grasp angle the IK stage copies from the generator
// ("-0.26 no IK found"), so identical reasons are counted together.
std::string failureReasonOf(const std::string& comment)
{
    std::size_t parsed = 0;
    try {
        std::stod(comment, &parsed);
    } catch (const std::exception&) {
        parsed = 0;
    }
    const std::size_t start = comment.find_first_not_of(' ', parsed);
    if (start == std::string::npos)
        return parsed ? "(no reason given)" : (comment.empty() ? "(no reason given)" : comment);
    return comment.substr(start);
}
} // namespace

MtcTask::MtcTask(const std::string& task_name,
                 rclcpp::Node::SharedPtr node)
    : task_name_(task_name),
      node_(node)
{
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    loadConfig();
    setupSolvers();
    planning_scene_pub_ = node_->create_publisher<moveit_msgs::msg::PlanningScene>(
        "/planning_scene", 10);
}

void MtcTask::loadConfig()
{
    const auto load_parameter = [this](const std::string& name, auto& value) {
        node_->get_parameter_or(name, value, value);
    };

    load_parameter("mtc.arm_group_name", config_.arm_group_name);
    load_parameter("mtc.hand_group_name", config_.hand_group_name);
    load_parameter("mtc.hand_frame", config_.hand_frame);
    load_parameter("mtc.world_frame", config_.world_frame);
    load_parameter("mtc.surface_link", config_.surface_link);
    load_parameter("mtc.approach_min", config_.approach_min);
    load_parameter("mtc.approach_max", config_.approach_max);
    load_parameter("mtc.lift_min", config_.lift_min);
    load_parameter("mtc.lift_max", config_.lift_max);
    load_parameter("mtc.retreat_min", config_.retreat_min);
    load_parameter("mtc.retreat_max", config_.retreat_max);
    load_parameter("mtc.max_solutions", config_.max_solutions);
    load_parameter("mtc.grasp_angle_delta", config_.grasp_angle_delta);
    load_parameter("mtc.grasp_angle_half_range", config_.grasp_angle_half_range);
    load_parameter("mtc.grasp_ik_max_solutions", config_.grasp_ik_max_solutions);
    load_parameter("mtc.grasp_ik_timeout", config_.grasp_ik_timeout);
    load_parameter("mtc.pour_angle_delta", config_.pour_angle_delta);
    load_parameter("mtc.pour_wait_time", config_.pour_wait_time);
    load_parameter("mtc.pour_side_offset", config_.pour_side_offset);
    load_parameter("mtc.pour_above_offset", config_.pour_above_offset);

    // Grasp frame: rotate Z to point out of gripper with offset
    double grasp_offset = 0.0;
    node_->get_parameter_or("mtc.grasp_offset", grasp_offset, 0.0);

    load_parameter("mtc.support_height", config_.support_height);
    load_parameter("mtc.enable_surfaces", config_.enable_surfaces);
    load_parameter("mtc.robot_collision_frame", config_.robot_collision_frame);
    load_parameter("mtc.robot_collision_id", config_.robot_collision_id);
    load_parameter("mtc.persistent_robot_collision", config_.persistent_robot_collision);

    config_.robot_collision = loadRobotCollisionConfig(node_);

    const auto load_surface = [&load_parameter](const std::string& name,
                                                 ShelfSurfaceConfig& surface) {
        load_parameter(name + ".x_padding", surface.x_padding);
        load_parameter(name + ".y_padding", surface.y_padding);
        load_parameter(name + ".thickness", surface.thickness);
        load_parameter(name + ".x_offset", surface.x_offset);
        load_parameter(name + ".y_offset", surface.y_offset);
        load_parameter(name + ".z_offset", surface.z_offset);
    };

    const auto load_side = [&load_parameter](const std::string& name, ShelfSideConfig& side) {
        load_parameter(name + ".x_thickness", side.x_thickness);
        load_parameter(name + ".y_padding", side.y_padding);
        load_parameter(name + ".z_padding", side.z_padding);
        load_parameter(name + ".x_gap", side.x_gap);
        load_parameter(name + ".y_offset", side.y_offset);
        load_parameter(name + ".z_offset", side.z_offset);
        load_parameter(name + ".orientation_z", side.orientation_z);
        load_parameter(name + ".orientation_w", side.orientation_w);
    };

    load_surface("shelf.bottom", config_.shelf.bottom);
    load_surface("shelf.top", config_.shelf.top);
    load_side("shelf.right", config_.shelf.right);
    load_side("shelf.left", config_.shelf.left);
    load_parameter("shelf.rotation_yaw", config_.shelf.rotation_yaw);
    load_parameter("shelf.object_support_clearance", config_.shelf.object_support_clearance);

    config_.grasp_frame_transform = Eigen::Isometry3d::Identity();
    // First translate along Z (which becomes the approach direction after rotation)
    config_.grasp_frame_transform.translate(Eigen::Vector3d(0, 0, grasp_offset));
    // Rotate to align gripper approach direction, then flip 180° around Z to correct wrist orientation
    config_.grasp_frame_transform.rotate(
        Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()));

    RCLCPP_INFO(logger(), "[MtcTask:%s] Grasp offset: %.3f m", task_name_.c_str(), grasp_offset);

    RCLCPP_INFO(logger(), "[MtcTask:%s] Config loaded: arm='%s', hand='%s', frame='%s'",
                task_name_.c_str(),
                config_.arm_group_name.c_str(),
                config_.hand_group_name.c_str(),
                config_.hand_frame.c_str());
}

void MtcTask::setupSolvers()
{
    pipeline_planner_ = std::make_shared<mtc::solvers::PipelinePlanner>(node_, "ompl");
    //pipeline_planner_->setPlannerId("RRTConnectkConfigDefault");
    pipeline_planner_->setMaxVelocityScalingFactor(0.3);
    pipeline_planner_->setMaxAccelerationScalingFactor(0.1);

    cartesian_planner_ = std::make_shared<mtc::solvers::CartesianPath>();
    cartesian_planner_->setMaxVelocityScalingFactor(0.5);
    cartesian_planner_->setMaxAccelerationScalingFactor(0.5);
    cartesian_planner_->setStepSize(0.002);
    // Grasps near a wrist singularity move the wrist joints several times faster in the first
    // millimetres than on average; the default relative threshold (1.5) cuts those paths after
    // 1-2 waypoints. 10x still rejects real IK flips (a pi wrist flip is ~75x the mean step).
    cartesian_planner_->setJumpThreshold(10.0);

    joint_planner_ = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
}


//Create the collision object and add it to the planning scene. The object is a box with the given size and pose.
void MtcTask::addCollisionObject(const std::string& object_id,
                                 const geometry_msgs::msg::Pose& pose,
                                 const geometry_msgs::msg::Vector3& size)
{
    moveit_msgs::msg::CollisionObject object;
    object.id = object_id;
    object.header.frame_id = config_.world_frame;
    object.primitives.resize(1);
    object.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    object.primitives[0].dimensions = { size.x, size.y, size.z };
    object.pose = pose;

    psi_.applyCollisionObject(object);

    if (planning_scene_pub_) {
        moveit_msgs::msg::PlanningScene ps;
        ps.world.collision_objects.push_back(object);
        ps.is_diff = true;
        planning_scene_pub_->publish(ps);
    }

    if (!config_.enable_surfaces) return;

    if (!has_surface_info_)
    {
        RCLCPP_WARN(logger(), "[MtcTask:%s] No surface info provided, skipping collision object",
                    task_name_.c_str());
        return;
    }
    RCLCPP_INFO(logger(), "[MtcTask:%s] Added collision object '%s' at (%.2f, %.2f, %.2f) size (%.2f, %.2f, %.2f)",
                task_name_.c_str(), object_id.c_str(),
                pose.position.x, pose.position.y, pose.position.z,
                size.x, size.y, size.z);
}

void MtcTask::removeCollisionObject(const std::string& object_id)
{
    moveit_msgs::msg::CollisionObject object;
    object.id = object_id;
    object.header.frame_id = config_.world_frame;
    object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi_.applyCollisionObject(object);

    if (planning_scene_pub_) {
        moveit_msgs::msg::PlanningScene ps;
        ps.world.collision_objects.push_back(object);
        ps.is_diff = true;
        planning_scene_pub_->publish(ps);
    }

    RCLCPP_INFO(logger(), "[MtcTask:%s] Removed collision object '%s'",
                task_name_.c_str(), object_id.c_str());
}

void MtcTask::detachAndRemoveObject(const std::string& object_id)
{
    // An attached body cannot be deleted by a plain world REMOVE: detach it first (this returns
    // it to the world at its current pose), then delete it from the world.
    moveit_msgs::msg::AttachedCollisionObject detach;
    detach.link_name = config_.hand_frame;
    detach.object.id = object_id;
    detach.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi_.applyAttachedCollisionObject(detach);

    removeCollisionObject(object_id);
}

void MtcTask::attachHeldObject(const std::string& object_id, const geometry_msgs::msg::Vector3& size)
{
    moveit_msgs::msg::AttachedCollisionObject attached;
    attached.link_name = config_.hand_frame;
    attached.object.id = object_id;
    attached.object.header.frame_id = config_.hand_frame;
    attached.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    attached.object.primitives.resize(1);
    attached.object.primitives[0].type = shape_msgs::msg::SolidPrimitive::BOX;
    attached.object.primitives[0].dimensions = { size.x, size.y, size.z };
    attached.object.pose = tf2::toMsg(config_.grasp_frame_transform);
    // The object is clamped between the fingers: touching the whole hand/arm is expected.
    attached.touch_links = { config_.hand_frame };
    task_.loadRobotModel(node_);
    if (const auto model = task_.getRobotModel())
    {
        for (const auto& group : { config_.hand_group_name, config_.arm_group_name })
            if (const auto* jmg = model->getJointModelGroup(group))
                for (const auto& link : jmg->getLinkModelNamesWithCollisionGeometry())
                    attached.touch_links.push_back(link);
        for (const auto& link : model->getLinkModelNamesWithCollisionGeometry())
            if (link.find("finger") != std::string::npos || link.find("knuckle") != std::string::npos ||
                link.find("gripper") != std::string::npos)
                attached.touch_links.push_back(link);
    }
    psi_.applyAttachedCollisionObject(attached);

    RCLCPP_INFO(logger(), "[MtcTask:%s] Attached virtual held object '%s' (%.3f x %.3f x %.3f) to '%s'",
                task_name_.c_str(), object_id.c_str(), size.x, size.y, size.z, config_.hand_frame.c_str());
}

void MtcTask::clearAttachedObjects()
{
    for (const auto& [id, attached] : psi_.getAttachedObjects())
    {
        RCLCPP_WARN(logger(), "[MtcTask:%s] Clearing leftover object '%s' attached to '%s'",
                    task_name_.c_str(), id.c_str(), attached.link_name.c_str());

        moveit_msgs::msg::AttachedCollisionObject detach;
        detach.link_name = attached.link_name;
        detach.object.id = id;
        detach.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
        psi_.applyAttachedCollisionObject(detach);

        removeCollisionObject(id);
    }
}

bool MtcTask::getAttachedObjectSize(const std::string& object_id, geometry_msgs::msg::Vector3& size)
{
    const auto attached = psi_.getAttachedObjects({ object_id });
    const auto it = attached.find(object_id);
    if (it == attached.end() || it->second.object.primitives.empty() ||
        it->second.object.primitives[0].dimensions.size() < 3)
        return false;

    const auto& dims = it->second.object.primitives[0].dimensions;
    size.x = dims[0];
    size.y = dims[1];
    size.z = dims[2];
    return true;
}

std::string MtcTask::resolveRobotCollisionFrame()
{
    const std::string& preferred = config_.robot_collision_frame;

    // Check if the configured frame is available in TF (wait up to 100ms)
    if (!preferred.empty() && tf_buffer_->canTransform(config_.world_frame, preferred, tf2::TimePointZero, tf2::durationFromSec(0.1))) {
        return preferred;
    }

    // If preferred frame is not found, fallback to "link_base" if it exists
    if (preferred != "link_base" && tf_buffer_->canTransform(config_.world_frame, "link_base", tf2::TimePointZero, tf2::durationFromSec(0.1))) {
        RCLCPP_WARN(logger(),
                    "[MtcTask:%s] Configured robot_collision_frame '%s' not found in TF; falling back to 'link_base'",
                    task_name_.c_str(), preferred.c_str());
        return "link_base";
    }

    // Otherwise fallback to world_frame
    if (preferred != config_.world_frame) {
        RCLCPP_WARN(logger(),
                    "[MtcTask:%s] Neither '%s' nor 'link_base' found in TF; falling back to world frame '%s'",
                    task_name_.c_str(), preferred.c_str(), config_.world_frame.c_str());
    }
    return config_.world_frame;
}

void MtcTask::addRobotCollisionObject()
{
    std::string frame = resolveRobotCollisionFrame();

    const moveit_msgs::msg::CollisionObject object = makeRobotCollisionObject(
        config_.robot_collision, config_.robot_collision_id, frame, node_->now());

    if (!psi_.applyCollisionObject(object)) {
        RCLCPP_WARN(logger(),
                    "[MtcTask:%s] Failed to apply robot collision object '%s' via PlanningSceneInterface",
                    task_name_.c_str(), config_.robot_collision_id.c_str());
    }

    if (planning_scene_pub_) {
        moveit_msgs::msg::PlanningScene planning_scene;
        planning_scene.world.collision_objects.push_back(object);
        planning_scene.is_diff = true;
        planning_scene_pub_->publish(planning_scene);
    }

    RCLCPP_INFO(logger(), "[MtcTask:%s] Added robot collision object '%s' in frame '%s'",
                task_name_.c_str(),
                config_.robot_collision_id.c_str(),
                frame.c_str());
}

void MtcTask::removeRobotCollisionObject()
{
    std::string frame = resolveRobotCollisionFrame();

    moveit_msgs::msg::CollisionObject object;
    object.id = config_.robot_collision_id;
    object.header.frame_id = frame;
    object.header.stamp = node_->now();
    object.operation = moveit_msgs::msg::CollisionObject::REMOVE;

    if (!psi_.applyCollisionObject(object)) {
        RCLCPP_WARN(logger(),
                    "[MtcTask:%s] Failed to remove robot collision object '%s' via PlanningSceneInterface",
                    task_name_.c_str(), config_.robot_collision_id.c_str());
    }

    if (planning_scene_pub_) {
        moveit_msgs::msg::PlanningScene planning_scene;
        planning_scene.world.collision_objects.push_back(object);
        planning_scene.is_diff = true;
        planning_scene_pub_->publish(planning_scene);
    }

    RCLCPP_INFO(logger(), "[MtcTask:%s] Removed robot collision object '%s'",
                task_name_.c_str(), config_.robot_collision_id.c_str());
}

void MtcTask::setSurfaceInfo(const geometry_msgs::msg::Pose& pose,
                             const geometry_msgs::msg::Vector3& size)
{
    object_pose_ = pose;
    object_size_ = size;
    has_surface_info_ = true;
}

geometry_msgs::msg::Pose MtcTask::handPoseToGraspTarget(const geometry_msgs::msg::Pose& hand_pose) const
{
    Eigen::Isometry3d hand = Eigen::Isometry3d::Identity();
    tf2::fromMsg(hand_pose, hand);
    return tf2::toMsg(hand * config_.grasp_frame_transform);
}

void MtcTask::createSupportSurface(const std::string& object_id)
{
    if (!config_.enable_surfaces) return;

    if (!has_surface_info_)
    {
        RCLCPP_WARN(logger(), "[MtcTask:%s] No surface info provided, skipping support surface",
                    task_name_.c_str());
        return;
    }

    moveit_msgs::msg::CollisionObject support_obj;
    support_obj.id = object_id + "_support";
    support_obj.header.frame_id = config_.world_frame;

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions.resize(3);
    primitive.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] =
        object_size_.x + config_.shelf.bottom.x_padding;
    primitive.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] =
        object_size_.y + config_.shelf.bottom.y_padding;
    primitive.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] =
        config_.shelf.bottom.thickness;

    geometry_msgs::msg::Pose support_pose;
    const double cos_yaw = std::cos(config_.shelf.rotation_yaw);
    const double sin_yaw = std::sin(config_.shelf.rotation_yaw);
    support_pose.position.x =
        object_pose_.position.x + cos_yaw * config_.shelf.bottom.x_offset -
        sin_yaw * config_.shelf.bottom.y_offset;
    support_pose.position.y =
        object_pose_.position.y + sin_yaw * config_.shelf.bottom.x_offset +
        cos_yaw * config_.shelf.bottom.y_offset;
    support_pose.position.z =
        object_pose_.position.z - (object_size_.z / 2.0) -
        config_.shelf.object_support_clearance - (config_.shelf.bottom.thickness / 2.0) +
        config_.shelf.bottom.z_offset;
    support_pose.orientation.x = 0.0;
    support_pose.orientation.y = 0.0;
    support_pose.orientation.z = std::sin(config_.shelf.rotation_yaw / 2.0);
    support_pose.orientation.w = std::cos(config_.shelf.rotation_yaw / 2.0);
    support_obj.primitives.push_back(primitive);
    support_obj.primitive_poses.push_back(support_pose);
    support_obj.operation = moveit_msgs::msg::CollisionObject::ADD;

    psi_.applyCollisionObject(support_obj);

    RCLCPP_INFO(logger(),
               "[MtcTask:%s] Added support surface for '%s' at (%.2f, %.2f, %.2f)",
               task_name_.c_str(), object_id.c_str(),
               support_pose.position.x, support_pose.position.y, support_pose.position.z);
}

void MtcTask::createTopSupportSurface(const std::string& object_id)
{
    if (!config_.enable_surfaces) return;

    if (!has_surface_info_)
    {
        RCLCPP_WARN(logger(), "[MtcTask:%s] No surface info provided, skipping support surface",
                    task_name_.c_str());
        return;
    }

    moveit_msgs::msg::CollisionObject support_obj_top;
    support_obj_top.id = object_id + "_support_top";
    support_obj_top.header.frame_id = config_.world_frame;

    shape_msgs::msg::SolidPrimitive primitive_top;
    primitive_top.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive_top.dimensions.resize(3);
    primitive_top.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] =
        object_size_.x + config_.shelf.top.x_padding;
    primitive_top.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] =
        object_size_.y + config_.shelf.top.y_padding;
    primitive_top.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] =
        config_.shelf.top.thickness;

    geometry_msgs::msg::Pose support_pose_top;
    const double cos_yaw = std::cos(config_.shelf.rotation_yaw);
    const double sin_yaw = std::sin(config_.shelf.rotation_yaw);
    support_pose_top.position.x =
        object_pose_.position.x + cos_yaw * config_.shelf.top.x_offset -
        sin_yaw * config_.shelf.top.y_offset;
    support_pose_top.position.y =
        object_pose_.position.y + sin_yaw * config_.shelf.top.x_offset +
        cos_yaw * config_.shelf.top.y_offset;
    support_pose_top.position.z = object_pose_.position.z + (object_size_.z / 2.0) +
                                  config_.shelf.top.z_offset;
    support_pose_top.orientation.x = 0.0;
    support_pose_top.orientation.y = 0.0;
    support_pose_top.orientation.z = std::sin(config_.shelf.rotation_yaw / 2.0);
    support_pose_top.orientation.w = std::cos(config_.shelf.rotation_yaw / 2.0);
    support_obj_top.primitives.push_back(primitive_top);
    support_obj_top.primitive_poses.push_back(support_pose_top);
    support_obj_top.operation = moveit_msgs::msg::CollisionObject::ADD;

    psi_.applyCollisionObject(support_obj_top);

    RCLCPP_INFO(logger(),
               "[MtcTask:%s] Added support top surface for '%s' at (%.2f, %.2f, %.2f)",
               task_name_.c_str(), object_id.c_str(),
               support_pose_top.position.x, support_pose_top.position.y, support_pose_top.position.z);
}

void MtcTask::createRightSupportSurface(const std::string& object_id) {
    if(!config_.enable_surfaces) return;
    if(!has_surface_info_) {
        RCLCPP_WARN(logger(), "[MtcTask:%s] No surface info provided, skipping right support surface",
                    task_name_.c_str());
        return;
    }

    moveit_msgs::msg::CollisionObject support_obj_right;
    support_obj_right.id = object_id + "_support_right";
    support_obj_right.header.frame_id = config_.world_frame;
    support_obj_right.operation = moveit_msgs::msg::CollisionObject::ADD;

    shape_msgs::msg::SolidPrimitive primitive_right;
    primitive_right.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive_right.dimensions.resize(3);
    primitive_right.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] =
        config_.shelf.right.x_thickness;
    primitive_right.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] =
        object_size_.y + config_.shelf.right.y_padding;
    primitive_right.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] =
        object_size_.z + config_.shelf.right.z_padding;

    geometry_msgs::msg::Pose support_pose_right;
    const double cos_yaw = std::cos(config_.shelf.rotation_yaw);
    const double sin_yaw = std::sin(config_.shelf.rotation_yaw);
    const double right_x = (object_size_.x / 2.0) + config_.shelf.right.x_gap;
    const double right_y = config_.shelf.right.y_offset;
    support_pose_right.position.x =
        object_pose_.position.x + cos_yaw * right_x - sin_yaw * right_y;
    support_pose_right.position.y =
        object_pose_.position.y + sin_yaw * right_x + cos_yaw * right_y;
    support_pose_right.position.z = object_pose_.position.z + config_.shelf.right.z_offset;
    tf2::Quaternion right_orientation;
    right_orientation.setRPY(0.0, 0.0, config_.shelf.rotation_yaw);
    right_orientation *= tf2::Quaternion(0.0, 0.0,
                                          config_.shelf.right.orientation_z,
                                          config_.shelf.right.orientation_w);
    right_orientation.normalize();
    support_pose_right.orientation = tf2::toMsg(right_orientation);

    support_obj_right.primitives.push_back(primitive_right);
    support_obj_right.primitive_poses.push_back(support_pose_right);
    psi_.applyCollisionObject(support_obj_right);

    RCLCPP_INFO(logger(),
                "[MtcTask:%s] Added right support surface for '%s' at (%.2f, %.2f, %.2f)",
                task_name_.c_str(), object_id.c_str(),
                support_pose_right.position.x, support_pose_right.position.y,
                support_pose_right.position.z);

}


void MtcTask::createLeftSupportSurface(const std::string& object_id) {
    if(!config_.enable_surfaces) return;
    if(!has_surface_info_) {
        RCLCPP_WARN(logger(), "[MtcTask:%s] No surface info provided, skipping left support surface",
                    task_name_.c_str());
        return;
    }

    moveit_msgs::msg::CollisionObject support_obj_left;
    support_obj_left.id = object_id + "_support_left";
    support_obj_left.header.frame_id = config_.world_frame;
    support_obj_left.operation = moveit_msgs::msg::CollisionObject::ADD;

    shape_msgs::msg::SolidPrimitive primitive_left;
    primitive_left.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive_left.dimensions.resize(3);
    primitive_left.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] =
        config_.shelf.left.x_thickness;
    primitive_left.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] =
        object_size_.y + config_.shelf.left.y_padding;
    primitive_left.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] =
        object_size_.z + config_.shelf.left.z_padding;

    geometry_msgs::msg::Pose support_pose_left;
    const double cos_yaw = std::cos(config_.shelf.rotation_yaw);
    const double sin_yaw = std::sin(config_.shelf.rotation_yaw);
    const double left_x = -(object_size_.x / 2.0) - config_.shelf.left.x_gap;
    const double left_y = config_.shelf.left.y_offset;
    support_pose_left.position.x =
        object_pose_.position.x + cos_yaw * left_x - sin_yaw * left_y;
    support_pose_left.position.y =
        object_pose_.position.y + sin_yaw * left_x + cos_yaw * left_y;
    support_pose_left.position.z = object_pose_.position.z + config_.shelf.left.z_offset;
    tf2::Quaternion left_orientation;
    left_orientation.setRPY(0.0, 0.0, config_.shelf.rotation_yaw);
    left_orientation *= tf2::Quaternion(0.0, 0.0,
                                         config_.shelf.left.orientation_z,
                                         config_.shelf.left.orientation_w);
    left_orientation.normalize();
    support_pose_left.orientation = tf2::toMsg(left_orientation);

    support_obj_left.primitives.push_back(primitive_left);
    support_obj_left.primitive_poses.push_back(support_pose_left);
    psi_.applyCollisionObject(support_obj_left);

    RCLCPP_INFO(logger(),
                "[MtcTask:%s] Added left support surface for '%s' at (%.2f, %.2f, %.2f)",
                task_name_.c_str(), object_id.c_str(),
                support_pose_left.position.x, support_pose_left.position.y,
                support_pose_left.position.z);
}

void MtcTask::removeTopSupportSurface(const std::string& object_id) {
    if (!config_.enable_surfaces) return;

    if(!has_surface_info_){
        return;
    }

    moveit_msgs::msg::CollisionObject support_obj_top;
    support_obj_top.id = object_id + "_support_top";
    support_obj_top.header.frame_id = config_.world_frame;
    support_obj_top.operation = moveit_msgs::msg::CollisionObject::REMOVE;

    psi_.applyCollisionObject(support_obj_top);

    RCLCPP_INFO(logger(), "[MtcTask:%s] Removed support surface '%s_support_top'",
                task_name_.c_str(), object_id.c_str());

}

void MtcTask::removeRightSupportSurface(const std::string& object_id)
{
    if (!config_.enable_surfaces) return;

    if(!has_surface_info_){
        return;
    }

    moveit_msgs::msg::CollisionObject support_obj_right;
    support_obj_right.id = object_id + "_support_right";
    support_obj_right.header.frame_id = config_.world_frame;
    support_obj_right.operation = moveit_msgs::msg::CollisionObject::REMOVE;

    psi_.applyCollisionObject(support_obj_right);

    RCLCPP_INFO(logger(), "[MtcTask:%s] Removed support surface '%s_support_right'",
                task_name_.c_str(), object_id.c_str());
}


void MtcTask::removeLeftSupportSurface(const std::string& object_id)
{
    if (!config_.enable_surfaces) return;

    if(!has_surface_info_){
        return;
    }

    moveit_msgs::msg::CollisionObject support_obj_left;
    support_obj_left.id = object_id + "_support_left";
    support_obj_left.header.frame_id = config_.world_frame;
    support_obj_left.operation = moveit_msgs::msg::CollisionObject::REMOVE;

    psi_.applyCollisionObject(support_obj_left);

    RCLCPP_INFO(logger(), "[MtcTask:%s] Removed support surface '%s_support_left'",
                task_name_.c_str(), object_id.c_str());
}

void MtcTask::removeSupportSurface(const std::string& object_id)
{
    if (!config_.enable_surfaces) return;

    if(!has_surface_info_){
        return;
    }

    moveit_msgs::msg::CollisionObject support_obj;
    support_obj.id = object_id + "_support";
    support_obj.header.frame_id = config_.world_frame;
    support_obj.operation = moveit_msgs::msg::CollisionObject::REMOVE;

    psi_.applyCollisionObject(support_obj);

    RCLCPP_INFO(logger(), "[MtcTask:%s] Removed support surface '%s_support'",
                task_name_.c_str(), object_id.c_str());
}

std::string MtcTask::checkStartStateCollision()
{
    const auto robot_model = task_.getRobotModel();
    if (!robot_model)
        return {};

    if (!get_planning_scene_client_)
        get_planning_scene_client_ =
            node_->create_client<moveit_msgs::srv::GetPlanningScene>("get_planning_scene");
    if (!get_planning_scene_client_->wait_for_service(std::chrono::seconds(2)))
    {
        RCLCPP_WARN(logger(), "[MtcTask:%s] Start state check skipped: get_planning_scene unavailable",
                    task_name_.c_str());
        return {};
    }

    using Components = moveit_msgs::msg::PlanningSceneComponents;
    auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
    request->components.components =
        Components::SCENE_SETTINGS | Components::ROBOT_STATE | Components::ROBOT_STATE_ATTACHED_OBJECTS |
        Components::WORLD_OBJECT_NAMES | Components::WORLD_OBJECT_GEOMETRY | Components::OCTOMAP |
        Components::TRANSFORMS | Components::ALLOWED_COLLISION_MATRIX | Components::LINK_PADDING_AND_SCALING;

    // The node is spun by the server's executor, so the response arrives while this thread waits.
    auto future = get_planning_scene_client_->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready)
    {
        get_planning_scene_client_->remove_pending_request(future);
        RCLCPP_WARN(logger(), "[MtcTask:%s] Start state check skipped: get_planning_scene timed out",
                    task_name_.c_str());
        return {};
    }

    planning_scene::PlanningScene scene(robot_model);
    scene.setPlanningSceneMsg(future.get()->scene);

    collision_detection::CollisionRequest collision_request;
    collision_request.contacts = true;
    collision_request.max_contacts = 20;
    collision_request.max_contacts_per_pair = 1;
    collision_detection::CollisionResult collision_result;
    scene.checkCollision(collision_request, collision_result);
    if (!collision_result.collision)
        return {};

    std::string pairs;
    for (const auto& contact : collision_result.contacts)
    {
        if (!pairs.empty()) pairs += ", ";
        pairs += contact.first.first + " <-> " + contact.first.second;
    }
    RCLCPP_ERROR(logger(), "[MtcTask:%s] Start state is in collision: %s",
                 task_name_.c_str(), pairs.c_str());
    return pairs;
}

std::string MtcTask::describePlanningFailure()
{
    std::ostringstream explanation;
    if (task_.explainFailure(explanation) && !explanation.str().empty())
        RCLCPP_ERROR(logger(), "[MtcTask:%s] %s", task_name_.c_str(), oneLine(explanation.str(), 500).c_str());

    // Stages that rejected every candidate. A stage with no solutions and no failures was only
    // starved by one of these.
    std::vector<std::string> blockers;

    RCLCPP_ERROR(logger(), "[MtcTask:%s] Per-stage result (solutions / failures):", task_name_.c_str());
    task_.stages()->traverseRecursively([&](const mtc::Stage& stage, unsigned int depth) {
        const std::size_t num_solutions = stage.solutions().size();
        const std::size_t num_failures = stage.numFailures();
        RCLCPP_ERROR(logger(), "[MtcTask:%s] %s%s: %zu / %zu", task_name_.c_str(),
                     std::string(2 * depth, ' ').c_str(), stage.name().c_str(), num_solutions, num_failures);

        std::map<std::string, std::size_t> counts;
        for (const auto& failure : stage.failures())
            ++counts[failureReasonOf(failure->comment())];
        std::vector<std::pair<std::string, std::size_t>> reasons(counts.begin(), counts.end());
        std::sort(reasons.begin(), reasons.end(),
                  [](const auto& a, const auto& b) { return a.second > b.second; });
        for (std::size_t i = 0; i < reasons.size() && i < 3; ++i)
            RCLCPP_ERROR(logger(), "[MtcTask:%s] %s  %zux %s", task_name_.c_str(),
                         std::string(2 * depth, ' ').c_str(), reasons[i].second,
                         oneLine(reasons[i].first).c_str());

        if (num_solutions == 0 && num_failures > 0)
        {
            std::string blocker = stage.name() + ": " + std::to_string(num_failures) + " failed";
            if (!reasons.empty())
                blocker += " (" + oneLine(reasons.front().first, 120) + ")";
            blockers.push_back(blocker);
        }
        return true;
    });

    if (blockers.empty())
        return "no stage reported a failure reason";

    std::string summary;
    for (std::size_t i = 0; i < blockers.size() && i < 3; ++i)
        summary += (i ? "; " : "") + blockers[i];
    return summary;
}

bool MtcTask::plan()
{
    failure_reason_.clear();

    const std::string start_collision = checkStartStateCollision();

    try
    {
        if (!task_.plan(config_.max_solutions))
        {
            RCLCPP_ERROR(logger(), "[MtcTask:%s] Planning failed", task_name_.c_str());
            task_.printState();
            failure_reason_ = describePlanningFailure();
            if (!start_collision.empty())
                failure_reason_ = "start state in collision (" + oneLine(start_collision, 150) + "); " + failure_reason_;
            RCLCPP_ERROR(logger(), "[MtcTask:%s] Planning failed: %s",
                         task_name_.c_str(), failure_reason_.c_str());
            return false;
        }
    }
    catch (const mtc::InitStageException& e)
    {
        std::ostringstream details;
        details << e;
        failure_reason_ = "init failed: " + oneLine(details.str(), 400);
        RCLCPP_ERROR(logger(), "[MtcTask:%s] Init failed: %s",
                     task_name_.c_str(), details.str().c_str());
        return false;
    }

    RCLCPP_INFO(logger(), "[MtcTask:%s] Planning succeeded with %zu solutions",
                task_name_.c_str(), task_.solutions().size());
    return true;
}

bool MtcTask::execute()
{
    failure_reason_.clear();

    if (task_.solutions().empty())
    {
        failure_reason_ = "no solutions to execute";
        RCLCPP_ERROR(logger(), "[MtcTask:%s] No solutions to execute", task_name_.c_str());
        return false;
    }

    auto result = task_.execute(*task_.solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
        failure_reason_ = "MoveIt error code " + std::to_string(result.val);
        RCLCPP_ERROR(logger(), "[MtcTask:%s] Execution failed with error code %d",
                     task_name_.c_str(), result.val);
        return false;
    }

    RCLCPP_INFO(logger(), "[MtcTask:%s] Execution succeeded", task_name_.c_str());
    return true;
}

} // namespace fbot_manipulator
