#include "fbot_manipulator/mtc/mtc_place_task.hpp"

#include <algorithm>

namespace fbot_manipulator
{

MtcPlaceTask::MtcPlaceTask(rclcpp::Node::SharedPtr node,
                           const std::string& object_id,
                           const geometry_msgs::msg::Pose& place_pose)
    : MtcTask("place", node),
      object_id_(object_id),
      place_pose_(place_pose)
{
}

MtcPlaceTask::MtcPlaceTask(rclcpp::Node::SharedPtr node,
                           const std::string& object_id,
                           const std::string& place_pose_name)
    : MtcTask("place", node),
      object_id_(object_id),
      place_pose_name_(place_pose_name)
{
}

bool MtcPlaceTask::buildTask()
{
    // Only a Cartesian place has a known target to put a shelf under. A named (SRDF) place has no
    // target pose: the goal's object_pose is blank for a place, so a support would land at the
    // world origin, right at the arm's base.
    geometry_msgs::msg::Pose place_target;
    if (place_pose_name_.empty())
    {
        // place_pose is the recorded hand pose; IK aligns the rotated grasp frame, so convert it.
        // Using it unconverted turns the hand ~90 deg (a horizontal recording points the gripper
        // straight up, driving link_eef into the support below the object).
        place_target = handPoseToGraspTarget(place_pose_);
        RCLCPP_INFO(logger(),
                    "[MtcTask:%s] Recorded hand pose (%.3f, %.3f, %.3f) -> object target (%.3f, %.3f, %.3f)",
                    task_name_.c_str(), place_pose_.position.x, place_pose_.position.y,
                    place_pose_.position.z, place_target.position.x, place_target.position.y,
                    place_target.position.z);

        // The target origin is where the held object's center goes, so the shelf goes under it.
        object_pose_ = place_target;
        createSupportSurface(object_id_);
    }

    task_.stages()->setName("place_" + object_id_);
    task_.loadRobotModel(node_);

    task_.setProperty("group", config_.arm_group_name);
    task_.setProperty("eef", config_.hand_group_name);
    task_.setProperty("ik_frame", config_.hand_frame);

    // ---- Current State (object assumed already attached) ----
    mtc::Stage* attach_object_stage = nullptr;
    {
        auto stage = std::make_unique<mtc::stages::CurrentState>("current state");
        attach_object_stage = stage.get();
        task_.add(std::move(stage));
    }

    // The object in the gripper is the one being placed, so it is allowed to touch the hand, the
    // arm and the shelf it is lowered onto. Without this the start state is already "in collision"
    // (attached object vs fingers) and the place aborts before planning.
    mtc::Stage* allow_collision_stage = nullptr;
    {
        std::vector<std::string> held_links = task_.getRobotModel()
                                                  ->getJointModelGroup(config_.arm_group_name)
                                                  ->getLinkModelNamesWithCollisionGeometry();
        const auto& hand_links = task_.getRobotModel()
                                     ->getJointModelGroup(config_.hand_group_name)
                                     ->getLinkModelNamesWithCollisionGeometry();
        held_links.insert(held_links.end(), hand_links.begin(), hand_links.end());

        // Passive gripper links (fingers, knuckles) are not in the hand group but touch the object
        // and the shelf too.
        std::vector<std::string> gripper_links(hand_links.begin(), hand_links.end());
        for (const auto& link : task_.getRobotModel()->getLinkModelNamesWithCollisionGeometry())
            if ((link.find("finger") != std::string::npos || link.find("knuckle") != std::string::npos ||
                 link.find("gripper") != std::string::npos) &&
                std::find(gripper_links.begin(), gripper_links.end(), link) == gripper_links.end())
                gripper_links.push_back(link);
        held_links.insert(held_links.end(), gripper_links.begin(), gripper_links.end());

        auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision (held object)");
        allow_collision_stage = stage.get();
        stage->allowCollisions(object_id_, held_links, true);
        for (const char* suffix : { "_support", "_support_top", "_support_right", "_support_left" })
            stage->allowCollisions(object_id_, object_id_ + suffix, true);
        // The fingers reach below the object, so they may touch the shelf while it is lowered.
        for (const char* suffix : { "_support", "_support_top", "_support_right", "_support_left" })
            stage->allowCollisions(object_id_ + suffix, gripper_links, true);
        task_.add(std::move(stage));
    }

    if (place_pose_name_.empty())
    {
        // ---- Move to Place (Connect) ----
        {
            auto stage = std::make_unique<mtc::stages::Connect>(
                "move to place",
                mtc::stages::Connect::GroupPlannerVector{
                    { config_.arm_group_name, pipeline_planner_ }
                });
            stage->setTimeout(1.5);
            stage->properties().configureInitFrom(mtc::Stage::PARENT);
            task_.add(std::move(stage));
        }

        // ---- Place Object Container ----
        {
            auto container = std::make_unique<mtc::SerialContainer>("place object");
            task_.properties().exposeTo(container->properties(), { "eef", "group", "ik_frame" });
            container->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

            // Lower
            {
                auto stage = std::make_unique<mtc::stages::MoveRelative>("lower object", cartesian_planner_);
                stage->properties().set("marker_ns", "lower");
                stage->properties().set("link", config_.hand_frame);
                stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
                stage->setMinMaxDistance(config_.lift_min, config_.lift_max);

                geometry_msgs::msg::Vector3Stamped vec;
                vec.header.frame_id = config_.world_frame;
                vec.vector.z = -1.0;
                stage->setDirection(vec);
                container->insert(std::move(stage));
            }

            // Generate Place Pose + IK
            {
                auto stage = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
                stage->properties().configureInitFrom(mtc::Stage::PARENT);
                stage->properties().set("marker_ns", "place_pose");
                stage->setObject(object_id_);

                geometry_msgs::msg::PoseStamped target;
                target.header.frame_id = config_.world_frame;
                target.pose = place_target;
                stage->setPose(target);
                // The IK scene must include the collision allowances above, not just the raw current state.
                stage->setMonitoredStage(allow_collision_stage ? allow_collision_stage : attach_object_stage);

                auto wrapper = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(stage));
                wrapper->setMaxIKSolutions(4);
                wrapper->setMinSolutionDistance(0.1);
                wrapper->setIKFrame(config_.grasp_frame_transform, config_.hand_frame);
                wrapper->setTimeout(1.5);
                wrapper->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
                wrapper->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
                container->insert(std::move(wrapper));
            }

            // Open gripper
            {
                auto stage = std::make_unique<mtc::stages::MoveTo>("release object", joint_planner_);
                stage->setGroup(config_.hand_group_name);
                stage->setGoal("open");
                container->insert(std::move(stage));
            }

            // Detach object
            {
                auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
                stage->detachObject(object_id_, config_.hand_frame);
                container->insert(std::move(stage));
            }

            // Retreat
            {
                auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner_);
                stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
                stage->setMinMaxDistance(config_.retreat_min, config_.retreat_max);
                stage->setIKFrame(config_.grasp_frame_transform, config_.hand_frame);
                stage->properties().set("marker_ns", "retreat");

                geometry_msgs::msg::Vector3Stamped vec;
                vec.header.frame_id = config_.world_frame;
                vec.vector.z = 1.0;
                stage->setDirection(vec);
                container->insert(std::move(stage));
            }

            task_.add(std::move(container));
        }
    }
    else
    {
        // ---- Move to named SRDF place pose ----
        {
            auto stage = std::make_unique<mtc::stages::MoveTo>("move to place pose", pipeline_planner_);
            stage->setGroup(config_.arm_group_name);
            stage->setGoal(place_pose_name_);
            task_.add(std::move(stage));
        }

        // Open gripper
        {
            auto stage = std::make_unique<mtc::stages::MoveTo>("release object", joint_planner_);
            stage->setGroup(config_.hand_group_name);
            stage->setGoal("open");
            task_.add(std::move(stage));
        }

         // Detach object
        {
            auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach object");
            stage->detachObject(object_id_, config_.hand_frame);
            task_.add(std::move(stage));
        }

         // Retreat while hand-object collision is still allowed.
         {
             auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian_planner_);
             stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
             stage->setMinMaxDistance(0.01, config_.retreat_max);
             stage->setIKFrame(config_.grasp_frame_transform, config_.hand_frame);
             stage->properties().set("marker_ns", "retreat");

             geometry_msgs::msg::Vector3Stamped vec;
             vec.header.frame_id = config_.world_frame;
             vec.vector.z = 1.0;
             stage->setDirection(vec);
             task_.add(std::move(stage));
         }

         // Forbid hand-object collision
         {
             auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collision (hand,object)");
             stage->allowCollisions(object_id_,
                                    task_.getRobotModel()
                                        ->getJointModelGroup(config_.hand_group_name)
                                        ->getLinkModelNamesWithCollisionGeometry(),
                                    false);
             task_.add(std::move(stage));
         }

         // Remove collision object
        {
            auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("remove object");
            stage->removeObject(object_id_);
            task_.add(std::move(stage));
        }
    }

    // ---- Return Home ----
    {
        auto stage = std::make_unique<mtc::stages::MoveTo>("return home", pipeline_planner_);
        stage->setGroup(config_.arm_group_name);
        stage->setGoal("home");
        task_.add(std::move(stage));
    }

    return true;
}

} // namespace fbot_manipulator
