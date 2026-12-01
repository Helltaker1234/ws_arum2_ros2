#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/stages/generate_pose.h>
#include <moveit/task_constructor/storage.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <dgl_ros_interfaces/action/sample_grasp_poses.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_srvs/srv/empty.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <octomap/OcTree.h>
#if __has_include(<tf2_geometry_msgs/tf2_geometry_msgs.hpp>)
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#else
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#endif
#if __has_include(<tf2_eigen/tf2_eigen.hpp>)
#include <tf2_eigen/tf2_eigen.hpp>
#else
#include <tf2_eigen/tf2_eigen.h>
#endif


#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <future>
#include <map>
#include <mutex>
#include <string>
#include <vector>



#define open_gripper_L_PRISM 0.04
#define close_gripper_L_PRISM 0.001

#define open_gripper_R_PRISM 0.04
#define close_gripper_R_PRISM 0.001

#define VOXEL_SCALE_FACTOR 1.8

#define MIN_LIFT_HEIGHT 0.15



static const rclcpp::Logger LOGGER = rclcpp::get_logger("mtc_tutorial");
namespace mtc = moveit::task_constructor;

class DglGraspPoseGenerator : public mtc::stages::GeneratePose
{
public:
  DglGraspPoseGenerator(const std::string& name,
                        std::vector<geometry_msgs::msg::PoseStamped> candidates,
                        std::vector<double> costs,
                        std::string target_object_id,
                        std::vector<std::string> hand_collision_links)
    : GeneratePose(name)
    , candidates_(std::move(candidates))
    , costs_(std::move(costs))
    , target_object_id_(std::move(target_object_id))
    , hand_collision_links_(std::move(hand_collision_links))
  {
    properties().declare<std::string>("eef", "name of end-effector");
  }

  void setPreGraspPose(const moveit_msgs::msg::RobotState& pregrasp)
  {
    pregrasp_ = pregrasp;
  }

  void init(const moveit::core::RobotModelConstPtr& robot_model) override
  {
    GeneratePose::init(robot_model);
    if (candidates_.empty())
      throw mtc::InitStageException(*this, "DGL returned no grasp candidates");
    if (candidates_.size() != costs_.size())
      throw mtc::InitStageException(*this, "DGL candidate and cost counts differ");

    const std::string& eef = properties().get<std::string>("eef");
    if (!robot_model->hasEndEffector(eef))
      throw mtc::InitStageException(*this, "unknown end effector: " + eef);
  }

protected:
  void onNewSolution(const mtc::SolutionBase& solution) override
  {
    upstream_solutions_.push(&solution);
  }

  void compute() override
  {
    if (upstream_solutions_.empty())
      return;

    auto scene = upstream_solutions_.pop()->end()->scene()->diff();
    moveit::core::robotStateMsgToRobotState(pregrasp_, scene->getCurrentStateNonConst());
    scene->getAllowedCollisionMatrixNonConst().setEntry(target_object_id_, hand_collision_links_, true);

    for (std::size_t i = 0; i < candidates_.size(); ++i)
    {
      mtc::InterfaceState state(scene);
      state.properties().set("target_pose", candidates_[i]);

      mtc::SubTrajectory trajectory;
      trajectory.setCost(costs_[i]);
      trajectory.setComment("DGL grasp candidate " + std::to_string(i));
      spawn(std::move(state), std::move(trajectory));
    }
  }

private:
  moveit_msgs::msg::RobotState pregrasp_;
  std::vector<geometry_msgs::msg::PoseStamped> candidates_;
  std::vector<double> costs_;
  std::string target_object_id_;
  std::vector<std::string> hand_collision_links_;
};

class MTCTaskNode
{
public:
  MTCTaskNode(const rclcpp::NodeOptions& options);

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr getNodeBaseInterface();

  void doTask();

private:
  bool requestGraspCandidates();
  bool prepareTargetObject();

  // Compose an MTC task from a series of stages.
  mtc::Task createTask();
  mtc::Task createHomeTask();
  mtc::Task task_;
  rclcpp::Node::SharedPtr node_;
  std::vector<geometry_msgs::msg::PoseStamped> grasp_candidates_;
  std::vector<double> grasp_costs_;
};

MTCTaskNode::MTCTaskNode(const rclcpp::NodeOptions& options)
  : node_{ std::make_shared<rclcpp::Node>("mtc_node", options) }
{
  if (!node_->has_parameter("target_object_id"))
    node_->declare_parameter<std::string>("target_object_id", "target_object");
  if (!node_->has_parameter("target_size_x"))
    node_->declare_parameter<double>("target_size_x", 0.08);
  if (!node_->has_parameter("target_size_y"))
    node_->declare_parameter<double>("target_size_y", 0.08);
  if (!node_->has_parameter("target_size_z"))
    node_->declare_parameter<double>("target_size_z", 0.12);
  if (!node_->has_parameter("target_offset_x"))
    node_->declare_parameter<double>("target_offset_x", 0.0);
  if (!node_->has_parameter("target_offset_y"))
    node_->declare_parameter<double>("target_offset_y", 0.0);
  if (!node_->has_parameter("target_offset_z"))
    node_->declare_parameter<double>("target_offset_z", 0.0);
  if (!node_->has_parameter("octomap_rebuild_wait_seconds"))
    node_->declare_parameter<double>("octomap_rebuild_wait_seconds", 1.0);
}

rclcpp::node_interfaces::NodeBaseInterface::SharedPtr MTCTaskNode::getNodeBaseInterface()
{
  return node_->get_node_base_interface();
}

bool MTCTaskNode::requestGraspCandidates()
{
  using SampleGraspPoses = dgl_ros_interfaces::action::SampleGraspPoses;
  using GoalHandle = rclcpp_action::ClientGoalHandle<SampleGraspPoses>;

  struct RequestState
  {
    std::mutex mutex;
    std::condition_variable condition;
    bool done{ false };
    bool succeeded{ false };
    std::vector<geometry_msgs::msg::PoseStamped> candidates;
    std::vector<double> costs;
  };

  auto client = rclcpp_action::create_client<SampleGraspPoses>(node_, "/sample_grasp_poses");
  if (!client->wait_for_action_server(std::chrono::seconds(10)))
  {
    RCLCPP_ERROR(LOGGER, "DGL action server '/sample_grasp_poses' is not available");
    return false;
  }

  auto request_state = std::make_shared<RequestState>();
  SampleGraspPoses::Goal goal;
  goal.action_name = "sample_grasp_poses";

  rclcpp_action::Client<SampleGraspPoses>::SendGoalOptions options;
  options.goal_response_callback = [request_state](const GoalHandle::SharedPtr& goal_handle) {
    if (!goal_handle)
    {
      std::lock_guard<std::mutex> lock(request_state->mutex);
      request_state->done = true;
      request_state->condition.notify_one();
    }
  };
  options.feedback_callback =
      [request_state](GoalHandle::SharedPtr, const std::shared_ptr<const SampleGraspPoses::Feedback> feedback) {
        std::lock_guard<std::mutex> lock(request_state->mutex);
        request_state->candidates = feedback->grasp_candidates;
        request_state->costs = feedback->costs;
      };
  options.result_callback = [request_state](const GoalHandle::WrappedResult& result) {
    std::lock_guard<std::mutex> lock(request_state->mutex);
    request_state->succeeded = result.code == rclcpp_action::ResultCode::SUCCEEDED;
    request_state->done = true;
    request_state->condition.notify_one();
  };

  client->async_send_goal(goal, options);

  std::unique_lock<std::mutex> lock(request_state->mutex);
  if (!request_state->condition.wait_for(lock, std::chrono::seconds(120),
                                         [&request_state]() { return request_state->done; }))
  {
    RCLCPP_ERROR(LOGGER, "Timed out while waiting for DGL grasp candidates");
    client->async_cancel_all_goals();
    return false;
  }

  if (!request_state->succeeded || request_state->candidates.empty())
  {
    RCLCPP_ERROR(LOGGER, "DGL action did not return any grasp candidates");
    return false;
  }
  if (request_state->candidates.size() != request_state->costs.size())
  {
    RCLCPP_ERROR(LOGGER, "DGL returned %zu candidates but %zu costs",
                 request_state->candidates.size(), request_state->costs.size());
    return false;
  }

  std::vector<std::size_t> priority(request_state->candidates.size());
  for (std::size_t i = 0; i < priority.size(); ++i)
    priority[i] = i;
  std::stable_sort(priority.begin(), priority.end(), [&request_state](std::size_t lhs, std::size_t rhs) {
    return request_state->costs[lhs] < request_state->costs[rhs];
  });

  grasp_candidates_.clear();
  grasp_costs_.clear();
  grasp_candidates_.reserve(priority.size());
  grasp_costs_.reserve(priority.size());
  for (const std::size_t index : priority)
  {
    grasp_candidates_.push_back(request_state->candidates[index]);
    grasp_costs_.push_back(request_state->costs[index]);
  }
  RCLCPP_INFO(LOGGER, "Received %zu grasp candidates from DGL", grasp_candidates_.size());
  return true;
}

bool MTCTaskNode::prepareTargetObject()
{
  if (grasp_candidates_.empty())
    return false;

  const std::string& frame_id = grasp_candidates_.front().header.frame_id;
  if (frame_id.empty() || 
    std::any_of(grasp_candidates_.begin(), grasp_candidates_.end(), [&frame_id](const auto& candidate) { return candidate.header.frame_id != frame_id;})
  )
  {
    RCLCPP_ERROR(LOGGER, "All DGL grasp candidates must use the same non-empty frame");
    return false;
  }

  moveit_msgs::msg::CollisionObject object;
  object.id = node_->get_parameter("target_object_id").as_string();
  object.operation = moveit_msgs::msg::CollisionObject::ADD;

  try
  {
    // Read the active sensors_3d.yaml values from MoveIt instead of duplicating them.
    auto parameters = std::make_shared<rclcpp::AsyncParametersClient>(node_, "/move_group");
    
    if (!parameters->wait_for_service(std::chrono::seconds(5)))
      throw std::runtime_error("MoveIt parameter service is unavailable");
    
    auto settings_future = parameters->get_parameters({"octomap_resolution", "octomap_frame", "camera_pointcloud.max_range", "camera_pointcloud.point_subsample", "camera_pointcloud.point_cloud_topic" });
    
    if (settings_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
      throw std::runtime_error("Timed out reading MoveIt OctoMap parameters");
    
    const auto settings = settings_future.get();
    const double resolution = settings.at(0).as_double() * VOXEL_SCALE_FACTOR;
    const std::string map_frame = settings.at(1).as_string();
    const double max_range = settings.at(2).as_double();
    const int64_t subsample = settings.at(3).as_int();
    const std::string raw_topic = settings.at(4).as_string();
    
    if (!std::isfinite(resolution) || resolution <= 0.0 || map_frame.empty() || !std::isfinite(max_range) || max_range <= 0.0 || subsample <= 0)
      throw std::runtime_error("Invalid MoveIt OctoMap parameters");

    // A separate node lets wait_for_message receive data while node_ is already spinning.
    auto cloud_node = std::make_shared<rclcpp::Node>("mtc_target_cloud_receiver");
    tf2_ros::Buffer tf_buffer(cloud_node->get_clock());
    tf2_ros::TransformListener tf_listener(tf_buffer);
    sensor_msgs::msg::PointCloud2 raw_cloud, cloud;
    
    if (!rclcpp::wait_for_message(raw_cloud, cloud_node, raw_topic, std::chrono::seconds(9999), rclcpp::SensorDataQoS()) ||
        !rclcpp::wait_for_message(cloud, cloud_node, "/camera/depth/points_cleaned_yes_table_removed", std::chrono::seconds(9999), rclcpp::SensorDataQoS()))
      throw std::runtime_error("Timed out waiting for target point clouds");
    
    if (raw_cloud.header.frame_id.empty() || cloud.header.frame_id.empty())
      throw std::runtime_error("Point cloud frame_id is empty");

    tf2::Transform map_from_cloud;
    map_from_cloud.setIdentity();
    
    if (cloud.header.frame_id != map_frame)
      tf2::fromMsg(tf_buffer.lookupTransform(map_frame, cloud.header.frame_id, cloud.header.stamp, rclcpp::Duration::from_seconds(1.0)).transform, map_from_cloud);
    
    tf2::Transform map_from_camera;
    map_from_camera.setIdentity();
    
    if (raw_cloud.header.frame_id != map_frame)
      tf2::fromMsg(tf_buffer.lookupTransform(map_frame, raw_cloud.header.frame_id, cloud.header.stamp, rclcpp::Duration::from_seconds(1.0)).transform, map_from_camera);

    // OctoMap keys give identical voxel boundaries and centers to the environment map.
    octomap::OcTree grid(resolution);
    octomap::KeySet keys;
    for (uint64_t row = 0; row < cloud.height; row += static_cast<uint64_t>(subsample))
    {
      sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
      x += row * cloud.width;
      y += row * cloud.width;
      z += row * cloud.width;
      for (uint64_t col = 0; col < cloud.width; col += static_cast<uint64_t>(subsample), x += subsample, y += subsample, z += subsample)
      {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z))
          continue;
        
        const tf2::Vector3 point = map_from_cloud * tf2::Vector3(*x, *y, *z);
        octomap::OcTreeKey key;
        
        if ((point - map_from_camera.getOrigin()).length2() <= max_range * max_range && grid.coordToKeyChecked(point.x(), point.y(), point.z(), key))
          keys.insert(key);
      }
    }
    
    if (keys.empty())
      throw std::runtime_error("The target cloud contains no usable voxels");

    object.header.frame_id = map_frame;
    shape_msgs::msg::SolidPrimitive voxel;
    voxel.type = shape_msgs::msg::SolidPrimitive::BOX;
    voxel.dimensions = { resolution, resolution, resolution };
    object.primitives.reserve(keys.size());
    object.primitive_poses.reserve(keys.size());
    
    for (const auto& key : keys)
    {
      const auto center = grid.keyToCoord(key);
      geometry_msgs::msg::Pose voxel_pose;
      voxel_pose.position.x = center.x();
      voxel_pose.position.y = center.y();
      voxel_pose.position.z = center.z();
      voxel_pose.orientation.w = 1.0;
      object.primitives.push_back(voxel);
      object.primitive_poses.push_back(voxel_pose);
    }
    // Standard MoveIt shape exclusion applies padding_scale/padding_offset and
    // continues excluding these boxes during every subsequent sensor update.
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(LOGGER, "Failed to build target voxel CollisionObject: %s", error.what());
    return false;
  }

  moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

  if (!planning_scene_interface.applyCollisionObject(object))
  {
    RCLCPP_ERROR(LOGGER, "Failed to add target CollisionObject '%s'", object.id.c_str());
    return false;
  }

  auto clear_octomap = node_->create_client<std_srvs::srv::Empty>("/clear_octomap");
  if (!clear_octomap->wait_for_service(std::chrono::seconds(5)))
  {
    RCLCPP_ERROR(LOGGER, "Service '/clear_octomap' is not available");
    return false;
  }

  auto future = clear_octomap->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
  if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
  {
    RCLCPP_ERROR(LOGGER, "Timed out while clearing the OctoMap");
    return false;
  }

  const double rebuild_wait = node_->get_parameter("octomap_rebuild_wait_seconds").as_double();
  if (rebuild_wait > 0.0)
    rclcpp::sleep_for(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(rebuild_wait)));

  RCLCPP_INFO(LOGGER,
              "Registered target '%s' with %zu voxels in frame '%s', cleared OctoMap, and waited %.2f s",
              object.id.c_str(), object.primitives.size(), object.header.frame_id.c_str(), rebuild_wait);
  return true;
}

void MTCTaskNode::doTask()
{
  if (!requestGraspCandidates())
    return;
  if (!prepareTargetObject())
    return;

  try
  {
    task_ = createTask();
    task_.init();
  }
  catch (mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(LOGGER, e);
    return;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(LOGGER, "Failed to create task: %s", e.what());
    return;
  }

  if (!task_.plan(5))
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task planning failed");
    return;
  }
  task_.introspection().publishSolution(*task_.solutions().front());

  auto result = task_.execute(*task_.solutions().front());
  if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Task execution failed");
    return;
  }

  auto clear_octomap = node_->create_client<std_srvs::srv::Empty>("/clear_octomap");
  if (!clear_octomap->wait_for_service(std::chrono::seconds(5)))
  {
    RCLCPP_ERROR(LOGGER, "Service '/clear_octomap' is not available after release");
    return;
  }

  auto clear_future = clear_octomap->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
  if (clear_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
  {
    RCLCPP_ERROR(LOGGER, "Timed out while clearing the OctoMap after release");
    return;
  }

  const double rebuild_wait = node_->get_parameter("octomap_rebuild_wait_seconds").as_double();
  if (rebuild_wait > 0.0)
    rclcpp::sleep_for(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(rebuild_wait)));

  RCLCPP_INFO(LOGGER, "Released target and cleared OctoMap; waited %.2f s", rebuild_wait);

  try
  {
    mtc::Task home_task = createHomeTask();
    home_task.init();

    if (!home_task.plan(5))
    {
      RCLCPP_ERROR_STREAM(LOGGER, "Home task planning failed");
      return;
    }

    home_task.introspection().publishSolution(*home_task.solutions().front());
    const auto home_result = home_task.execute(*home_task.solutions().front());
    if (home_result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
      RCLCPP_ERROR_STREAM(LOGGER, "Home task execution failed");
  }
  catch (mtc::InitStageException& e)
  {
    RCLCPP_ERROR_STREAM(LOGGER, e);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(LOGGER, "Failed to create or execute home task: %s", e.what());
  }

  return;
}

mtc::Task MTCTaskNode::createTask()
{
  mtc::Task task;
  task.stages()->setName("Areum II left gripper task");
  task.loadRobotModel(node_);

  const std::string arm_group_name = "areumii_arm_l";
  const std::string hand_group_name = "areumii_gripper_l";
  const std::string eef_name = "gripper_l";
  const std::string hand_frame = "gripper_hand_link_L_1";
  const std::string target_object_id = node_->get_parameter("target_object_id").as_string();

  const std::string world_frame = "world";

  constexpr double pi = 3.14159265358979323846;

  const std::map<std::string, double> open_gripper = {
    { "gripper_left_finger_joint_L", open_gripper_L_PRISM },
  };
  const std::map<std::string, double> closed_gripper = {
    { "gripper_left_finger_joint_L", close_gripper_L_PRISM },
  };
  // Set task properties
  task.setProperty("group", arm_group_name);
  task.setProperty("eef", eef_name);
  task.setProperty("ik_frame", hand_frame);

  // Set planner
  auto sampling_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node_);
  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian_planner->setMaxVelocityScalingFactor(0.5);
  cartesian_planner->setMaxAccelerationScalingFactor(0.5);
  cartesian_planner->setStepSize(0.01);

  {
    task.add(std::make_unique<mtc::stages::CurrentState>("current state"));
  }

  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collision with target");
    stage->allowCollisions(target_object_id,
                            *task.getRobotModel()->getJointModelGroup(hand_group_name), true);
    task.add(std::move(stage));
  }

  const std::map<std::string, double> left_home_pose = {
    { "shoulder_pitch_joint_L", 77.0 * pi / 180.0 },
    { "shoulder_roll_joint_L", 0.0},
    { "shouler_yaw_joint_L", 0.0},
    { "elbow_joint_L", 112.0 * pi / 180.0 },
    { "wrist_roll_joint_L", 0.0},
    { "wrist_yaw_joint_L", 0.0},
    { "wrist_pitch_joint_L", 38.0 * pi / 180.0 },
  };

  const std::map<std::string, double> right_home_pose = {
    { "shoulder_pitch_joint_R", 77.0 * pi / 180.0 },
    { "shoulder_roll_joint_R", 0.0},
    { "shoulder_yaw_joint_R", 0.0},
    { "elbow_joint_R", 112.0 * pi / 180.0 },
    { "wrist_roll_joint_R", 0.0},
    { "wrist_yaw_joint_R", 0.0},
    { "wrist_pitch_joint_R", 38.0 * pi / 180.0 },
  };

  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("move right arm to home", interpolation_planner);
    stage->setGroup("areumii_arm_r");
    stage->setGoal(right_home_pose);
    task.add(std::move(stage));
  }

  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("move left arm to home", interpolation_planner);
    stage->setGroup("areumii_arm_l");
    stage->setGoal(left_home_pose);
    task.add(std::move(stage));
  }

  mtc::Stage* open_hand_stage = nullptr;
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation_planner);
    stage->setGroup(hand_group_name);
    stage->setGoal(open_gripper);
    open_hand_stage = stage.get();
    task.add(std::move(stage));
  }

  {
    auto stage = std::make_unique<mtc::stages::Connect>(
        "move to pick", mtc::stages::Connect::GroupPlannerVector{
                            { arm_group_name, sampling_planner },
                            { hand_group_name, interpolation_planner } });
    stage->setProperty("merge_mode", mtc::stages::Connect::SEQUENTIAL);
    stage->setTimeout(5.0);
    stage->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(stage));
  }

  {
    auto pick = std::make_unique<mtc::SerialContainer>("pick highest-priority DGL grasp");
    task.properties().exposeTo(pick->properties(), { "eef", "group", "ik_frame" });
    pick->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group", "ik_frame" });

    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("approach object", cartesian_planner);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->properties().set("marker_ns", "approach_object");
      stage->setIKFrame(hand_frame);
      stage->setMinMaxDistance(0.005, 0.08);
      geometry_msgs::msg::Vector3Stamped direction;
      direction.header.frame_id = hand_frame;
      direction.vector.z = -1.0; // gripper_hand_link_L_1 의 -z 방향이 EE 의 approch 방향임
      stage->setDirection(direction);
      pick->insert(std::move(stage));
    }

    {
      auto generator = std::make_unique<DglGraspPoseGenerator>(
          "generate deep grasp poses", grasp_candidates_, grasp_costs_, target_object_id,
          task.getRobotModel()->getJointModelGroup(hand_group_name)->getLinkModelNamesWithCollisionGeometry());
      generator->properties().configureInitFrom(mtc::Stage::PARENT);
      generator->properties().set("marker_ns", "grasp_pose");
      moveit_msgs::msg::RobotState pregrasp_state;
      pregrasp_state.is_diff = true;
      pregrasp_state.joint_state.name = { "gripper_left_finger_joint_L" };
      pregrasp_state.joint_state.position = { open_gripper.at("gripper_left_finger_joint_L") };
      generator->setPreGraspPose(pregrasp_state);
      generator->setMonitoredStage(open_hand_stage);

      Eigen::Isometry3d grasp_frame_transform = Eigen::Isometry3d::Identity();

      // GPD 가 생성한 EE Pose 좌표계에 맞추기 위한 회전 변환.

      // [Real]
      grasp_frame_transform.linear() =
      Eigen::AngleAxisd(pi / 2.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
      // gpd_config.yaml 
      // direction = +1 0 0 로 할 경우 grasp frame 을 다음과 같이 정의 해야함.

      // [Isaac]
      // grasp_frame_transform.linear() =
      //   (Eigen::AngleAxisd(pi / 2.0, Eigen::Vector3d::UnitY())).toRotationMatrix();



      // grasp_frame_transform.linear() =
      // (Eigen::AngleAxisd(pi / 2.0, Eigen::Vector3d::UnitY()) *
      //  Eigen::AngleAxisd(-pi / 2.0, Eigen::Vector3d::UnitX()))
      //     .toRotationMatrix();
      // gpd_config.yaml 
      // direction = 0.8660254038 0 -0.5 로 할 경우 grasp frame 을 다음과 같이 정의 해야함.



      auto stage = std::make_unique<mtc::stages::ComputeIK>("compute grasp IK", std::move(generator));
      stage->setMaxIKSolutions(4);
      stage->setMinSolutionDistance(5.0);
      stage->setIKFrame(grasp_frame_transform, hand_frame);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      stage->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      pick->insert(std::move(stage));
    }


    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation_planner);
      stage->setGroup(hand_group_name);
      stage->setGoal(closed_gripper);
      pick->insert(std::move(stage));
    }

    // target object 와 octomap 의 충돌 무시
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>(
          "allow target octomap collision");
      stage->allowCollisions(target_object_id, "<octomap>", true);
      pick->insert(std::move(stage));
    }

    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach target");
      stage->attachObject(target_object_id, hand_frame);
      pick->insert(std::move(stage));
    }


    {
      auto lift = std::make_unique<mtc::Fallbacks>("lift object");
      constexpr double max_height = 0.25;
      auto add_lift = [&](int dx_mm, int dy_mm) {
        const double dx = dx_mm / 1000.0;
        const double dy = dy_mm / 1000.0;
        const double length = std::hypot(dx, dy, max_height);
        auto stage = std::make_unique<mtc::stages::MoveRelative>(
            "lift (world dx=" + std::to_string(dx_mm) + ", dy=" + std::to_string(dy_mm) + " mm)",
            cartesian_planner);
        stage->restrictDirection(mtc::PropagatingEitherWay::FORWARD);
        stage->setGroup(arm_group_name);
        stage->setIKFrame(hand_frame);
        stage->properties().set("marker_ns", "lift_object");
        // MoveRelative measures distance along the line; require MIN_LIFT_HEIGHT in world z.
        stage->setMinMaxDistance(MIN_LIFT_HEIGHT * (length / max_height), length);
        geometry_msgs::msg::Vector3Stamped direction;
        direction.header.frame_id = world_frame;
        direction.vector.x = dx;
        direction.vector.y = dy;
        direction.vector.z = max_height;
        stage->setDirection(direction);
        lift->add(std::move(stage));
      };
      add_lift(0, 0);
      for (int offset_mm : { 25, 50 })
        for (int x : { 0, -1, 1 })
          for (int y : { 0, -1, 1 })
            if (x != 0 || y != 0)
              add_lift(x * offset_mm, y * offset_mm);
      pick->insert(std::move(lift));
    }

    task.add(std::move(pick));
  }

  // Release the grasp after lifting.
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("open left hand after lift", interpolation_planner);
    stage->setGroup(hand_group_name);
    stage->setGoal(open_gripper);
    task.add(std::move(stage));
  }

  // Detach the target first, then remove the voxel collision object from the planning scene.
  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach target after lift");
    stage->detachObject(target_object_id, hand_frame);
    task.add(std::move(stage));
  }

  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("remove target collision voxels");
    stage->removeObject(target_object_id);
    task.add(std::move(stage));
  }

  return task;
}

mtc::Task MTCTaskNode::createHomeTask()
{
  mtc::Task task;
  task.stages()->setName("Areum II return to home task");
  task.loadRobotModel(node_);

  constexpr double pi = 3.14159265358979323846;
  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();

  const std::map<std::string, double> left_home_pose = {
    { "shoulder_pitch_joint_L", 77.0 * pi / 180.0 },
    { "shoulder_roll_joint_L", 0.0},
    { "shouler_yaw_joint_L", 0.0},
    { "elbow_joint_L", 112.0 * pi / 180.0 },
    { "wrist_roll_joint_L", 0.0},
    { "wrist_yaw_joint_L", 0.0},
    { "wrist_pitch_joint_L", 38.0 * pi / 180.0 },
  };

  const std::map<std::string, double> right_home_pose = {
    { "shoulder_pitch_joint_R", 77.0 * pi / 180.0 },
    { "shoulder_roll_joint_R", 0.0},
    { "shoulder_yaw_joint_R", 0.0},
    { "elbow_joint_R", 112.0 * pi / 180.0 },
    { "wrist_roll_joint_R", 0.0},
    { "wrist_yaw_joint_R", 0.0},
    { "wrist_pitch_joint_R", 38.0 * pi / 180.0 },
  };

  task.add(std::make_unique<mtc::stages::CurrentState>("current state for home task"));

  {
    auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("ignore octomap for home task");
    stage->allowCollisions("<octomap>", true);
    task.add(std::move(stage));
  }

  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("move left arm to final home", interpolation_planner);
    stage->setGroup("areumii_arm_l");
    stage->setGoal(left_home_pose);
    task.add(std::move(stage));
  }

  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("move right arm to final home", interpolation_planner);
    stage->setGroup("areumii_arm_r");
    stage->setGoal(right_home_pose);
    task.add(std::move(stage));
  }

  return task;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);

  auto mtc_task_node = std::make_shared<MTCTaskNode>(options);
  rclcpp::executors::MultiThreadedExecutor executor;

  auto spin_thread = std::make_unique<std::thread>([&executor, &mtc_task_node]() {
    executor.add_node(mtc_task_node->getNodeBaseInterface());
    executor.spin();
    executor.remove_node(mtc_task_node->getNodeBaseInterface());
  });

  mtc_task_node->doTask();

  rclcpp::shutdown();
  spin_thread->join();
  return 0;
}
