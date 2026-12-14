// Pick the cube and place it, as one MoveIt Task Constructor task. Simulation only.
// The whole task is planned (with collision checking) before anything moves; execute:=true then runs the solution.
// Structure follows irb1200_mtc/src/assembly_task.cpp, reduced to one cube.
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/task.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace mtc = moveit::task_constructor;
using namespace std::chrono_literals;
static const rclcpp::Logger LOG = rclcpp::get_logger("pick_place_task");
static const std::vector<std::string> GRIPPER_LINKS{ "gripper_base", "finger_left", "finger_right" };

// Time parameterisation for the straight-line stages. TOTG can leave a last-point velocity like 3e-5 rad/s instead of 0,
// and joint_trajectory_controller rejects such a goal ("Velocity of last trajectory point ... is not zero"). Set it to 0
// here instead of loosening the controller (allow_nonzero_velocity_at_trajectory_end) for every lesson.
class StopAtEnd : public trajectory_processing::TimeOptimalTrajectoryGeneration
{
public:
  using TimeOptimalTrajectoryGeneration::computeTimeStamps;
  bool computeTimeStamps(robot_trajectory::RobotTrajectory& t, const double velocity_scaling,
                         const double acceleration_scaling) const override
  {
    if (!TimeOptimalTrajectoryGeneration::computeTimeStamps(t, velocity_scaling, acceleration_scaling))
      return false;
    // BOTH ends: a stage planned backwards (the approach, from the grasp) is reversed afterwards, so its first point
    // becomes the last one the controller sees.
    if (!t.empty())
      for (const auto& point : { t.getFirstWayPointPtr(), t.getLastWayPointPtr() })
      {
        point->zeroVelocities();
        point->zeroAccelerations();
      }
    return true;
  }
};

struct Cube
{
  double x, y, z, yaw;
};

static double param(const rclcpp::Node::SharedPtr& n, const std::string& name)
{
  return n->get_parameter(name).as_double();
}

// Median of 10 camera poses of the cube (/vision/cube_pose, frame base_link = world origin).
static bool cubeFromCamera(const rclcpp::Node::SharedPtr& node, Cube& cube)
{
  std::mutex m;
  std::vector<Cube> got;
  auto sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/vision/cube_pose", 10, [&](const geometry_msgs::msg::PoseStamped& p) {
        std::lock_guard<std::mutex> lock(m);
        const auto& q = p.pose.orientation;
        got.push_back({ p.pose.position.x, p.pose.position.y, p.pose.position.z,
                        std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) });
      });
  for (int i = 0; i < 100; ++i)
  {
    std::this_thread::sleep_for(100ms);
    std::lock_guard<std::mutex> lock(m);
    if (got.size() >= 10)
    {
      auto median = [&](double Cube::*field) {
        std::vector<double> v;
        for (const auto& c : got)
          v.push_back(c.*field);
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
      };
      cube = { median(&Cube::x), median(&Cube::y), median(&Cube::z), median(&Cube::yaw) };
      return true;
    }
  }
  return false;
}

static moveit_msgs::msg::CollisionObject box(const std::string& id, const std::vector<double>& size, double x, double y,
                                             double z, double yaw)
{
  moveit_msgs::msg::CollisionObject o;
  o.id = id;
  o.header.frame_id = "world";
  shape_msgs::msg::SolidPrimitive s;
  s.type = shape_msgs::msg::SolidPrimitive::BOX;
  s.dimensions = { size[0], size[1], size[2] };
  o.primitives = { s };
  o.pose.position.x = x;
  o.pose.position.y = y;
  o.pose.position.z = z;
  o.pose.orientation.z = std::sin(yaw / 2);
  o.pose.orientation.w = std::cos(yaw / 2);
  o.operation = moveit_msgs::msg::CollisionObject::ADD;
  return o;
}

// Table, camera and cube into move_group's planning scene. A cube left attached by an aborted run is detached first.
static bool setupScene(const rclcpp::Node::SharedPtr& node, const Cube& cube)
{
  moveit::planning_interface::PlanningSceneInterface psi;
  if (!psi.getAttachedObjects({ "cube" }).empty())
  {
    moveit_msgs::msg::AttachedCollisionObject a;
    a.object.id = "cube";
    a.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi.applyAttachedCollisionObject(a);
  }
  const auto table = node->get_parameter("table_size").as_double_array();
  const auto table_xy = node->get_parameter("table_xy").as_double_array();
  const auto cam = node->get_parameter("camera_xyz").as_double_array();
  const double edge = param(node, "cube_size");
  std::vector<std::string> stale;  // other objects of an earlier run
  for (const auto& id : psi.getKnownObjectNames())
    if (id.rfind("other_", 0) == 0)
      stale.push_back(id);
  if (!stale.empty())
    psi.removeCollisionObjects(stale);
  std::vector<moveit_msgs::msg::CollisionObject> objects{
    box("table", table, table_xy[0], table_xy[1], table[2] / 2, 0.0),
    box("camera", { 0.08, 0.08, 0.08 }, cam[0], cam[1], cam[2] + 0.02, 0.0),  // a little above the lens
    box("cube", { edge, edge, edge }, cube.x, cube.y, cube.z, cube.yaw)
  };
  // optional: more cubes of the same size lying on the table, to be avoided: [x1, y1, x2, y2, ...]
  if (node->has_parameter("obstacles"))
  {
    const auto xy = node->get_parameter("obstacles").as_double_array();
    for (size_t i = 0; i + 1 < xy.size(); i += 2)
      objects.push_back(box("other_" + std::to_string(i / 2), { edge, edge, edge }, xy[i], xy[i + 1], cube.z, 0.0));
  }
  return psi.applyCollisionObjects(objects);
}

static mtc::Task createTask(const rclcpp::Node::SharedPtr& node)
{
  mtc::Task task;
  task.stages()->setName("pick and place the cube");
  task.loadRobotModel(node);
  task.setProperty("group", "arm");
  task.setProperty("eef", "gripper");
  task.setProperty("ik_frame", "gripper_tcp");

  // solvers: who computes the motion of a stage
  auto sampling = std::make_shared<mtc::solvers::PipelinePlanner>(node, "ompl", "RRTConnectkConfigDefault");
  sampling->setMaxVelocityScalingFactor(param(node, "arm_scaling"));
  sampling->setMaxAccelerationScalingFactor(param(node, "arm_scaling"));
  auto line = std::make_shared<mtc::solvers::CartesianPath>();
  line->setMaxVelocityScalingFactor(param(node, "line_scaling"));
  line->setMaxAccelerationScalingFactor(param(node, "line_scaling"));
  line->setStepSize(0.005);
  line->setTimeParameterization(std::make_shared<StopAtEnd>());
  auto fingers = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  fingers->setMaxVelocityScalingFactor(param(node, "gripper_scaling"));
  fingers->setMaxAccelerationScalingFactor(param(node, "gripper_scaling"));

  auto vertical = [&](const std::string& name, double direction) {
    auto s = std::make_unique<mtc::stages::MoveRelative>(name, line);
    s->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    s->setIKFrame("gripper_tcp");
    geometry_msgs::msg::Vector3Stamped v;
    v.header.frame_id = "world";
    v.vector.z = direction;
    s->setDirection(v);
    s->setMinMaxDistance(param(node, "approach_min"), param(node, "approach_max"));
    return s;
  };
  auto gripperTo = [&](const std::string& name, double position) {
    auto s = std::make_unique<mtc::stages::MoveTo>(name, fingers);
    s->setGroup("gripper");
    s->setGoal(std::map<std::string, double>{ { "finger_left_joint", position } });
    return s;
  };
  auto allow = [](const std::string& name, const std::vector<std::string>& links, bool value) {
    auto s = std::make_unique<mtc::stages::ModifyPlanningScene>(name);
    s->allowCollisions("cube", links, value);
    return s;
  };

  task.add(std::make_unique<mtc::stages::CurrentState>("current state"));  // generator
  mtc::Stage* start = nullptr;
  {
    auto s = gripperTo("open gripper first", param(node, "open_position"));
    start = s.get();
    task.add(std::move(s));
  }
  task.add(std::make_unique<mtc::stages::Connect>(  // connector
      "move above the cube", mtc::stages::Connect::GroupPlannerVector{ { "arm", sampling } }));

  mtc::Stage* attached = nullptr;
  {
    auto pick = std::make_unique<mtc::SerialContainer>("pick");
    task.properties().exposeTo(pick->properties(), { "group", "eef", "ik_frame" });
    pick->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "eef", "ik_frame" });
    pick->insert(vertical("approach", -1.0));
    {
      auto gen = std::make_unique<mtc::stages::GenerateGraspPose>("grasp yaw candidates");  // generator
      gen->properties().configureInitFrom(mtc::Stage::PARENT);
      moveit_msgs::msg::RobotState open_state;
      open_state.is_diff = true;
      open_state.joint_state.name = { "finger_left_joint" };
      open_state.joint_state.position = { param(node, "open_position") };
      gen->setPreGraspPose(open_state);
      gen->setObject("cube");
      gen->setAngleDelta(M_PI / 2.0);  // a cube looks the same every quarter turn
      gen->setMonitoredStage(start);
      // wanted gripper_tcp pose in the cube frame: at the cube centre, tool pointing down
      const Eigen::Isometry3d cube_to_tcp(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY()));
      auto ik = std::make_unique<mtc::stages::ComputeIK>("grasp IK", std::move(gen));  // wrapper
      ik->setMaxIKSolutions(4);
      ik->setMinSolutionDistance(1.0);
      ik->setIKFrame(cube_to_tcp.inverse(), "gripper_tcp");
      ik->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      pick->insert(std::move(ik));
    }
    pick->insert(allow("allow fingers to touch the cube", GRIPPER_LINKS, true));
    pick->insert(allow("allow cube on the table", { "table" }, true));  // before attaching: the cube still rests on it
    pick->insert(gripperTo("close gripper", param(node, "close_position")));
    {
      auto s = std::make_unique<mtc::stages::ModifyPlanningScene>("attach cube");
      s->attachObject("cube", "gripper_tcp");
      attached = s.get();
      pick->insert(std::move(s));
    }
    pick->insert(vertical("lift", 1.0));
    pick->insert(allow("forbid cube on the table", { "table" }, false));
    task.add(std::move(pick));
  }
  task.add(std::make_unique<mtc::stages::Connect>(
      "carry to the target", mtc::stages::Connect::GroupPlannerVector{ { "arm", sampling } }));
  {
    auto place = std::make_unique<mtc::SerialContainer>("place");
    task.properties().exposeTo(place->properties(), { "group", "eef", "ik_frame" });
    place->properties().configureInitFrom(mtc::Stage::PARENT, { "group", "eef", "ik_frame" });
    place->insert(allow("allow cube to meet the table", { "table" }, true));
    place->insert(vertical("lower", -1.0));
    {
      auto gen = std::make_unique<mtc::stages::GeneratePlacePose>("release pose");
      gen->properties().configureInitFrom(mtc::Stage::PARENT);
      gen->setObject("cube");
      geometry_msgs::msg::PoseStamped target;  // cube centre at release, 2 mm above the table
      target.header.frame_id = "world";
      target.pose.position.x = param(node, "place_x");
      target.pose.position.y = param(node, "place_y");
      target.pose.position.z = node->get_parameter("table_size").as_double_array()[2] + param(node, "cube_size") / 2 + 0.002;
      target.pose.orientation.w = 1.0;
      gen->setPose(target);
      gen->setMonitoredStage(attached);
      auto ik = std::make_unique<mtc::stages::ComputeIK>("release IK", std::move(gen));
      ik->setMaxIKSolutions(4);
      ik->setMinSolutionDistance(1.0);
      ik->setIKFrame("cube");
      ik->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      place->insert(std::move(ik));
    }
    place->insert(gripperTo("open gripper", param(node, "open_position")));
    {
      auto s = std::make_unique<mtc::stages::ModifyPlanningScene>("detach cube");
      s->detachObject("cube", "gripper_tcp");
      place->insert(std::move(s));
    }
    place->insert(vertical("retreat", 1.0));
    // allowances stay in move_group's scene after execution: take them back
    place->insert(allow("forbid contacts again", GRIPPER_LINKS, false));
    place->insert(allow("forbid cube on the table again", { "table" }, false));
    task.add(std::move(place));
  }
  {
    // where the arm waits afterwards: the SRDF state "home", or the joint values end_joints (6 numbers) if given
    const bool custom = node->has_parameter("end_joints");
    auto s = std::make_unique<mtc::stages::MoveTo>(custom ? "go to rest" : "go home", sampling);
    s->setGroup("arm");
    if (custom)
    {
      const auto q = node->get_parameter("end_joints").as_double_array();
      std::map<std::string, double> goal;
      for (size_t i = 0; i < q.size(); ++i)
        goal["joint_" + std::to_string(i + 1)] = q[i];
      s->setGoal(goal);
    }
    else
      s->setGoal("home");
    task.add(std::move(s));
  }
  return task;
}

static bool run(const rclcpp::Node::SharedPtr& node)
{
  const bool execute = node->get_parameter("execute").as_bool();
  Cube cube{ param(node, "cube_x"), param(node, "cube_y"),
             node->get_parameter("table_size").as_double_array()[2] + param(node, "cube_size") / 2, param(node, "cube_yaw") };
  if (node->get_parameter("use_vision").as_bool() && !cubeFromCamera(node, cube))
  {
    RCLCPP_ERROR(LOG, "RESULT: FAIL no cube pose on /vision/cube_pose (is the detector running and the marker visible?)");
    return false;
  }
  RCLCPP_INFO(LOG, "cube at (%.3f, %.3f, %.3f) yaw %.2f rad", cube.x, cube.y, cube.z, cube.yaw);
  if (!setupScene(node, cube))
  {
    RCLCPP_ERROR(LOG, "RESULT: FAIL could not apply the planning scene (is move_group running?)");
    return false;
  }
  mtc::Task task = createTask(node);
  try
  {
    task.init();
  }
  catch (const mtc::InitStageException& e)
  {
    std::ostringstream os;
    os << e;
    RCLCPP_ERROR_STREAM(LOG, "RESULT: FAIL task is not consistent:\n" << os.str());
    return false;
  }
  if (!task.plan(5) || task.solutions().empty())
  {
    task.printState();  // solutions per stage: the failure analysis starts here
    task.stages()->traverseRecursively([](const mtc::Stage& stage, unsigned int) {
      std::map<std::string, int> reasons;
      for (const auto& failure : stage.failures())
        ++reasons[failure->comment()];
      for (const auto& r : reasons)
        RCLCPP_ERROR(LOG, "  stage '%s': %d x %s", stage.name().c_str(), r.second, r.first.c_str());
      return true;
    });
    RCLCPP_ERROR(LOG, "RESULT: FAIL no solution (nothing moved)");
    return false;
  }
  task.printState();
  task.introspection().publishSolution(*task.solutions().front());
  RCLCPP_INFO(LOG, "planned %zu solution(s), best cost %.2f", task.solutions().size(), task.solutions().front()->cost());
  if (!execute)
  {
    RCLCPP_INFO(LOG, "RESULT: PASS planned (execute:=true to move the simulated arm)");
    return true;
  }
  const auto code = task.execute(*task.solutions().front());
  const bool ok = code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  // SUCCESS means the motions ran, NOT that the cube was held: check_mtc.py looks at the cube.
  RCLCPP_INFO(LOG, "RESULT: %s execution error_code %d", ok ? "PASS" : "FAIL", code.val);
  return ok;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pick_place_task",
                                             rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });
  bool ok = false;
  try
  {
    ok = run(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(LOG, "RESULT: FAIL %s", e.what());
  }
  if (node->get_parameter_or("keep_alive", false))  // keeps the solution browsable in RViz
    spinner.join();
  executor.cancel();
  if (spinner.joinable())
    spinner.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
