// Copyright (c) 2025, Open Navigation LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License. Reserved.

#include <math.h>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/duration.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rclcpp/rate.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "nav2_ros_common/service_client.hpp"
#include "nav2_core/route_exceptions.hpp"
#include "nav2_route/route_tracker.hpp"
#include "nav2_route/route_server.hpp"


using namespace nav2_route;  // NOLINT

class RoutePlannerErrorTester : public RoutePlanner
{
public:
  RoutePlannerErrorTester() = default;

  Route findRoute(
    Graph & graph, unsigned int start_index, unsigned int goal_index,
    const std::vector<unsigned int> & blocked_ids,
    const RouteRequest & route_request) override
  {
    const NodePtr & start_node = &graph.at(start_index);

    // Special inputs to trigger specific exceptions for server testing
    if (start_node->nodeid == 399u) {
      throw std::runtime_error("runtime_error");
    } else if (start_node->nodeid == 400u) {
      throw nav2_core::RouteException("RouteException");
    } else if (start_node->nodeid == 401u) {
      throw nav2_core::RouteTFError("RouteTFError");
    } else if (start_node->nodeid == 402u) {
      throw nav2_core::NoValidGraph("NoValidGraph");
    } else if (start_node->nodeid == 403u) {
      throw nav2_core::IndeterminantNodesOnGraph("IndeterminantNodesOnGraph");
    } else if (start_node->nodeid == 404u) {
      throw nav2_core::TimedOut("TimedOut");
    } else if (start_node->nodeid == 405u) {
      throw nav2_core::NoValidRouteCouldBeFound("NoValidRouteCouldBeFound");
    } else if (start_node->nodeid == 406u) {
      throw nav2_core::OperationFailed("OperationFailed");
    } else if (start_node->nodeid == 407u) {
      throw nav2_core::InvalidEdgeScorerUse("InvalidEdgeScorerUse");
    }

    // If none set, just call the base class
    return RoutePlanner::findRoute(graph, start_index, goal_index, blocked_ids, route_request);
  }
};

class RouteServerWrapper : public RouteServer
{
public:
  explicit RouteServerWrapper(const rclcpp::NodeOptions & options)
  : RouteServer(options)
  {}

  void lifecycleCycle()
  {
    on_configure(rclcpp_lifecycle::State());
    on_activate(rclcpp_lifecycle::State());
    on_deactivate(rclcpp_lifecycle::State());
    on_cleanup(rclcpp_lifecycle::State());
    on_shutdown(rclcpp_lifecycle::State());
  }

  void startup()
  {
    on_configure(rclcpp_lifecycle::State());
    on_activate(rclcpp_lifecycle::State());
  }

  void configure()
  {
    on_configure(rclcpp_lifecycle::State());
  }

  void activate()
  {
    on_activate(rclcpp_lifecycle::State());
  }

  void shutdown()
  {
    on_deactivate(rclcpp_lifecycle::State());
    on_cleanup(rclcpp_lifecycle::State());
  }

  void testPrint(
    const std::shared_ptr<const nav2_msgs::action::ComputeRoute::Goal> goal,
    const std::exception & ex)
  {
    exceptionWarning(goal, ex);
  }

  rclcpp::Duration findPlanningDurationWrapper(const rclcpp::Time & start)
  {
    return findPlanningDuration(start);
  }

  void populateActionResultWrapper(
    std::shared_ptr<nav2_msgs::action::ComputeRoute::Result> result,
    const Route & route,
    const nav_msgs::msg::Path & path,
    const rclcpp::Duration & planning_duration)
  {
    return populateActionResult(result, route, path, planning_duration);
  }

  bool isRequestValidWrapper()
  {
    return isRequestValid<ComputeAndTrackRoute>(compute_and_track_route_server_);
  }

  void setNontrivialGraph()
  {
    graph_.resize(1);
  }

  // Expose graph size to verify failed replacement is non-destructive.
  size_t graphSize() const
  {
    return graph_.size();
  }

  bool trackingRunning()
  {
    return compute_and_track_route_server_->is_running();
  }

  void useErrorCodePlanner()
  {
    route_planner_ = std::make_shared<RoutePlannerErrorTester>();
  }

  Route findPrecomputedRoute(
    const nav2_msgs::msg::Route & route, ReroutingState & rerouting_info)
  {
    auto goal = std::make_shared<TrackPrecomputedRouteGoal>();
    goal->route = route;
    return findRoute(std::shared_ptr<const TrackPrecomputedRouteGoal>(goal), rerouting_info);
  }

  void setRobotTransform(const double x = 0.0, const double y = 0.0)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "base_link";
    transform.header.stamp = now();
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.rotation.w = 1.0;
    transform_manager_->getRawBuffer()->setTransform(transform, "test", false);
  }
};

// Sends tracking requests and records the feedback each time the progress along the route changes
template<typename ActionT>
class TrackingClient
{
public:
  using Feedback = typename ActionT::Feedback;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

  explicit TrackingClient(const std::string & action_name)
  : node_(std::make_shared<rclcpp::Node>(action_name + "_client")),
    client_(rclcpp_action::create_client<ActionT>(node_, action_name))
  {
    executor_.add_node(node_);
  }

  void sendGoal(
    const typename ActionT::Goal & goal,
    std::function<void(const Feedback &)> on_feedback = [] (const Feedback &) {})
  {
    feedback.clear();
    typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
    options.feedback_callback =
      [this, on_feedback](auto, const std::shared_ptr<const Feedback> msg) {
        if (feedback.empty() || feedback.back().next_node_id != msg->next_node_id ||
          feedback.back().current_edge_id != msg->current_edge_id)
        {
          feedback.push_back(*msg);
          on_feedback(*msg);
        }
      };
    auto future = client_->async_send_goal(goal, options);
    ASSERT_EQ(
      executor_.spin_until_future_complete(future, std::chrono::seconds(5)),
      rclcpp::FutureReturnCode::SUCCESS);
    goal_handle_ = future.get();
    ASSERT_NE(goal_handle_, nullptr);
  }

  bool waitForNextNode(const unsigned int node_id)
  {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
      if (!feedback.empty() && feedback.back().next_node_id == node_id) {
        return true;
      }
      executor_.spin_some();
      rclcpp::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }

  typename GoalHandle::WrappedResult getResult()
  {
    auto future = client_->async_get_result(goal_handle_);
    if (executor_.spin_until_future_complete(future, std::chrono::seconds(5)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      throw std::runtime_error("No result received");
    }
    return future.get();
  }

  void cancel()
  {
    client_->async_cancel_goal(goal_handle_);
  }

  std::vector<Feedback> feedback;

protected:
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  typename rclcpp_action::Client<ActionT>::SharedPtr client_;
  typename GoalHandle::SharedPtr goal_handle_;
};

inline nav2_msgs::msg::Route getRouteMsg(
  const std::vector<unsigned int> & node_ids, const std::vector<unsigned int> & edge_ids)
{
  nav2_msgs::msg::Route route;
  for (const unsigned int id : node_ids) {
    route.nodes.emplace_back().nodeid = id;
  }
  for (const unsigned int id : edge_ids) {
    route.edges.emplace_back().edgeid = id;
  }
  return route;
}

// The AWS graph has nodes 1, 2, 4 and 3 in a straight line, connected by edges 78, 79 and 80
inline std::shared_ptr<RouteServerWrapper> getAWSGraphServer()
{
  auto server = std::make_shared<RouteServerWrapper>(rclcpp::NodeOptions());
  server->declare_parameter(
    "graph_filepath", rclcpp::ParameterValue(
      nav2::get_package_share_directory("nav2_route") + "/graphs/aws_graph.geojson"));
  server->startup();
  return server;
}

TEST(RouteServerTest, test_lifecycle)
{
  rclcpp::NodeOptions options;
  auto server = std::make_shared<RouteServerWrapper>(options);
  server->lifecycleCycle();
  server.reset();
}

TEST(RouteServerTest, test_set_srv)
{
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_route");
  std::string real_filepath = pkg_share_dir + "/graphs/aws_graph.geojson";

  rclcpp::NodeOptions options;
  auto server = std::make_shared<RouteServerWrapper>(options);
  server->declare_parameter("graph_filepath", rclcpp::ParameterValue(real_filepath));
  auto node_thread = std::make_unique<nav2::NodeThread>(server);
  auto node2 = std::make_shared<rclcpp::Node>("my_node2");

  server->startup();
  auto srv_client =
    nav2::ServiceClient<nav2_msgs::srv::SetRouteGraph>(
    "route_server/set_route_graph", node2);
  auto req = std::make_shared<nav2_msgs::srv::SetRouteGraph::Request>();
  req->graph_filepath = "non/existent/path.json";
  auto resp = srv_client.invoke(req, std::chrono::nanoseconds(1000000000));
  EXPECT_FALSE(resp->success);

  auto req2 = std::make_shared<nav2_msgs::srv::SetRouteGraph::Request>();
  req2->graph_filepath = real_filepath;
  auto resp2 = srv_client.invoke(req2, std::chrono::nanoseconds(1000000000));
  EXPECT_TRUE(resp2->success);
  const auto graph_size = server->graphSize();
  EXPECT_GT(graph_size, 0u);

  auto req3 = std::make_shared<nav2_msgs::srv::SetRouteGraph::Request>();
  req3->graph_filepath = nav2::get_package_share_directory("nav2_route") +
    "/test/test_graphs/invalid.json";
  auto resp3 = srv_client.invoke(req3, std::chrono::nanoseconds(1000000000));
  EXPECT_FALSE(resp3->success);
  EXPECT_EQ(server->graphSize(), graph_size);

  server->shutdown();
  node_thread.reset();
  server.reset();
}

inline Route getRoute()
{
  static Node node1, node2, node3;
  node1.nodeid = 1;
  node1.coords.x = 0.0;
  node1.coords.y = 0.0;
  node2.nodeid = 2;
  node2.coords.x = 10.0;
  node2.coords.y = 0.0;
  node3.nodeid = 3;
  node3.coords.x = 20.0;
  node3.coords.y = 0.0;

  static DirectionalEdge edge1, edge2;
  edge1.edgeid = 5;
  edge1.start = &node1;
  edge1.end = &node2;
  edge2.edgeid = 6;
  edge2.start = &node2;
  edge2.end = &node3;

  Route route;
  route.start_node = &node1;
  route.edges.push_back(&edge1);
  route.edges.push_back(&edge2);
  return route;
}

TEST(RouteServerTest, test_minor_utils)
{
  rclcpp::NodeOptions options;
  auto server = std::make_shared<RouteServerWrapper>(options);

  // Find planning duration should print and provide duration
  rclcpp::Time start(1000, 0, RCL_ROS_TIME);
  auto dur = server->findPlanningDurationWrapper(start);
  EXPECT_TRUE(dur.seconds() > 1e2);

  // This should print the goal info regarding error
  nav2_msgs::action::ComputeRoute::Goal goal_raw;
  auto goal = std::make_shared<const nav2_msgs::action::ComputeRoute::Goal>(goal_raw);
  std::runtime_error ex("Hi:-)");
  server->testPrint(goal, ex);

  // Populate the result message with content
  auto result = std::make_shared<nav2_msgs::action::ComputeRoute::Result>();
  Route route = getRoute();
  nav_msgs::msg::Path path;
  path.poses.resize(406);
  server->populateActionResultWrapper(result, route, path, dur);
  EXPECT_EQ(result->path.poses.size(), path.poses.size());
  EXPECT_EQ(result->route.edges.size(), route.edges.size());

  server.reset();
}

TEST(RouteServerTest, test_request_valid)
{
  rclcpp::NodeOptions options;
  auto server = std::make_shared<RouteServerWrapper>(options);

  // Should be nullptr
  EXPECT_FALSE(server->isRequestValidWrapper());

  // Should be inactive
  server->configure();
  EXPECT_FALSE(server->isRequestValidWrapper());

  // Should be active, but graph is empty
  server->activate();
  EXPECT_FALSE(server->isRequestValidWrapper());

  // Should be valid now
  server->setNontrivialGraph();
  EXPECT_TRUE(server->isRequestValidWrapper());

  server.reset();
}

TEST(RouteServerTest, test_complete_action_api)
{
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_route");
  std::string real_file = pkg_share_dir + "/graphs/aws_graph.geojson";

  rclcpp::NodeOptions options;
  auto server = std::make_shared<RouteServerWrapper>(options);
  server->declare_parameter("graph_filepath", rclcpp::ParameterValue(real_file));
  auto node_thread = std::make_unique<nav2::NodeThread>(server);
  server->startup();
  server->setRobotTransform();

  // Compute a simple route action request
  auto node2 = std::make_shared<rclcpp::Node>("my_node2");
  auto compute_client =
    rclcpp_action::create_client<nav2_msgs::action::ComputeRoute>(node2, "compute_route");

  nav2_msgs::action::ComputeRoute::Goal goal;
  goal.start_id = 1u;
  goal.goal_id = 1u;
  goal.use_poses = false;
  auto future_goal = compute_client->async_send_goal(goal);

  rclcpp::spin_until_future_complete(node2, future_goal);
  auto goal_handle = future_goal.get();
  auto result_future = compute_client->async_get_result(goal_handle);
  rclcpp::spin_until_future_complete(node2, result_future);
  auto result = result_future.get().result;
  EXPECT_EQ(result->route.edges.size(), 0u);
  EXPECT_NEAR(result->route.route_cost, 0.0, 1e-6);
  EXPECT_EQ(result->route.nodes[0].nodeid, 1u);

  // Compute a route and tracking request
  auto track_client =
    rclcpp_action::create_client<nav2_msgs::action::ComputeAndTrackRoute>(
    node2, "compute_and_track_route");

  nav2_msgs::action::ComputeAndTrackRoute::Goal goal2;
  goal2.start_id = 1u;
  goal2.goal_id = 2u;
  goal2.use_poses = false;
  auto future_goal2 = track_client->async_send_goal(goal2);

  rclcpp::spin_until_future_complete(node2, future_goal2);
  auto goal_handle2 = future_goal2.get();

  // Preempt it
  rclcpp::Rate r(1.0);
  r.sleep();
  auto future_goal3 = track_client->async_send_goal(goal2);
  rclcpp::spin_until_future_complete(node2, future_goal3);
  auto goal_handle3 = future_goal3.get();

  // Request a reroute
  auto node_int = std::make_shared<rclcpp::Node>("my_node2");
  auto srv_client =
    nav2::ServiceClient<std_srvs::srv::Trigger>(
    "route_server/ReroutingService/reroute", node_int);
  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto resp = srv_client.invoke(req, std::chrono::nanoseconds(1000000000));
  EXPECT_TRUE(resp->success);

  // Cancel them all
  track_client->async_cancel_all_goals();

  auto result_future3 = track_client->async_get_result(goal_handle3);
  rclcpp::spin_until_future_complete(node2, result_future3);
  auto code = result_future3.get().code;
  EXPECT_EQ(code, rclcpp_action::ResultCode::CANCELED);

  // Make sure it still shuts down completely after real work
  server->shutdown();
  node_thread.reset();
  server.reset();
}

TEST(RouteServerTest, test_error_codes)
{
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_route");
  std::string real_file = pkg_share_dir + "/test/test_graphs/error_codes.geojson";

  rclcpp::NodeOptions options;
  auto server = std::make_shared<RouteServerWrapper>(options);
  server->declare_parameter("graph_filepath", rclcpp::ParameterValue(real_file));
  auto node_thread = std::make_unique<nav2::NodeThread>(server);
  server->startup();

  // This uses the error code planner rather than the built-in planner
  // to test throwing error conditions in the action and how that's handled by the server.
  server->useErrorCodePlanner();

  // Compute a simple route action request
  using nav2_msgs::action::ComputeAndTrackRoute;
  auto node2 = std::make_shared<rclcpp::Node>("my_node2");
  auto compute_client =
    rclcpp_action::create_client<ComputeAndTrackRoute>(node2, "compute_and_track_route");

  // These make use of poses to bypass data structure lookups and `map` to bypass TF
  // Our test planner will still use the start ID
  nav2_msgs::action::ComputeAndTrackRoute::Goal goal;
  goal.use_start = true;
  goal.use_poses = true;
  goal.start.header.frame_id = "map";
  goal.goal.header.frame_id = "map";
  goal.goal.pose.position.x = 1.0;  // On graph, just make sure always different
  for (unsigned int i = 399; i != 408; i++) {
    goal.start.pose.position.x = static_cast<float>(i);
    auto future_goal = compute_client->async_send_goal(goal);

    rclcpp::spin_until_future_complete(node2, future_goal);
    auto goal_handle = future_goal.get();
    auto result_future = compute_client->async_get_result(goal_handle);
    rclcpp::spin_until_future_complete(node2, result_future);
    auto result = result_future.get().result;
    if (i == 399u) {
      EXPECT_EQ(result->error_code, i + 1u);  // Also UNKNOWN, just distinguished differently
    } else {
      EXPECT_EQ(result->error_code, i);
    }
  }

  server->shutdown();
  node_thread.reset();
  server.reset();
}

TEST(RouteServerTest, test_set_graph_while_routing)
{
  std::string pkg_share_dir = nav2::get_package_share_directory("nav2_route");

  rclcpp::NodeOptions options;
  auto server = std::make_shared<RouteServerWrapper>(options);
  server->declare_parameter(
    "graph_filepath", rclcpp::ParameterValue(pkg_share_dir + "/graphs/aws_graph.geojson"));
  auto node_thread = std::make_unique<nav2::NodeThread>(server);
  server->startup();
  server->setRobotTransform();
  const size_t original_size = server->graphSize();
  ASSERT_GT(original_size, 0u);

  // Keep the robot pose fresh so the tracker keeps running.
  auto * server_ptr = server.get();
  auto tf_timer = server->create_wall_timer(
    std::chrono::milliseconds(20), [server_ptr]() {server_ptr->setRobotTransform();});

  auto node2 = std::make_shared<rclcpp::Node>("set_graph_client");
  auto track_client = rclcpp_action::create_client<nav2_msgs::action::ComputeAndTrackRoute>(
    node2, "compute_and_track_route");

  nav2_msgs::action::ComputeAndTrackRoute::Goal goal;
  goal.start_id = 1u;
  goal.goal_id = 20u;
  goal.use_poses = false;
  auto future_goal = track_client->async_send_goal(goal);
  ASSERT_EQ(
    rclcpp::spin_until_future_complete(node2, future_goal, std::chrono::seconds(5)),
    rclcpp::FutureReturnCode::SUCCESS);
  auto goal_handle = future_goal.get();
  ASSERT_TRUE(goal_handle != nullptr);

  auto wait_running = [&](bool expected) {
      const auto start = std::chrono::steady_clock::now();
      while (server->trackingRunning() != expected &&
        std::chrono::steady_clock::now() - start < std::chrono::seconds(5))
      {
        rclcpp::sleep_for(std::chrono::milliseconds(20));
      }
      return server->trackingRunning() == expected;
    };
  ASSERT_TRUE(wait_running(true));

  auto srv_node = std::make_shared<rclcpp::Node>("set_graph_srv_client");
  auto srv_client = nav2::ServiceClient<nav2_msgs::srv::SetRouteGraph>(
    "route_server/set_route_graph", srv_node);
  auto req = std::make_shared<nav2_msgs::srv::SetRouteGraph::Request>();
  req->graph_filepath = pkg_share_dir + "/graphs/sample_graph.geojson";

  // A route is running: replacing the graph now would free the nodes it points at.
  auto resp = srv_client.invoke(req, std::chrono::seconds(2));
  ASSERT_TRUE(resp != nullptr);
  EXPECT_FALSE(resp->success);
  EXPECT_EQ(server->graphSize(), original_size);

  track_client->async_cancel_all_goals();
  auto result_future = track_client->async_get_result(goal_handle);
  rclcpp::spin_until_future_complete(node2, result_future, std::chrono::seconds(5));
  ASSERT_TRUE(wait_running(false));

  // No route running anymore, so the graph can be replaced.
  auto resp2 = srv_client.invoke(req, std::chrono::seconds(2));
  ASSERT_TRUE(resp2 != nullptr);
  EXPECT_TRUE(resp2->success);
  EXPECT_NE(server->graphSize(), original_size);

  tf_timer->cancel();
  node_thread.reset();
  server->shutdown();
}

TEST(RouteServerTest, test_find_precomputed_route)
{
  auto server = getAWSGraphServer();

  auto findRoute = [&](
    const std::vector<unsigned int> & nodes, const std::vector<unsigned int> & edges) {
      ReroutingState rerouting_info;
      return server->findPrecomputedRoute(getRouteMsg(nodes, edges), rerouting_info);
    };

  Route route = findRoute({1, 2, 4, 3}, {78, 79, 80});
  EXPECT_EQ(route.start_node->nodeid, 1u);
  ASSERT_EQ(route.edges.size(), 3u);
  EXPECT_EQ(route.edges[0]->edgeid, 78u);
  EXPECT_EQ(route.edges[1]->edgeid, 79u);
  EXPECT_EQ(route.edges[2]->edgeid, 80u);
  EXPECT_EQ(route.edges[2]->end->nodeid, 3u);

  // Single node and revisiting nodes
  EXPECT_EQ(findRoute({1}, {}).start_node->nodeid, 1u);
  EXPECT_EQ(findRoute({1, 2, 1, 2}, {78, 88, 78}).edges.size(), 3u);

  using nav2_core::NoValidRouteCouldBeFound;
  EXPECT_THROW(findRoute({}, {}), NoValidRouteCouldBeFound);
  EXPECT_THROW(findRoute({1, 2}, {}), NoValidRouteCouldBeFound);
  EXPECT_THROW(findRoute({999}, {}), NoValidRouteCouldBeFound);  // Unknown node
  EXPECT_THROW(findRoute({1, 2}, {999}), NoValidRouteCouldBeFound);  // Unknown edge
  EXPECT_THROW(findRoute({1, 2}, {88}), NoValidRouteCouldBeFound);  // Reverse direction
  EXPECT_THROW(findRoute({1, 4}, {79}), NoValidRouteCouldBeFound);  // Starts elsewhere
  EXPECT_THROW(findRoute({1, 4}, {78}), NoValidRouteCouldBeFound);  // Ends elsewhere

  server->shutdown();
}

TEST(RouteServerTest, test_find_precomputed_route_again)
{
  auto server = getAWSGraphServer();
  server->setRobotTransform(-4.0, 2.0);  // Along edge 79
  const auto msg = getRouteMsg({1, 2, 4, 3}, {78, 79, 80});

  // Looking up the same request again is a reroute, which is not possible
  ReroutingState rerouting_info;
  const Route route = server->findPrecomputedRoute(msg, rerouting_info);
  rerouting_info.blocked_ids = {79u};
  try {
    server->findPrecomputedRoute(msg, rerouting_info);
    FAIL() << "Rerouting should fail";
  } catch (const nav2_core::OperationFailed & ex) {
    EXPECT_NE(std::string(ex.what()).find("79"), std::string::npos);
  }

  // Preempted while on edge 79, which leads to the new route
  rerouting_info.reset();
  rerouting_info.curr_edge = route.edges[1];
  Route new_route = server->findPrecomputedRoute(getRouteMsg({4, 3}, {80}), rerouting_info);
  EXPECT_EQ(new_route.start_node->nodeid, 4u);
  EXPECT_EQ(new_route.edges.size(), 1u);
  EXPECT_EQ(rerouting_info.curr_edge, route.edges[1]);
  EXPECT_NEAR(rerouting_info.closest_pt_on_edge.y, 2.0, 1e-3);

  // The new route starts with edge 79
  rerouting_info.reset();
  rerouting_info.curr_edge = route.edges[1];
  new_route = server->findPrecomputedRoute(getRouteMsg({2, 4, 3}, {79, 80}), rerouting_info);
  EXPECT_EQ(new_route.start_node->nodeid, 4u);
  EXPECT_EQ(new_route.edges.size(), 1u);
  EXPECT_EQ(rerouting_info.curr_edge, route.edges[1]);

  // The new route is elsewhere
  rerouting_info.reset();
  rerouting_info.curr_edge = route.edges[1];
  new_route = server->findPrecomputedRoute(msg, rerouting_info);
  EXPECT_EQ(new_route.edges.size(), 3u);
  EXPECT_EQ(rerouting_info.curr_edge, nullptr);

  server->shutdown();
}

TEST(RouteServerTest, test_track_precomputed_route)
{
  using nav2_msgs::action::ComputeAndTrackRoute;
  using nav2_msgs::action::TrackPrecomputedRoute;
  auto server = getAWSGraphServer();
  server->setRobotTransform();
  auto node_thread = std::make_unique<nav2::NodeThread>(server);

  // Move the robot straight to each next node
  auto moveRobot = [&](const auto & feedback) {
      for (const auto & node : feedback.route.nodes) {
        if (node.nodeid == feedback.next_node_id) {
          server->setRobotTransform(node.position.x, node.position.y);
        }
      }
    };

  TrackingClient<ComputeAndTrackRoute> compute_client("compute_and_track_route");
  ComputeAndTrackRoute::Goal compute_goal;
  compute_goal.start_id = 1u;
  compute_goal.goal_id = 3u;
  compute_client.sendGoal(compute_goal, moveRobot);
  EXPECT_EQ(compute_client.getResult().code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_TRUE(compute_client.waitForNextNode(0u));

  // Tracking the same route should be no different when it was computed elsewhere
  TrackingClient<TrackPrecomputedRoute> client("track_precomputed_route");
  TrackPrecomputedRoute::Goal goal;
  goal.route = compute_client.feedback.front().route;
  client.sendGoal(goal, moveRobot);
  auto result = client.getResult();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_GT(rclcpp::Duration(result.result->execution_duration).nanoseconds(), 0);
  ASSERT_TRUE(client.waitForNextNode(0u));

  ASSERT_EQ(client.feedback.size(), 5u);
  ASSERT_EQ(client.feedback.size(), compute_client.feedback.size());
  for (size_t i = 0; i != client.feedback.size(); i++) {
    const auto & expected = compute_client.feedback[i];
    const auto & actual = client.feedback[i];
    EXPECT_EQ(actual.last_node_id, expected.last_node_id);
    EXPECT_EQ(actual.next_node_id, expected.next_node_id);
    EXPECT_EQ(actual.current_edge_id, expected.current_edge_id);
    EXPECT_EQ(actual.rerouted, expected.rerouted);
    EXPECT_EQ(actual.operations_triggered, expected.operations_triggered);
    EXPECT_EQ(actual.route.nodes, expected.route.nodes);
    EXPECT_EQ(actual.route.edges, expected.route.edges);
    EXPECT_EQ(actual.route.route_cost, expected.route.route_cost);
    EXPECT_EQ(actual.path.poses, expected.path.poses);
  }

  server->shutdown();
  node_thread.reset();
}

TEST(RouteServerTest, test_preempt_precomputed_route)
{
  using nav2_msgs::action::ComputeAndTrackRoute;
  using nav2_msgs::action::TrackPrecomputedRoute;
  auto server = getAWSGraphServer();
  server->setRobotTransform(-4.0, -3.35);  // At node 1
  auto node_thread = std::make_unique<nav2::NodeThread>(server);

  // Extend the route while along edge 79
  TrackingClient<TrackPrecomputedRoute> client("track_precomputed_route");
  TrackPrecomputedRoute::Goal goal;
  goal.route = getRouteMsg({1, 2, 4}, {78, 79});
  client.sendGoal(goal);
  ASSERT_TRUE(client.waitForNextNode(2u));
  server->setRobotTransform(-4.0, 0.65);
  ASSERT_TRUE(client.waitForNextNode(4u));
  server->setRobotTransform(-4.0, 2.0);

  goal.route = getRouteMsg({4, 3}, {80});
  client.sendGoal(goal);
  ASSERT_TRUE(client.waitForNextNode(4u));
  EXPECT_TRUE(client.feedback.front().rerouted);
  EXPECT_EQ(client.feedback.front().last_node_id, 2u);
  EXPECT_EQ(client.feedback.front().current_edge_id, 79u);
  EXPECT_NEAR(client.feedback.front().path.poses.front().pose.position.y, 2.0, 1e-3);

  server->setRobotTransform(-4.0, 3.65);
  ASSERT_TRUE(client.waitForNextNode(3u));
  server->setRobotTransform(-4.0, 5.65);
  EXPECT_EQ(client.getResult().code, rclcpp_action::ResultCode::SUCCEEDED);

  // Preempting computed routes does not continue the edge
  server->setRobotTransform(-4.0, 0.65);
  TrackingClient<ComputeAndTrackRoute> compute_client("compute_and_track_route");
  ComputeAndTrackRoute::Goal compute_goal;
  compute_goal.start_id = 2u;
  compute_goal.goal_id = 4u;
  compute_client.sendGoal(compute_goal);
  ASSERT_TRUE(compute_client.waitForNextNode(4u));
  server->setRobotTransform(-4.0, 2.0);

  compute_goal.start_id = 4u;
  compute_goal.goal_id = 3u;
  compute_client.sendGoal(compute_goal);
  ASSERT_TRUE(compute_client.waitForNextNode(4u));
  EXPECT_EQ(compute_client.feedback.front().last_node_id, 0u);
  EXPECT_EQ(compute_client.feedback.front().current_edge_id, 0u);
  compute_client.cancel();
  EXPECT_EQ(compute_client.getResult().code, rclcpp_action::ResultCode::CANCELED);

  server->shutdown();
  node_thread.reset();
}

TEST(RouteServerTest, test_precomputed_route_failures)
{
  using nav2_msgs::action::ComputeAndTrackRoute;
  using nav2_msgs::action::TrackPrecomputedRoute;
  auto server = getAWSGraphServer();
  server->setRobotTransform();
  auto node_thread = std::make_unique<nav2::NodeThread>(server);

  TrackingClient<TrackPrecomputedRoute> client("track_precomputed_route");
  TrackPrecomputedRoute::Goal goal;
  client.sendGoal(goal);
  auto result = client.getResult();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->error_code, TrackPrecomputedRoute::Result::NO_VALID_ROUTE);

  // Only one of the actions can track a route at a time
  goal.route = getRouteMsg({1, 2}, {78});
  client.sendGoal(goal);
  ASSERT_TRUE(client.waitForNextNode(1u));
  TrackingClient<ComputeAndTrackRoute> compute_client("compute_and_track_route");
  ComputeAndTrackRoute::Goal compute_goal;
  compute_goal.start_id = 1u;
  compute_goal.goal_id = 3u;
  compute_client.sendGoal(compute_goal);
  auto compute_result = compute_client.getResult();
  EXPECT_EQ(compute_result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(compute_result.result->error_code, ComputeAndTrackRoute::Result::UNKNOWN);

  client.cancel();
  EXPECT_EQ(client.getResult().code, rclcpp_action::ResultCode::CANCELED);

  // Rerouting is left to the client
  client.sendGoal(goal);
  ASSERT_TRUE(client.waitForNextNode(1u));
  auto reroute_node = std::make_shared<rclcpp::Node>("reroute_client");
  nav2::ServiceClient<std_srvs::srv::Trigger> reroute_client(
    "route_server/ReroutingService/reroute", reroute_node);
  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  EXPECT_TRUE(reroute_client.invoke(request, std::chrono::seconds(2))->success);
  result = client.getResult();
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.result->error_code, TrackPrecomputedRoute::Result::OPERATION_FAILED);

  server->shutdown();
  node_thread.reset();
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
