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

#include <algorithm>

#include "nav2_route/route_server.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

namespace nav2_route
{

RouteServer::RouteServer(const rclcpp::NodeOptions & options)
: nav2::LifecycleNode("route_server", "", options)
{}

nav2::CallbackReturn
RouteServer::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring");

  transform_manager_ = nav2::create_transform_manager(this);

  auto node = shared_from_this();
  graph_vis_publisher_ =
    node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "route_graph", nav2::qos::LatchedPublisherQoS());

  route_publisher_ = create_publisher<nav2_msgs::msg::Route>("route");

  compute_route_server_ = create_action_server<ComputeRoute>(
    "compute_route",
    std::bind(&RouteServer::computeRoute, this),
    nullptr, std::chrono::milliseconds(500), true);

  compute_and_track_route_server_ = create_action_server<ComputeAndTrackRoute>(
    "compute_and_track_route",
    std::bind(&RouteServer::computeAndTrackRoute, this),
    nullptr, std::chrono::milliseconds(500), true);

  track_precomputed_route_server_ = create_action_server<TrackPrecomputedRoute>(
    "track_precomputed_route",
    std::bind(&RouteServer::trackPrecomputedRoute, this),
    nullptr, std::chrono::milliseconds(500), true);

  set_graph_service_ = node->create_service<nav2_msgs::srv::SetRouteGraph>(
    std::string(node->get_name()) + "/set_route_graph",
    std::bind(
      &RouteServer::setRouteGraph, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

  route_frame_ = this->declare_or_get_parameter(
    "route_frame", std::string("map"));
  base_frame_ = this->declare_or_get_parameter(
    "base_frame", std::string("base_link"));
  max_planning_time_ = this->declare_or_get_parameter(
    "max_planning_time", 2.0);

  // Create costmap subscriber
  std::string costmap_topic = this->declare_or_get_parameter(
    "costmap_topic", std::string("global_costmap/costmap_raw"));
  costmap_subscriber_ = std::make_shared<nav2_costmap_2d::CostmapSubscriber>(node, costmap_topic);

  try {
    graph_loader_ = std::make_shared<GraphLoader>(node, transform_manager_, route_frame_);
    if (!graph_loader_->loadGraphFromParameter(graph_, id_to_graph_map_)) {
      return nav2::CallbackReturn::FAILURE;
    }

    goal_intent_extractor_ = std::make_shared<GoalIntentExtractor>();
    goal_intent_extractor_->configure(
      node, graph_, &id_to_graph_map_, transform_manager_, costmap_subscriber_, route_frame_,
        base_frame_);

    route_planner_ = std::make_shared<RoutePlanner>();
    route_planner_->configure(node, transform_manager_, costmap_subscriber_);

    route_tracker_ = std::make_shared<RouteTracker>();
    route_tracker_->configure(
      node, transform_manager_, costmap_subscriber_, route_frame_, base_frame_);

    path_converter_ = std::make_shared<PathConverter>();
    path_converter_->configure(node);
  } catch (std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Failed to configure route server: %s", e.what());
    return nav2::CallbackReturn::FAILURE;
  }

  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
RouteServer::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating");
  compute_route_server_->activate();
  compute_and_track_route_server_->activate();
  track_precomputed_route_server_->activate();
  graph_vis_publisher_->on_activate();
  graph_vis_publisher_->publish(utils::toMsg(graph_, route_frame_, this->now()));
  route_publisher_->on_activate();
  createBond();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
RouteServer::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating");
  compute_route_server_->deactivate();
  compute_and_track_route_server_->deactivate();
  track_precomputed_route_server_->deactivate();
  graph_vis_publisher_->on_deactivate();
  route_publisher_->on_deactivate();
  destroyBond();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
RouteServer::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up");
  compute_route_server_.reset();
  compute_and_track_route_server_.reset();
  track_precomputed_route_server_.reset();
  set_graph_service_.reset();
  graph_loader_.reset();
  route_planner_.reset();
  route_tracker_.reset();
  path_converter_.reset();
  goal_intent_extractor_.reset();
  graph_vis_publisher_.reset();
  route_publisher_.reset();
  transform_manager_.reset();
  graph_.clear();
  return nav2::CallbackReturn::SUCCESS;
}

nav2::CallbackReturn
RouteServer::on_shutdown(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Shutting down");
  return nav2::CallbackReturn::SUCCESS;
}

rclcpp::Duration
RouteServer::findPlanningDuration(const rclcpp::Time & start_time)
{
  auto cycle_duration = this->now() - start_time;
  if (max_planning_time_ > 0.0 && cycle_duration.seconds() > max_planning_time_) {
    RCLCPP_WARN(
      get_logger(),
      "Route planner missed its desired rate of %.4f Hz. Current loop rate is %.4f Hz",
      1 / max_planning_time_, 1 / cycle_duration.seconds());
  }

  return cycle_duration;
}

template<typename ActionT>
bool
RouteServer::isRequestValid(
  typename nav2::SimpleActionServer<ActionT>::SharedPtr & action_server)
{
  if (!action_server || !action_server->is_server_active()) {
    RCLCPP_DEBUG(get_logger(), "Action server unavailable or inactive. Stopping.");
    return false;
  }

  if (action_server->is_cancel_requested()) {
    RCLCPP_INFO(get_logger(), "Goal was canceled. Canceling route planning action.");
    action_server->terminate_all();
    return false;
  }

  if (graph_.empty()) {
    RCLCPP_INFO(get_logger(), "No graph set! Aborting request.");
    action_server->terminate_current();
    return false;
  }

  return true;
}

void RouteServer::populateActionResult(
  std::shared_ptr<ComputeRoute::Result> result,
  const Route & route,
  const nav_msgs::msg::Path & path,
  const rclcpp::Duration & planning_duration)
{
  result->route = utils::toMsg(route, route_frame_, this->now());
  result->path = path;
  result->planning_time = planning_duration;
}

void RouteServer::populateActionResult(
  std::shared_ptr<ComputeAndTrackRoute::Result> result,
  const Route &,
  const nav_msgs::msg::Path &,
  const rclcpp::Duration & execution_duration)
{
  result->execution_duration = execution_duration;
}

void RouteServer::populateActionResult(
  std::shared_ptr<TrackPrecomputedRoute::Result> result,
  const Route &,
  const nav_msgs::msg::Path &,
  const rclcpp::Duration & execution_duration)
{
  result->execution_duration = execution_duration;
}

template<typename GoalT>
Route RouteServer::findRoute(
  const std::shared_ptr<const GoalT> goal,
  ReroutingState & rerouting_info)
{
  // Find the search boundaries
  auto [start_route, end_route] = goal_intent_extractor_->findStartandGoal(goal);

  // If we're rerouting, use the rerouting start node and pose as the new start
  if (rerouting_info.rerouting_start_id != std::numeric_limits<unsigned int>::max()) {
    start_route = id_to_graph_map_.at(rerouting_info.rerouting_start_id);
    goal_intent_extractor_->overrideStart(rerouting_info.rerouting_start_pose);
  }

  Route route;
  if (start_route == end_route) {
    // Succeed with a single-point route
    route.route_cost = 0.0;
    route.start_node = &graph_.at(start_route);
  } else {
    // Populate request data (start & goal id, start & goal pose, if set) for routing
    RouteRequest route_request;
    route_request.start_nodeid = start_route;
    route_request.goal_nodeid = end_route;
    route_request.start_pose = goal_intent_extractor_->getStart();
    route_request.goal_pose = goal->goal;
    route_request.use_poses = goal->use_poses;

    // Compute the route via graph-search, returns a node-edge sequence
    route = route_planner_->findRoute(
      graph_, start_route, end_route, rerouting_info.blocked_ids, route_request);
  }

  return goal_intent_extractor_->pruneStartandGoal(route, goal, rerouting_info);
}

Route RouteServer::findRoute(
  const std::shared_ptr<const TrackPrecomputedRouteGoal> goal,
  ReroutingState & rerouting_info)
{
  // The route is only looked up again without a new goal if an operation requested a reroute
  if (!rerouting_info.first_time) {
    std::string msg = "Rerouting was requested, but precomputed routes are not replanned.";
    for (const unsigned int id : rerouting_info.blocked_ids) {
      msg += " Edge " + std::to_string(id) + " is blocked.";
    }
    throw nav2_core::OperationFailed(msg);
  }
  rerouting_info.first_time = false;

  const auto & nodes = goal->route.nodes;
  const auto & edges = goal->route.edges;
  if (nodes.size() != edges.size() + 1) {
    throw nav2_core::NoValidRouteCouldBeFound(
            "Route must have one more node than edges, but has " + std::to_string(nodes.size()) +
            " nodes and " + std::to_string(edges.size()) + " edges.");
  }

  const auto start = id_to_graph_map_.find(nodes.front().nodeid);
  if (start == id_to_graph_map_.end()) {
    throw nav2_core::NoValidRouteCouldBeFound(
            "Start node " + std::to_string(nodes.front().nodeid) + " is not in the graph.");
  }

  Route route;
  route.route_cost = goal->route.route_cost;
  route.start_node = &graph_.at(start->second);

  NodePtr node = route.start_node;
  for (size_t i = 0; i != edges.size(); i++) {
    const unsigned int edge_id = edges[i].edgeid;
    const unsigned int end_id = nodes[i + 1].nodeid;
    auto edge = std::find_if(
      node->neighbors.begin(), node->neighbors.end(), [&](const DirectionalEdge & neighbor) {
        return neighbor.edgeid == edge_id && neighbor.end->nodeid == end_id;
      });
    if (edge == node->neighbors.end()) {
      throw nav2_core::NoValidRouteCouldBeFound(
              "Edge " + std::to_string(edge_id) + " does not connect node " +
              std::to_string(node->nodeid) + " to node " + std::to_string(end_id) + ".");
    }
    route.edges.push_back(&(*edge));
    node = edge->end;
  }

  // If preempted along an edge which leads into the new route, continue tracking that edge.
  // As when rerouting, it is then not part of the route itself.
  EdgePtr & curr_edge = rerouting_info.curr_edge;
  if (!route.edges.empty() && route.edges.front() == curr_edge) {
    route.start_node = curr_edge->end;
    route.edges.erase(route.edges.begin());
  } else if (curr_edge && curr_edge->end != route.start_node) {
    curr_edge = nullptr;
  }

  if (curr_edge) {
    rerouting_info.closest_pt_on_edge = utils::findClosestPoint(
      route_tracker_->getRobotPose(), curr_edge->start->coords, curr_edge->end->coords);
  }

  return route;
}

template<typename ActionT>
void
RouteServer::processRouteRequest(
  typename nav2::SimpleActionServer<ActionT>::SharedPtr & action_server)
{
  std::shared_lock<std::shared_mutex> graph_lock(graph_mutex_);
  std::unique_lock<std::mutex> tracking_lock(tracking_mutex_, std::defer_lock);
  auto goal = action_server->get_current_goal();
  auto result = std::make_shared<typename ActionT::Result>();
  ReroutingState rerouting_info;
  auto start_time = this->now();

  try {
    if constexpr (!std::is_same<ActionT, ComputeRoute>::value) {
      if (!tracking_lock.try_lock()) {
        throw nav2_core::RouteException("Another action is already tracking a route.");
      }
      route_tracker_->reset();
    }

    while (rclcpp::ok()) {
      if (!isRequestValid<ActionT>(action_server)) {
        return;
      }

      if (action_server->is_preempt_requested()) {
        RCLCPP_INFO(get_logger(), "Computing new preempted route to goal.");
        goal = action_server->accept_pending_goal();
        const EdgePtr curr_edge = rerouting_info.curr_edge;
        rerouting_info.reset();
        if constexpr (std::is_same<ActionT, TrackPrecomputedRoute>::value) {
          rerouting_info.curr_edge = curr_edge;
        }
      }

      // Find the route
      Route route = findRoute(goal, rerouting_info);
      RCLCPP_INFO(
        get_logger(), "Route found with %zu nodes and %zu edges",
        route.edges.size() + 1u, route.edges.size());
      publishRoute(route);
      auto path = path_converter_->densify(route, rerouting_info, route_frame_, this->now());

      if constexpr (!std::is_same<ActionT, ComputeRoute>::value) {
        // blocks until re-route requested or task completion, publishes feedback
        switch (route_tracker_->trackRoute(route, path, rerouting_info, action_server)) {
          case TrackerResult::COMPLETED:
            populateActionResult(result, route, path, this->now() - start_time);
            action_server->succeeded_current(result);
            return;
          case TrackerResult::INTERRUPTED:
            // Reroute, cancel, or preempt requested
            break;
          case TrackerResult::EXITED:
            // rclcpp::ok() is false, so just return
            return;
        }
      } else {
        // Return route if not tracking
        populateActionResult(result, route, path, findPlanningDuration(start_time));
        action_server->succeeded_current(result);
        return;
      }
    }
  } catch (nav2_core::NoValidRouteCouldBeFound & ex) {
    exceptionWarning(goal, ex);
    result->error_code = ActionT::Result::NO_VALID_ROUTE;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  } catch (nav2_core::TimedOut & ex) {
    exceptionWarning(goal, ex);
    result->error_code = ActionT::Result::TIMEOUT;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  } catch (nav2_core::RouteTFError & ex) {
    exceptionWarning(goal, ex);
    result->error_code = ActionT::Result::TF_ERROR;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  } catch (nav2_core::NoValidGraph & ex) {
    exceptionWarning(goal, ex);
    result->error_code = ActionT::Result::NO_VALID_GRAPH;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  } catch (nav2_core::IndeterminantNodesOnGraph & ex) {
    exceptionWarning(goal, ex);
    result->error_code = ActionT::Result::INDETERMINANT_NODES_ON_GRAPH;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  } catch (nav2_core::InvalidEdgeScorerUse & ex) {
    exceptionWarning(goal, ex);
    result->error_code = ActionT::Result::INVALID_EDGE_SCORER_USE;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  } catch (nav2_core::OperationFailed & ex) {
    // A special case since Operation Failed is only in the tracking
    // actions, specifying it to allow otherwise fully shared code
    exceptionWarning(goal, ex);
    result->error_code = ComputeAndTrackRoute::Result::OPERATION_FAILED;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  } catch (nav2_core::RouteException & ex) {
    exceptionWarning(goal, ex);
    result->error_code = ActionT::Result::UNKNOWN;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  } catch (std::exception & ex) {
    exceptionWarning(goal, ex);
    result->error_code = ActionT::Result::UNKNOWN;
    result->error_msg = ex.what();
    action_server->terminate_current(result);
  }
}

void
RouteServer::computeRoute()
{
  RCLCPP_INFO(get_logger(), "Computing route to goal.");
  processRouteRequest<ComputeRoute>(compute_route_server_);
}

void
RouteServer::computeAndTrackRoute()
{
  RCLCPP_INFO(get_logger(), "Computing and tracking route to goal.");
  processRouteRequest<ComputeAndTrackRoute>(compute_and_track_route_server_);
}

void
RouteServer::trackPrecomputedRoute()
{
  RCLCPP_INFO(get_logger(), "Tracking precomputed route.");
  processRouteRequest<TrackPrecomputedRoute>(track_precomputed_route_server_);
}

void RouteServer::setRouteGraph(
  const std::shared_ptr<rmw_request_id_t>/*request_header*/,
  const std::shared_ptr<nav2_msgs::srv::SetRouteGraph::Request> request,
  std::shared_ptr<nav2_msgs::srv::SetRouteGraph::Response> response)
{
  std::unique_lock<std::shared_mutex> graph_lock(graph_mutex_, std::try_to_lock);
  if (!graph_lock.owns_lock()) {
    RCLCPP_WARN(
      get_logger(), "Cannot replace the route graph while a route request is running.");
    response->success = false;
    return;
  }

  RCLCPP_INFO(get_logger(), "Setting new route graph: %s.", request->graph_filepath.c_str());
  try {
    // Keep the active graph until its replacement loads successfully.
    Graph graph;
    GraphToIDMap id_to_graph_map;
    if (graph_loader_->loadGraphFromFile(graph, id_to_graph_map, request->graph_filepath)) {
      graph_ = std::move(graph);
      id_to_graph_map_ = std::move(id_to_graph_map);
      goal_intent_extractor_->setGraph(graph_, &id_to_graph_map_);
      graph_vis_publisher_->publish(utils::toMsg(graph_, route_frame_, this->now()));
      response->success = true;
      return;
    }
  } catch (std::exception & ex) {
  }

  RCLCPP_WARN(
    get_logger(),
    "Failed to set new route graph: %s!", request->graph_filepath.c_str());
  response->success = false;
}

void
RouteServer::publishRoute(const Route & route)
{
  if (route_publisher_->is_activated() && route_publisher_->get_subscription_count() > 0) {
    auto msg = std::make_unique<nav2_msgs::msg::Route>(
      utils::toMsg(route, route_frame_, this->now()));
    route_publisher_->publish(std::move(msg));
  }
}

template<typename GoalT>
void RouteServer::exceptionWarning(
  const std::shared_ptr<const GoalT> goal,
  const std::exception & ex)
{
  RCLCPP_WARN(
    get_logger(),
    "Route server failed on request: Start: [(%0.2f, %0.2f) / %i] Goal: [(%0.2f, %0.2f) / %i]:"
    " \"%s\"", goal->start.pose.position.x, goal->start.pose.position.y, goal->start_id,
    goal->goal.pose.position.x, goal->goal.pose.position.y, goal->goal_id, ex.what());
}

void RouteServer::exceptionWarning(
  const std::shared_ptr<const TrackPrecomputedRouteGoal> goal,
  const std::exception & ex)
{
  RCLCPP_WARN(
    get_logger(), "Route server failed on precomputed route with %zu nodes and %zu edges: \"%s\"",
    goal->route.nodes.size(), goal->route.edges.size(), ex.what());
}

template bool RouteServer::isRequestValid<RouteServer::ComputeRoute>(
  nav2::SimpleActionServer<RouteServer::ComputeRoute>::SharedPtr & action_server);
template bool RouteServer::isRequestValid<RouteServer::ComputeAndTrackRoute>(
  nav2::SimpleActionServer<RouteServer::ComputeAndTrackRoute>::SharedPtr & action_server);
template bool RouteServer::isRequestValid<RouteServer::TrackPrecomputedRoute>(
  nav2::SimpleActionServer<RouteServer::TrackPrecomputedRoute>::SharedPtr & action_server);
template Route RouteServer::findRoute<RouteServer::ComputeRouteGoal>(
  const std::shared_ptr<const RouteServer::ComputeRouteGoal> goal,
  ReroutingState & rerouting_info);
template Route RouteServer::findRoute<RouteServer::ComputeAndTrackRouteGoal>(
  const std::shared_ptr<const RouteServer::ComputeAndTrackRouteGoal> goal,
  ReroutingState & rerouting_info);
template void RouteServer::processRouteRequest<RouteServer::ComputeRoute>(
  nav2::SimpleActionServer<RouteServer::ComputeRoute>::SharedPtr & action_server);
template void RouteServer::processRouteRequest<RouteServer::ComputeAndTrackRoute>(
  nav2::SimpleActionServer<RouteServer::ComputeAndTrackRoute>::SharedPtr & action_server);
template void RouteServer::processRouteRequest<RouteServer::TrackPrecomputedRoute>(
  nav2::SimpleActionServer<RouteServer::TrackPrecomputedRoute>::SharedPtr & action_server);
template void RouteServer::exceptionWarning<RouteServer::ComputeRouteGoal>(
  const std::shared_ptr<const RouteServer::ComputeRouteGoal> goal,
  const std::exception & ex);
template void RouteServer::exceptionWarning<RouteServer::ComputeAndTrackRouteGoal>(
  const std::shared_ptr<const RouteServer::ComputeAndTrackRouteGoal> goal,
  const std::exception & ex);

}  // namespace nav2_route

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(nav2_route::RouteServer)
