// Copyright (c) 2025 Open Navigation LLC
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
// limitations under the License.

#ifndef NAV2_ROUTE__ROUTE_SERVER_HPP_
#define NAV2_ROUTE__ROUTE_SERVER_HPP_

#include <chrono>
#include <string>
#include <memory>
#include <vector>
#include <unordered_map>
#include <mutex>
#include <shared_mutex>

#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_ros_common/transform_manager.hpp"
#include "nav2_ros_common/simple_action_server.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_ros_common/service_server.hpp"
#include "nav2_msgs/action/compute_route.hpp"
#include "nav2_msgs/action/compute_and_track_route.hpp"
#include "nav2_msgs/action/track_precomputed_route.hpp"
#include "nav2_msgs/msg/route.hpp"
#include "nav2_msgs/msg/route_node.hpp"
#include "nav2_msgs/srv/set_route_graph.hpp"
#include "nav2_core/route_exceptions.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "nav2_route/types.hpp"
#include "nav2_route/utils.hpp"
#include "nav2_route/graph_loader.hpp"
#include "nav2_route/route_planner.hpp"
#include "nav2_route/path_converter.hpp"
#include "nav2_route/route_tracker.hpp"
#include "nav2_route/goal_intent_extractor.hpp"

namespace nav2_route
{
/**
 * @class nav2_route::RouteServer
 * @brief An action server implements a Navigation Route-Graph planner
 * to compliment free-space planning in the Planner Server
 */
class RouteServer : public nav2::LifecycleNode
{
public:
  using ComputeRoute = nav2_msgs::action::ComputeRoute;
  using ComputeRouteGoal = ComputeRoute::Goal;
  using ComputeRouteResult = ComputeRoute::Result;
  using ComputeRouteServer = nav2::SimpleActionServer<ComputeRoute>;

  using ComputeAndTrackRoute = nav2_msgs::action::ComputeAndTrackRoute;
  using ComputeAndTrackRouteGoal = ComputeAndTrackRoute::Goal;
  using ComputeAndTrackRouteFeedback = ComputeAndTrackRoute::Feedback;
  using ComputeAndTrackRouteResult = ComputeAndTrackRoute::Result;
  using ComputeAndTrackRouteServer = nav2::SimpleActionServer<ComputeAndTrackRoute>;

  using TrackPrecomputedRoute = nav2_msgs::action::TrackPrecomputedRoute;
  using TrackPrecomputedRouteGoal = TrackPrecomputedRoute::Goal;
  using TrackPrecomputedRouteFeedback = TrackPrecomputedRoute::Feedback;
  using TrackPrecomputedRouteResult = TrackPrecomputedRoute::Result;
  using TrackPrecomputedRouteServer = nav2::SimpleActionServer<TrackPrecomputedRoute>;

  /**
   * @brief A constructor for nav2_route::RouteServer
   * @param options Additional options to control creation of the node.
   */
  explicit RouteServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  /**
   * @brief A destructor for nav2_route::RouteServer
   */
  ~RouteServer() = default;

protected:
  /**
   * @brief Configure member variables and initializes planner
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Activate member variables
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Deactivate member variables
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Reset member variables
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Called when in shutdown state
   * @param state Reference to LifeCycle node state
   * @return SUCCESS or FAILURE
   */
  nav2::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  /**
   * @brief Main route action server callbacks for computing and tracking a route
   */
  void computeRoute();
  void computeAndTrackRoute();
  void trackPrecomputedRoute();

  /**
   * @brief Compute a route to the goal, incorporating rerouting information.
   *
   * This method combines finding the starting and ending nodes with the route
   * planner to determine the relevant node locations and compute the route.
   * The provided ReroutingState can specify:
   *   - an updated starting node ID when tracking a previous route,
   *   - an overridden starting pose for rerouting,
   *   - optional constraints such as blocked elements to avoid (if provided).
   *
   * This allows progress to continue smoothly when re-planning or recovering
   * from partial execution of a previous route.
   *
   * @param goal The request goal information.
   * @param rerouting_info State describing updated start and rerouting context.
   * @return A route from the selected start node to the goal.
   */
  template<typename GoalT>
  Route findRoute(
    const std::shared_ptr<const GoalT> goal,
    ReroutingState & rerouting_info);

  /**
   * @brief Look up a precomputed route in the graph, rather than planning one
   * @param goal The request goal information.
   * @param rerouting_info Contains the edge being tracked when preempted, to continue along
   * it if it leads into the new route. Throws if rerouting, since these are not replanned.
   * @return The requested route
   */
  Route findRoute(
    const std::shared_ptr<const TrackPrecomputedRouteGoal> goal,
    ReroutingState & rerouting_info);

  /**
   * @brief Main processing called by all action server callbacks to centralize
   * the great deal of shared code between them
   */
  template<typename ActionT>
  void processRouteRequest(
    typename nav2::SimpleActionServer<ActionT>::SharedPtr & action_server);

  /**
   * @brief Find the planning duration of the request and log warnings
   * @param start_time Start of planning time
   * @return Duration of planning time
   */
  rclcpp::Duration findPlanningDuration(const rclcpp::Time & start_time);

  /**
   * @brief Find the routing request is valid (action server OK and not cancelled)
   * @param action_server Actions server to check
   * @return if the request is valid
   */
  template<typename ActionT>
  bool isRequestValid(typename nav2::SimpleActionServer<ActionT>::SharedPtr & action_server);

  /**
   * @brief Populate result for compute route action
   * @param result Result to populate
   * @param route Route to use to populate result
   * @param path Path to use to populate result
   * @param planning_duration Time to create a valid route
   */
  void populateActionResult(
    std::shared_ptr<ComputeRoute::Result> result,
    const Route & route,
    const nav_msgs::msg::Path & path,
    const rclcpp::Duration & planning_duration);

  /**
   * @brief Populate result for compute and track route action
   * @param result Result to populate
   * @param route Route to use to populate result
   * @param path Path to use to populate result
   * @param planning_duration Time to create a valid route
   */
  void populateActionResult(
    std::shared_ptr<ComputeAndTrackRoute::Result>/*result*/,
    const Route & /*route*/,
    const nav_msgs::msg::Path & /*path*/,
    const rclcpp::Duration & /*planning_duration*/);

  /**
   * @brief Populate result for track precomputed route action
   * @param result Result to populate
   * @param route Route to use to populate result
   * @param path Path to use to populate result
   * @param execution_duration Time to track the route
   */
  void populateActionResult(
    std::shared_ptr<TrackPrecomputedRoute::Result> result,
    const Route & route,
    const nav_msgs::msg::Path & path,
    const rclcpp::Duration & execution_duration);

  /**
   * @brief The service callback to set a new route graph
   * @param request_header to the service
   * @param request to the service
   * @param response from the service
   */
  void setRouteGraph(
    const std::shared_ptr<rmw_request_id_t>/*request_header*/,
    const std::shared_ptr<nav2_msgs::srv::SetRouteGraph::Request> request,
    std::shared_ptr<nav2_msgs::srv::SetRouteGraph::Response> response);

  /**
   * @brief Publish the route msg
   * @param route to create message from and publish
   */
  void publishRoute(const Route & route);

  /**
   * @brief Log exception warnings, templated by action message type
   * @param goal Goal that failed
   * @param exception Exception message
   */
  template<typename GoalT>
  void exceptionWarning(const std::shared_ptr<const GoalT> goal, const std::exception & ex);

  /**
   * @brief Log exception warnings for precomputed routes
   * @param goal Goal that failed
   * @param exception Exception message
   */
  void exceptionWarning(
    const std::shared_ptr<const TrackPrecomputedRouteGoal> goal, const std::exception & ex);

  typename ComputeRouteServer::SharedPtr compute_route_server_;
  typename ComputeAndTrackRouteServer::SharedPtr compute_and_track_route_server_;
  typename TrackPrecomputedRouteServer::SharedPtr track_precomputed_route_server_;

  // TF
  nav2::TransformManager::SharedPtr transform_manager_;

  // Publish the route graph for visualization
  nav2::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
    graph_vis_publisher_;

  // Route publisher
  nav2::Publisher<nav2_msgs::msg::Route>::SharedPtr route_publisher_;

  // Set or modify graph
  nav2::ServiceServer<nav2_msgs::srv::SetRouteGraph>::SharedPtr set_graph_service_;

  // Internal tools
  std::shared_ptr<GraphLoader> graph_loader_;
  std::shared_ptr<RoutePlanner> route_planner_;
  std::shared_ptr<RouteTracker> route_tracker_;
  std::shared_ptr<PathConverter> path_converter_;
  std::shared_ptr<GoalIntentExtractor> goal_intent_extractor_;

  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_subscriber_;

  // State Data
  std::shared_mutex graph_mutex_;
  std::mutex tracking_mutex_;  // The tracking actions share the route tracker
  Graph graph_;
  GraphToIDMap id_to_graph_map_;
  std::string route_frame_, base_frame_;
  double max_planning_time_;
};

}  // namespace nav2_route

#endif  // NAV2_ROUTE__ROUTE_SERVER_HPP_
