/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Robert Bosch LLC.
 *  Copyright (c) 2015-2016, Jiri Horner.
 *  Copyright (c) 2021, Carlos Alvarez, Juan Galvis.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Jiri Horner nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/

#include <explore/explore.h>
#include <explore/costmap_tools.h>

#include <algorithm>
#include <thread>
#include <type_traits>

#include "nav2_costmap_2d/cost_values.hpp"

inline static bool same_point(const geometry_msgs::msg::Point& one,
                              const geometry_msgs::msg::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist < 0.01;
}

namespace
{
template <typename T>
struct dependent_false : std::false_type
{
};

// Support multiple nav2_msgs versions of ComputePathToPose goal message.
template <typename GoalT>
auto set_compute_path_goal_pose_impl(GoalT& goal_msg,
                                     const geometry_msgs::msg::PoseStamped& pose,
                                     int) -> decltype((goal_msg.goal = pose), void())
{
  goal_msg.goal = pose;
}

template <typename GoalT>
auto set_compute_path_goal_pose_impl(GoalT& goal_msg,
                                     const geometry_msgs::msg::PoseStamped& pose,
                                     long) -> decltype((goal_msg.pose = pose), void())
{
  goal_msg.pose = pose;
}

template <typename GoalT>
auto set_compute_path_goal_pose_impl(GoalT&,
                                     const geometry_msgs::msg::PoseStamped&,
                                     ...) -> void
{
  static_assert(dependent_false<GoalT>::value,
                "Unsupported ComputePathToPose goal pose field (expected .goal or .pose)");
}

template <typename GoalT>
void set_compute_path_goal_pose(GoalT& goal_msg,
                                const geometry_msgs::msg::PoseStamped& pose)
{
  set_compute_path_goal_pose_impl(goal_msg, pose, 0);
}

template <typename GoalT>
auto set_compute_path_use_start_impl(GoalT& goal_msg, bool use_start, int)
    -> decltype((goal_msg.use_start = use_start), void())
{
  goal_msg.use_start = use_start;
}

template <typename GoalT>
void set_compute_path_use_start_impl(GoalT&, bool, ...)
{
}

template <typename GoalT>
void set_compute_path_use_start(GoalT& goal_msg, bool use_start)
{
  set_compute_path_use_start_impl(goal_msg, use_start, 0);
}
}  // namespace

namespace explore
{
Explore::Explore()
  : Node("explore_node")
  , logger_(this->get_logger())
  , tf_buffer_(this->get_clock())
  , tf_listener_(tf_buffer_)
  , costmap_client_(*this, &tf_buffer_)
  , prev_distance_(0)
  , last_markers_count_(0)
{
  double timeout;
  double min_frontier_size;
  this->declare_parameter<float>("planner_frequency", 1.0);
  this->declare_parameter<float>("progress_timeout", 30.0);
  this->declare_parameter<bool>("visualize", false);
  this->declare_parameter<float>("potential_scale", 1e-3);
  this->declare_parameter<float>("orientation_scale", 0.0);
  this->declare_parameter<float>("gain_scale", 1.0);
  this->declare_parameter<float>("min_frontier_size", 0.5);
  this->declare_parameter<bool>("return_to_init", false);

  // Optional goal safety filter: pre-check / snap unreachable goals before
  // sending NavigateToPose (useful to avoid narrow traps in exploration).
  this->declare_parameter<bool>("safety_enable", false);
  this->declare_parameter<std::string>("safety_planner_action",
                                       std::string("compute_path_to_pose"));
  this->declare_parameter<std::string>("safety_planner_action_fallback",
                                       std::string("ComputePathToPose"));
  this->declare_parameter<bool>("safety_snap_enable", true);
  this->declare_parameter<double>("safety_snap_step_m", 0.2);
  this->declare_parameter<double>("safety_snap_max_range_m", 3.0);
  this->declare_parameter<bool>("safety_blacklist_on_no_path", true);

  this->get_parameter("planner_frequency", planner_frequency_);
  this->get_parameter("progress_timeout", timeout);
  this->get_parameter("visualize", visualize_);
  this->get_parameter("potential_scale", potential_scale_);
  this->get_parameter("orientation_scale", orientation_scale_);
  this->get_parameter("gain_scale", gain_scale_);
  this->get_parameter("min_frontier_size", min_frontier_size);
  this->get_parameter("return_to_init", return_to_init_);
  this->get_parameter("robot_base_frame", robot_base_frame_);

  this->get_parameter("safety_enable", safety_enable_);
  this->get_parameter("safety_planner_action", safety_planner_action_name_);
  this->get_parameter("safety_planner_action_fallback",
                      safety_planner_action_name_fallback_);
  this->get_parameter("safety_snap_enable", safety_snap_enable_);
  this->get_parameter("safety_snap_step_m", safety_snap_step_m_);
  this->get_parameter("safety_snap_max_range_m", safety_snap_max_range_m_);
  this->get_parameter("safety_blacklist_on_no_path",
                      safety_blacklist_on_no_path_);

  progress_timeout_ = timeout;
  move_base_client_ =
      rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
          this, ACTION_NAME);
  if (safety_enable_) {
    planner_client_ =
        rclcpp_action::create_client<nav2_msgs::action::ComputePathToPose>(
            this, safety_planner_action_name_);
  }

  search_ = frontier_exploration::FrontierSearch(costmap_client_.getCostmap(),
                                                 potential_scale_, gain_scale_,
                                                 min_frontier_size, logger_);

  if (visualize_) {
    marker_array_publisher_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("explore/"
                                                                     "frontier"
                                                                     "s",
                                                                     10);
  }

  // Subscription to resume or stop exploration
  resume_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
      "explore/resume", 10,
      std::bind(&Explore::resumeCallback, this, std::placeholders::_1));

  RCLCPP_INFO(logger_, "Waiting to connect to move_base nav2 server");
  move_base_client_->wait_for_action_server();
  RCLCPP_INFO(logger_, "Connected to move_base nav2 server");

  if (return_to_init_) {
    RCLCPP_INFO(logger_, "Getting initial pose of the robot");
    geometry_msgs::msg::TransformStamped transformStamped;
    std::string map_frame = costmap_client_.getGlobalFrameID();
    try {
      transformStamped = tf_buffer_.lookupTransform(
          map_frame, robot_base_frame_, tf2::TimePointZero);
      initial_pose_.position.x = transformStamped.transform.translation.x;
      initial_pose_.position.y = transformStamped.transform.translation.y;
      initial_pose_.orientation = transformStamped.transform.rotation;
    } catch (tf2::TransformException& ex) {
      RCLCPP_ERROR(logger_, "Couldn't find transform from %s to %s: %s",
                   map_frame.c_str(), robot_base_frame_.c_str(), ex.what());
      return_to_init_ = false;
    }
  }

  exploring_timer_ = this->create_wall_timer(
      std::chrono::milliseconds((uint16_t)(1000.0 / planner_frequency_)),
      [this]() { makePlan(); });
  // Start exploration right away
  makePlan();
}

Explore::~Explore()
{
  stop();
}

void Explore::resumeCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) {
    resume();
  } else {
    stop();
  }
}

void Explore::visualizeFrontiers(
    const std::vector<frontier_exploration::Frontier>& frontiers)
{
  std_msgs::msg::ColorRGBA blue;
  blue.r = 0;
  blue.g = 0;
  blue.b = 1.0;
  blue.a = 1.0;
  std_msgs::msg::ColorRGBA red;
  red.r = 1.0;
  red.g = 0;
  red.b = 0;
  red.a = 1.0;
  std_msgs::msg::ColorRGBA green;
  green.r = 0;
  green.g = 1.0;
  green.b = 0;
  green.a = 1.0;

  RCLCPP_DEBUG(logger_, "visualising %lu frontiers", frontiers.size());
  visualization_msgs::msg::MarkerArray markers_msg;
  std::vector<visualization_msgs::msg::Marker>& markers = markers_msg.markers;
  visualization_msgs::msg::Marker m;

  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = this->now();
  m.ns = "frontiers";
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.color.r = 0;
  m.color.g = 0;
  m.color.b = 255;
  m.color.a = 255;
  // lives forever
#ifdef ELOQUENT
  m.lifetime = rclcpp::Duration(0);  // deprecated in galactic warning
#elif DASHING
  m.lifetime = rclcpp::Duration(0);  // deprecated in galactic warning
#else
  m.lifetime = rclcpp::Duration::from_seconds(0);  // foxy onwards
#endif
  // m.lifetime = rclcpp::Duration::from_nanoseconds(0); // suggested in
  // galactic
  m.frame_locked = true;

  // weighted frontiers are always sorted
  double min_cost = frontiers.empty() ? 0. : frontiers.front().cost;

  m.action = visualization_msgs::msg::Marker::ADD;
  size_t id = 0;
  for (auto& frontier : frontiers) {
    m.type = visualization_msgs::msg::Marker::POINTS;
    m.id = int(id);
    // m.pose.position = {}; // compile warning
    m.scale.x = 0.1;
    m.scale.y = 0.1;
    m.scale.z = 0.1;
    m.points = frontier.points;
    if (goalOnBlacklist(frontier.centroid)) {
      m.color = red;
    } else {
      m.color = blue;
    }
    markers.push_back(m);
    ++id;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.id = int(id);
    m.pose.position = frontier.initial;
    // scale frontier according to its cost (costier frontiers will be smaller)
    double scale = std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.points = {};
    m.color = green;
    markers.push_back(m);
    ++id;
  }
  size_t current_markers_count = markers.size();

  // delete previous markers, which are now unused
  m.action = visualization_msgs::msg::Marker::DELETE;
  for (; id < last_markers_count_; ++id) {
    m.id = int(id);
    markers.push_back(m);
  }

  last_markers_count_ = current_markers_count;
  marker_array_publisher_->publish(markers_msg);
}

void Explore::makePlan()
{
  if (stopped_ || safety_request_in_flight_) {
    return;
  }

  // find frontiers
  auto pose = costmap_client_.getRobotPose();
  // get frontiers sorted according to cost
  auto frontiers = search_.searchFrom(pose.position);
  RCLCPP_DEBUG(logger_, "found %lu frontiers", frontiers.size());
  for (size_t i = 0; i < frontiers.size(); ++i) {
    RCLCPP_DEBUG(logger_, "frontier %zd cost: %f", i, frontiers[i].cost);
  }

  if (frontiers.empty()) {
    RCLCPP_WARN(logger_, "No frontiers found, stopping.");
    stop(true);
    return;
  }

  // publish frontiers as visualization markers
  if (visualize_) {
    visualizeFrontiers(frontiers);
  }

  // find non blacklisted frontier
  auto frontier =
      std::find_if_not(frontiers.begin(), frontiers.end(),
                       [this](const frontier_exploration::Frontier& f) {
                         return goalOnBlacklist(f.centroid);
                       });
  if (frontier == frontiers.end()) {
    RCLCPP_WARN(logger_, "All frontiers traversed/tried out, stopping.");
    stop(true);
    return;
  }
  geometry_msgs::msg::Point target_position = frontier->centroid;

  // time out if we are not making any progress
  bool same_goal = same_point(prev_goal_, target_position);

  prev_goal_ = target_position;
  if (!same_goal || prev_distance_ > frontier->min_distance) {
    // we have different goal or we made some progress
    last_progress_ = this->now();
    prev_distance_ = frontier->min_distance;
  }
  // black list if we've made no progress for a long time
  if ((this->now() - last_progress_ >
      tf2::durationFromSec(progress_timeout_)) && !resuming_) {
    frontier_blacklist_.push_back(target_position);
    RCLCPP_DEBUG(logger_, "Adding current goal to black list");
    makePlan();
    return;
  }

  // ensure only first call of makePlan was set resuming to true
  if (resuming_) {
    resuming_ = false;
  }

  // we don't need to do anything if we still pursuing the same goal
  if (same_goal) {
    return;
  }

  if (safety_enable_) {
    startSafetyPipeline(target_position);
    return;
  }

  sendNavigationGoal(target_position, target_position);
}

void Explore::returnToInitialPose()
{
  RCLCPP_INFO(logger_, "Returning to initial pose.");
  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = initial_pose_.position;
  goal.pose.pose.orientation = initial_pose_.orientation;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  auto send_goal_options =
      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
  move_base_client_->async_send_goal(goal, send_goal_options);
}

bool Explore::goalOnBlacklist(const geometry_msgs::msg::Point& goal)
{
  constexpr static size_t tolerace = 5;
  nav2_costmap_2d::Costmap2D* costmap2d = costmap_client_.getCostmap();

  // check if a goal is on the blacklist for goals that we're pursuing
  for (auto& frontier_goal : frontier_blacklist_) {
    double x_diff = fabs(goal.x - frontier_goal.x);
    double y_diff = fabs(goal.y - frontier_goal.y);

    if (x_diff < tolerace * costmap2d->getResolution() &&
        y_diff < tolerace * costmap2d->getResolution())
      return true;
  }
  return false;
}

void Explore::reachedGoal(const NavigationGoalHandle::WrappedResult& result,
                          const geometry_msgs::msg::Point& frontier_goal)
{
  if (stopped_) {
    return;
  }

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_DEBUG(logger_, "Goal was successful");
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_DEBUG(logger_, "Goal was aborted");
      frontier_blacklist_.push_back(frontier_goal);
      RCLCPP_DEBUG(logger_, "Adding current goal to black list");
      blacklist_frontier_on_success_pending_ = false;
      // Replan immediately: avoids waiting for the timer when Nav2 refuses a
      // goal (no path, stuck, etc).
      makePlan();
      return;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_DEBUG(logger_, "Goal was canceled");
      blacklist_frontier_on_success_pending_ = false;
      // If goal canceled might be because exploration stopped from topic. Don't make new plan.
      return;
    default:
      RCLCPP_WARN(logger_, "Unknown result code from move base nav2");
      break;
  }

  if (blacklist_frontier_on_success_pending_ &&
      same_point(frontier_goal, pending_blacklist_goal_)) {
    frontier_blacklist_.push_back(frontier_goal);
    RCLCPP_INFO(logger_, "Safety: blacklisting snapped frontier goal");
  }
  blacklist_frontier_on_success_pending_ = false;

  // find new goal immediately regardless of planning frequency.
  // execute via timer to prevent dead lock in move_base_client (this is
  // callback for sendGoal, which is called in makePlan). the timer must live
  // until callback is executed.
  // oneshot_ = relative_nh_.createTimer(
  //     ros::Duration(0, 0), [this](const ros::TimerEvent&) { makePlan(); },
  //     true);

  // Because of the 1-thread-executor nature of ros2 I think timer is not
  // needed.
  makePlan();
}

void Explore::start()
{
  RCLCPP_INFO(logger_, "Exploration started.");
}

void Explore::stop(bool finished_exploring)
{
  RCLCPP_INFO(logger_, "Exploration stopped.");
  stopped_ = true;
  safety_request_in_flight_ = false;
  safety_candidate_goals_.clear();
  blacklist_frontier_on_success_pending_ = false;
  move_base_client_->async_cancel_all_goals();
  exploring_timer_->cancel();

  if (return_to_init_ && finished_exploring) {
    returnToInitialPose();
  }
}

void Explore::resume()
{
  resuming_ = true;
  stopped_ = false;
  RCLCPP_INFO(logger_, "Exploration resuming.");
  // Reactivate the timer
  exploring_timer_->reset();
  // Resume immediately
  makePlan();
}

void Explore::sendNavigationGoal(const geometry_msgs::msg::Point& nav_goal,
                                 const geometry_msgs::msg::Point& frontier_goal)
{
  if (stopped_) {
    return;
  }

  RCLCPP_DEBUG(logger_, "Sending goal to move base nav2");

  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = nav_goal;
  goal.pose.pose.orientation.w = 1.;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  auto send_goal_options =
      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
  send_goal_options.result_callback =
      [this, frontier_goal](const NavigationGoalHandle::WrappedResult& result) {
        reachedGoal(result, frontier_goal);
      };
  move_base_client_->async_send_goal(goal, send_goal_options);
}

void Explore::startSafetyPipeline(const geometry_msgs::msg::Point& frontier_goal)
{
  if (!planner_client_) {
    // Safety enabled but planner client not constructed (should be rare).
    sendNavigationGoal(frontier_goal, frontier_goal);
    return;
  }

  // Try alternate action name for compatibility with different Nav2 versions.
  if (!planner_client_->wait_for_action_server(std::chrono::milliseconds(0)) &&
      !safety_planner_action_name_fallback_.empty() &&
      safety_planner_action_name_fallback_ != safety_planner_action_name_) {
    auto fallback =
        rclcpp_action::create_client<nav2_msgs::action::ComputePathToPose>(
            this, safety_planner_action_name_fallback_);
    if (fallback->wait_for_action_server(std::chrono::milliseconds(0))) {
      planner_client_ = fallback;
      RCLCPP_WARN(logger_,
                  "Safety: using fallback planner action name: %s",
                  safety_planner_action_name_fallback_.c_str());
    }
  }

  if (!planner_client_->wait_for_action_server(std::chrono::milliseconds(0))) {
    RCLCPP_WARN_THROTTLE(logger_, *this->get_clock(), 3000,
                         "Safety enabled but planner action server not ready, "
                         "skipping pre-check");
    sendNavigationGoal(frontier_goal, frontier_goal);
    return;
  }

  safety_request_in_flight_ = true;
  safety_frontier_goal_ = frontier_goal;
  safety_candidate_goals_.clear();
  safety_candidate_index_ = 0;
  blacklist_frontier_on_success_pending_ = false;

  std::vector<geometry_msgs::msg::Point> raw_candidates;
  raw_candidates.push_back(frontier_goal);

  if (safety_snap_enable_) {
    auto robot_pose = costmap_client_.getRobotPose();
    double dx = robot_pose.position.x - frontier_goal.x;
    double dy = robot_pose.position.y - frontier_goal.y;
    double norm = hypot(dx, dy);
    if (norm < 1e-6) {
      dx = 1.0;
      dy = 0.0;
      norm = 1.0;
    }
    dx /= norm;
    dy /= norm;

    for (double r = safety_snap_step_m_; r <= safety_snap_max_range_m_;
         r += safety_snap_step_m_) {
      geometry_msgs::msg::Point p;
      p.x = frontier_goal.x + dx * r;
      p.y = frontier_goal.y + dy * r;
      raw_candidates.push_back(p);
    }
  }

  nav2_costmap_2d::Costmap2D* costmap2d = costmap_client_.getCostmap();
  const double dedup_dist =
      std::max(costmap2d->getResolution(), 0.05);  // meters

  {
    // Lock during nearest-free projection (uses costmap raw data).
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(
        *(costmap2d->getMutex()));

    for (const auto& raw : raw_candidates) {
      unsigned int mx = 0, my = 0;
      if (!costmap2d->worldToMap(raw.x, raw.y, mx, my)) {
        continue;
      }

      unsigned int start = costmap2d->getIndex(mx, my);
      unsigned int clear = 0;
      if (!frontier_exploration::nearestCell(
              clear, start, nav2_costmap_2d::FREE_SPACE, *costmap2d)) {
        continue;
      }

      unsigned int cx = 0, cy = 0;
      costmap2d->indexToCells(clear, cx, cy);
      double wx = 0.0, wy = 0.0;
      costmap2d->mapToWorld(cx, cy, wx, wy);

      geometry_msgs::msg::Point candidate;
      candidate.x = wx;
      candidate.y = wy;

      bool dup = false;
      for (const auto& existing : safety_candidate_goals_) {
        if (hypot(candidate.x - existing.x, candidate.y - existing.y) <
            dedup_dist) {
          dup = true;
          break;
        }
      }
      if (!dup) {
        safety_candidate_goals_.push_back(candidate);
      }
    }
  }

  if (safety_candidate_goals_.empty()) {
    safety_request_in_flight_ = false;
    if (safety_blacklist_on_no_path_) {
      frontier_blacklist_.push_back(frontier_goal);
    }
    makePlan();
    return;
  }

  requestComputePathForCurrentCandidate();
}

void Explore::requestComputePathForCurrentCandidate()
{
  if (!safety_request_in_flight_ || safety_candidate_goals_.empty() ||
      safety_candidate_index_ >= safety_candidate_goals_.size()) {
    safety_request_in_flight_ = false;
    return;
  }

  const auto candidate_goal = safety_candidate_goals_[safety_candidate_index_];

  auto goal_msg = nav2_msgs::action::ComputePathToPose::Goal();
  geometry_msgs::msg::PoseStamped goal_pose;
  goal_pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal_pose.header.stamp = this->now();
  goal_pose.pose.position = candidate_goal;
  goal_pose.pose.orientation.w = 1.;

  set_compute_path_goal_pose(goal_msg, goal_pose);
  set_compute_path_use_start(goal_msg, false);

  auto options =
      rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SendGoalOptions();
  options.result_callback =
      [this,
       candidate_goal](const PlannerGoalHandle::WrappedResult& result) {
        onComputePathResult(result, candidate_goal);
      };
  planner_client_->async_send_goal(goal_msg, options);
}

void Explore::onComputePathResult(const PlannerGoalHandle::WrappedResult& result,
                                 const geometry_msgs::msg::Point& candidate_goal)
{
  if (stopped_) {
    safety_request_in_flight_ = false;
    return;
  }

  const bool ok = (result.code == rclcpp_action::ResultCode::SUCCEEDED) &&
                  result.result && !result.result->path.poses.empty();

  if (ok) {
    const bool used_fallback = safety_candidate_index_ > 0;
    if (used_fallback) {
      blacklist_frontier_on_success_pending_ = true;
      pending_blacklist_goal_ = safety_frontier_goal_;
      RCLCPP_INFO(logger_,
                  "Safety: snapped goal (no-path for original). "
                  "Will blacklist original frontier on success.");
    }

    safety_request_in_flight_ = false;
    sendNavigationGoal(candidate_goal, safety_frontier_goal_);
    return;
  }

  ++safety_candidate_index_;
  if (safety_candidate_index_ < safety_candidate_goals_.size()) {
    requestComputePathForCurrentCandidate();
    return;
  }

  safety_request_in_flight_ = false;
  if (safety_blacklist_on_no_path_) {
    frontier_blacklist_.push_back(safety_frontier_goal_);
    RCLCPP_INFO(logger_, "Safety: blacklisting unreachable frontier goal");
  }
  makePlan();
}

}  // namespace explore

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // ROS1 code
  /*
  if (ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME,
                                     ros::console::levels::Debug)) {
    ros::console::notifyLoggerLevelsChanged();
  } */
  rclcpp::spin(
      std::make_shared<explore::Explore>());  // std::move(std::make_unique)?
  rclcpp::shutdown();
  return 0;
}
