#include "iroc_fleet_manager/fleet_manager.hpp"

/* Implementation-only includes */
#include <mrs_lib/mutex.h>
#include <mrs_lib/param_loader.h>
#include <mrs_msgs/srv/string.hpp>
#include <mrs_robot_diagnostics/enums/robot_type.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <iroc_common/call_service.h>

#include <algorithm>
#include <chrono>
#include <numeric>
#include <set>
#include <tuple>

namespace iroc_fleet_manager
{

PlannerParams::PlannerParams(const std::string &address, const std::string &name_space) {

  this->address    = address;
  this->name_space = name_space;
}

IROCFleetManager::IROCFleetManager(rclcpp::NodeOptions options)
    : mrs_lib::Node("IROCFleetManager", options) {

  node_  = this_node_ptr();
  clock_ = node_->get_clock();

  cbkgrp_subs_   = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_ss_     = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_sc_     = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_timers_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_action_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  initialize();
}

void IROCFleetManager::initialize() {

  // --------------------------------------------------------------
  // |         common handler for fleet manager and planners      |
  // --------------------------------------------------------------

  common_handlers_ = std::make_shared<iroc_fleet_manager::CommonHandlers_t>();

  mrs_lib::ParamLoader param_loader(node_, "IROCFleetManager");

  std::string custom_config_path;
  param_loader.loadParam("custom_config", custom_config_path);

  // Custom config loaded first to have the priority, if not given it loads from
  // the default config file
  if (custom_config_path != "") {
    param_loader.addYamlFile(custom_config_path);
  }

  std::string network_config_path;
  param_loader.loadParam("network_config", network_config_path);

  if (network_config_path != "") {
    param_loader.addYamlFile(network_config_path);
  }

  // Default config file
  param_loader.addYamlFileFromParam("config");

  const auto robot_names = param_loader.loadParam2<std::vector<std::string>>("network/robot_names");

  // param_loader.setPrefix("fleet_manager/");
  const auto main_timer_rate     = param_loader.loadParam2<double>("fleet_manager/main_timer_rate");
  const auto feedback_timer_rate = param_loader.loadParam2<double>("fleet_manager/feedback_timer_rate");
  const auto no_message_timeout  = param_loader.loadParam2<rclcpp::Duration>("fleet_manager/no_message_timeout");

  if (!param_loader.loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "Could not load all parameters!");
    rclcpp::shutdown();
    exit(1);
  }

  // | ----------------------- subscribers ---------------------- |

  mrs_lib::SubscriberHandlerOptions shopts;
  shopts.node               = node_;
  shopts.node_name          = "IROCFleetManager";
  shopts.no_message_timeout = no_message_timeout;
  shopts.threadsafe         = true;
  shopts.autostart          = true;

  // populate the robot handlers vector
  {
    std::scoped_lock lck(robot_handlers_.mtx);

    robot_handlers_.handlers.reserve(robot_names.size());
    for (const auto &robot_name : robot_names) {
      robot_diagnostics_topics_t robot_topics;
      robot_topics.robot_name = robot_name;

      const std::string general_robot_info_topic_name = "/" + robot_name + "/general_robot_info_in";

      robot_topics.sh_general_robot_info = mrs_lib::SubscriberHandler<mrs_msgs::msg::GeneralRobotInfo>(shopts, general_robot_info_topic_name);

      const std::string state_estimation_info_topic_name = "/" + robot_name + "/state_estimation_info_in";
      robot_topics.sh_state_estimation_info = mrs_lib::SubscriberHandler<mrs_msgs::msg::StateEstimationInfo>(shopts, state_estimation_info_topic_name);

      const std::string control_info_topic_name = "/" + robot_name + "/control_info_in";
      robot_topics.sh_control_info              = mrs_lib::SubscriberHandler<mrs_msgs::msg::ControlInfo>(shopts, control_info_topic_name);

      const std::string collision_avoidance_info_topic_name = "/" + robot_name + "/collision_avoidance_info_in";
      robot_topics.sh_collision_avoidance_info = mrs_lib::SubscriberHandler<mrs_msgs::msg::CollisionAvoidanceInfo>(shopts, collision_avoidance_info_topic_name);

      const std::string uav_info_topic_name = "/" + robot_name + "/uav_info_in";
      robot_topics.sh_uav_info              = mrs_lib::SubscriberHandler<mrs_msgs::msg::UavInfo>(shopts, uav_info_topic_name);

      const std::string system_health_info_topic_name = "/" + robot_name + "/system_health_info_in";
      robot_topics.sh_system_health_info              = mrs_lib::SubscriberHandler<mrs_msgs::msg::SystemHealthInfo>(shopts, system_health_info_topic_name);

      const std::string safety_area_info_topic_name = "/" + robot_name + "/safety_area_info_in";
      robot_topics.sh_safety_area_info = mrs_lib::SubscriberHandler<mrs_msgs::msg::SafetyAreaManagerDiagnostics>(shopts, safety_area_info_topic_name);

      // move is necessary because copy construction of the subscribe handlers
      // is deleted due to mutexes
      robot_handlers_.handlers.emplace_back(std::move(robot_topics));
    }
  }

  // --------------------------------------------------------------
  // |                      load the plugins                      |
  // --------------------------------------------------------------

  param_loader.setPrefix("fleet_manager/planners/");
  param_loader.loadParam("planner_names", _planner_names_);

  planner_loader_ =
      std::make_unique<pluginlib::ClassLoader<iroc_fleet_manager::planners::Planner>>("iroc_fleet_manager", "iroc_fleet_manager::planners::Planner");

  // for each plugin in the list
  for (int i = 0; i < int(_planner_names_.size()); i++) {
    std::string planner_name = _planner_names_[i];

    // load the plugin parameters
    std::string address;
    std::string name_space;

    param_loader.loadParam(planner_name + "/address", address);
    param_loader.loadParam(planner_name + "/name_space", name_space);

    PlannerParams new_planner(address, name_space);
    planners_.insert(std::pair<std::string, PlannerParams>(planner_name, new_planner));

    try {
      RCLCPP_INFO(node_->get_logger(), "loading the planner '%s'", new_planner.address.c_str());
      planner_list_.push_back(planner_loader_->createSharedInstance(new_planner.address.c_str()));
    }
    catch (pluginlib::CreateClassException &ex1) {
      RCLCPP_ERROR(node_->get_logger(), "CreateClassException for the planner '%s'", new_planner.address.c_str());
      rclcpp::shutdown();
      exit(1);
    }
    catch (pluginlib::PluginlibException &ex) {
      RCLCPP_ERROR(node_->get_logger(), "PluginlibException for the planner '%s'", new_planner.address.c_str());
      RCLCPP_ERROR(node_->get_logger(), "Error: %s", ex.what());
      rclcpp::shutdown();
      exit(1);
    }
  }

  RCLCPP_INFO(node_->get_logger(), "planners were loaded");
  {
    std::scoped_lock lck(robot_handlers_.mtx);

    for (int i = 0; i < int(planner_list_.size()); i++) {
      try {
        std::map<std::string, PlannerParams>::iterator it;
        it = planners_.find(_planner_names_[i]);

        RCLCPP_INFO(node_->get_logger(), "initializing the planner '%s'", it->second.address.c_str());
        planner_list_[i]->initialize(node_, _planner_names_[i], it->second.name_space, common_handlers_);
      }
      catch (std::runtime_error &ex) {
        RCLCPP_ERROR(node_->get_logger(), "Runtime error for the planner '%s'", ex.what());
      }
    }
  }

  RCLCPP_INFO(node_->get_logger(), "IROCFleetManager: --------------------");

  // | ------------------------- timers ------------------------- |
  mrs_lib::TimerHandlerOptions timer_opts_start;

  timer_opts_start.node           = node_;
  timer_opts_start.autostart      = true;
  timer_opts_start.callback_group = cbkgrp_timers_;

  {
    timer_main_ = std::make_shared<TimerType>(timer_opts_start, rclcpp::Rate(main_timer_rate, clock_), [this]() { this->timerMain(); });
  }

  {
    timer_update_common_handlers_ =
        std::make_shared<TimerType>(timer_opts_start, rclcpp::Rate(main_timer_rate, clock_), [this]() { this->timerUpdateCommonHandlers(); });
  }

  {
    timer_feedback_ = std::make_shared<TimerType>(timer_opts_start, rclcpp::Rate(feedback_timer_rate, clock_), [this]() { this->timerFeedback(); });
  }

  // | --------------------- service servers -------------------- |

  ss_change_fleet_mission_state_ = mrs_lib::ServiceServerHandler<iroc_fleet_manager::srv::ChangeFleetMissionStateSrv>(
      node_, "~/change_fleet_mission_state_svc_out",
      [this](std::shared_ptr<iroc_fleet_manager::srv::ChangeFleetMissionStateSrv::Request>  request,
             std::shared_ptr<iroc_fleet_manager::srv::ChangeFleetMissionStateSrv::Response> response) { changeFleetMissionStateCallback(request, response); },
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  ss_change_robot_mission_state_ = mrs_lib::ServiceServerHandler<iroc_fleet_manager::srv::ChangeRobotMissionStateSrv>(
      node_, "~/change_robot_mission_state_svc_out",
      [this](std::shared_ptr<iroc_fleet_manager::srv::ChangeRobotMissionStateSrv::Request>  request,
             std::shared_ptr<iroc_fleet_manager::srv::ChangeRobotMissionStateSrv::Response> response) { changeRobotMissionStateCallback(request, response); },
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  ss_get_world_origin_ = mrs_lib::ServiceServerHandler<iroc_fleet_manager::srv::GetWorldOriginSrv>(
      node_, "~/get_world_origin_svc_out",
      [this](std::shared_ptr<iroc_fleet_manager::srv::GetWorldOriginSrv::Request>  request,
             std::shared_ptr<iroc_fleet_manager::srv::GetWorldOriginSrv::Response> response) { getWorldOriginCallback(request, response); },
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  ss_get_safety_border_ = mrs_lib::ServiceServerHandler<iroc_fleet_manager::srv::GetSafetyBorderSrv>(
      node_, "~/get_safety_border_svc_out",
      [this](std::shared_ptr<iroc_fleet_manager::srv::GetSafetyBorderSrv::Request>  request,
             std::shared_ptr<iroc_fleet_manager::srv::GetSafetyBorderSrv::Response> response) { getSafetyBorderCallback(request, response); },
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  ss_get_obstacles_ = mrs_lib::ServiceServerHandler<iroc_fleet_manager::srv::GetObstaclesSrv>(
      node_, "~/get_obstacles_svc_out",
      [this](std::shared_ptr<iroc_fleet_manager::srv::GetObstaclesSrv::Request>  request,
             std::shared_ptr<iroc_fleet_manager::srv::GetObstaclesSrv::Response> response) { getObstaclesCallback(request, response); },
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  ss_get_mission_data_ = mrs_lib::ServiceServerHandler<iroc_fleet_manager::srv::GetMissionPointsSrv>(
      node_, "~/get_mission_data_svc_out",
      [this](std::shared_ptr<iroc_fleet_manager::srv::GetMissionPointsSrv::Request>  request,
             std::shared_ptr<iroc_fleet_manager::srv::GetMissionPointsSrv::Response> response) { getMissionData(request, response); },
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  ss_upload_fleet_mission_ = mrs_lib::ServiceServerHandler<iroc_fleet_manager::srv::UploadFleetMissionSrv>(
      node_, "~/upload_fleet_mission_svc_out",
      [this](std::shared_ptr<iroc_fleet_manager::srv::UploadFleetMissionSrv::Request>  request,
             std::shared_ptr<iroc_fleet_manager::srv::UploadFleetMissionSrv::Response> response) { return uploadFleetMissionCallback(request, response); },
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  ss_unload_fleet_mission_ = mrs_lib::ServiceServerHandler<iroc_fleet_manager::srv::UnloadFleetMissionSrv>(
      node_, "~/unload_fleet_mission_svc_out",
      [this](std::shared_ptr<iroc_fleet_manager::srv::UnloadFleetMissionSrv::Request>  request,
             std::shared_ptr<iroc_fleet_manager::srv::UnloadFleetMissionSrv::Response> response) { return unloadFleetMissionCallback(request, response); },
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  // // | ------------------ action server methods ----------------- |

  action_server_ptr_ = rclcpp_action::create_server<Mission>(
      node_, "iroc_fleet_manager", [this](auto uuid, auto goal) { return handle_goal(uuid, goal); },
      [this](auto goal_handle) { return handle_cancel(goal_handle); }, [this](auto goal_handle) { handle_accepted(goal_handle); },
      rcl_action_server_get_default_options(), cbkgrp_action_);

  RCLCPP_INFO(node_->get_logger(), "initialized");
  RCLCPP_INFO(node_->get_logger(), "--------------------");
  is_initialized_ = true;
}

void IROCFleetManager::updateFleetState(fleet_mission_state_t new_state) {
  RCLCPP_INFO(node_->get_logger(), "[FleetMissionState] %s -> %s", to_string(fleet_state_.load()), to_string(new_state));
  fleet_state_.store(new_state);
}

/*!
 * Main Timer: Responsible of monitoring and validating the progress of the
 * missions for each robot within the fleet.
 *
 * Workflow:
 * 1. Provides a successful mission response if all robots finished
 * successfully.
 * 2. Aborts the mission for all robots if any robot reports a failure.
 *
 */
void IROCFleetManager::timerMain() {

  if (!is_initialized_) {
    return;
  }

  if (fleet_state_.load() != fleet_mission_state_t::EXECUTING) {
    return;
  }

  std::scoped_lock lock(action_server_mutex_);
  bool             all_success     = false;
  bool             got_all_results = false;
  std::string      failure_details;
  {
    {
      std::scoped_lock lock(fleet_mission_handlers_.mtx);
      // Check if any missions aborted early
      for (const auto &handler : fleet_mission_handlers_.handlers) {
        if (handler.got_result && !handler.current_result.robot_result.success) {
          failure_details += (failure_details.empty() ? "" : "; ") + handler.robot_name + ": " + handler.current_result.robot_result.message;
        }
      }
    }

    if (!failure_details.empty()) {
      RCLCPP_WARN(node_->get_logger(), " Early failure detected, not all robots finished successfully, aborting mission (%s).", failure_details.c_str());
      auto result           = std::make_shared<Mission::Result>();
      result->success       = false;
      result->message       = "Mission aborted, failure reported by robot(s): " + failure_details;
      result->robot_results = getRobotResults();
      current_goal_handle_->abort(result);
      updateFleetState(fleet_mission_state_t::IDLE);
      cancelRobotClients();
      RCLCPP_INFO(node_->get_logger(), " Mission aborted.");
      return;
    }

    {
      std::scoped_lock lock(fleet_mission_handlers_.mtx);
      got_all_results =
          std::all_of(fleet_mission_handlers_.handlers.begin(), fleet_mission_handlers_.handlers.end(), [](const auto &handler) { return handler.got_result; });

      all_success = std::all_of(fleet_mission_handlers_.handlers.begin(), fleet_mission_handlers_.handlers.end(),
                                [](const auto &handler) { return handler.current_result.robot_result.success; });
    }

    // Finish mission when we get all the robots result
    if (got_all_results) {
      if (!all_success) {
        RCLCPP_WARN(node_->get_logger(), " Not all robots finished successfully, finishing mission.");
        auto result           = std::make_shared<Mission::Result>();
        result->success       = false;
        result->message       = "Mission aborted, not all robots finished successfully: " + failure_details;
        result->robot_results = getRobotResults();
        current_goal_handle_->abort(result);
        updateFleetState(fleet_mission_state_t::IDLE);
        cancelRobotClients();
        RCLCPP_INFO(node_->get_logger(), " Mission finished.");
        return;
      }

      RCLCPP_INFO(node_->get_logger(), " All robots finished successfully, finishing mission.");
      auto result           = std::make_shared<Mission::Result>();
      result->success       = true;
      result->message       = "All robots finished successfully, mission finished";
      result->robot_results = getRobotResults();
      current_goal_handle_->succeed(result);
      updateFleetState(fleet_mission_state_t::IDLE);
      cancelRobotClients();
      RCLCPP_INFO(node_->get_logger(), " Mission finished.");
    }
  }
}

/*!
 * Continuously gathers the information from robots and wraps
 * their feedback into a general feedback message.
 *
 */
void IROCFleetManager::timerFeedback() {

  if (!is_initialized_) {
    return;
  }

  {
    const auto state = fleet_state_.load();
    if (state != fleet_mission_state_t::EXECUTING && state != fleet_mission_state_t::PAUSED) {
      return;
    }
  }

  actionPublishFeedback();
}

void IROCFleetManager::timerUpdateCommonHandlers() {
  std::scoped_lock lck(robot_handlers_.mtx);

  // Updating the common handler with the latest messages
  for (auto &rh : robot_handlers_.handlers) {
    const auto &robot_name = rh.robot_name;

    if (rh.sh_general_robot_info.newMsg()) {
      const auto msg                                                   = rh.sh_general_robot_info.getMsg();
      common_robot_handlers_.robots_map[robot_name].general_robot_info = std::move(msg);
    }

    if (rh.sh_state_estimation_info.newMsg()) {
      const auto msg                                                      = rh.sh_state_estimation_info.getMsg();
      common_robot_handlers_.robots_map[robot_name].state_estimation_info = std::move(msg);
    }

    if (rh.sh_control_info.newMsg()) {
      const auto msg                                             = rh.sh_control_info.getMsg();
      common_robot_handlers_.robots_map[robot_name].control_info = std::move(msg);
    }

    if (rh.sh_collision_avoidance_info.newMsg()) {
      const auto msg                                                         = rh.sh_collision_avoidance_info.getMsg();
      common_robot_handlers_.robots_map[robot_name].collision_avoidance_info = std::move(msg);
    }

    if (rh.sh_uav_info.newMsg()) {
      const auto msg                                         = rh.sh_uav_info.getMsg();
      common_robot_handlers_.robots_map[robot_name].uav_info = std::move(msg);
    }

    if (rh.sh_system_health_info.newMsg()) {
      const auto msg                                                   = rh.sh_system_health_info.getMsg();
      common_robot_handlers_.robots_map[robot_name].system_health_info = std::move(msg);
    }

    if (rh.sh_safety_area_info.newMsg()) {
      const auto msg                                                 = rh.sh_safety_area_info.getMsg();
      common_robot_handlers_.robots_map[robot_name].safety_area_info = std::move(msg);
    }
  }
  // Updating the common handler with latest message
  common_handlers_->handlers = std::make_shared<CommonRobotHandlers_t>(common_robot_handlers_);
}

// | ----------------- service server callback ---------------- |
/*!

 * Handles the incoming request to change the
 * state of the mission: Start, Pause or Stop.
 *
 */
bool IROCFleetManager::changeFleetMissionStateCallback(const std::shared_ptr<iroc_fleet_manager::srv::ChangeFleetMissionStateSrv::Request>  &request,
                                                       const std::shared_ptr<iroc_fleet_manager::srv::ChangeFleetMissionStateSrv::Response> &response) {
  using Req = iroc_fleet_manager::srv::ChangeFleetMissionStateSrv::Request;

  std::stringstream ss;
  bool              success = true;

  std::scoped_lock lock(action_server_mutex_, fleet_mission_handlers_.mtx);

  RCLCPP_INFO(node_->get_logger(), " Received a fleet mission state change request (type=%u).", request->type);

  if (current_goal_handle_ && current_goal_handle_->is_active()) {
    switch (request->type) {
      case Req::TYPE_START: {
        updateFleetState(fleet_mission_state_t::EXECUTING);
        RCLCPP_INFO(node_->get_logger(), "Activating the mission for all robots.");
        int       succeeded = 0;
        const int total     = static_cast<int>(fleet_mission_handlers_.handlers.size());
        for (auto &rh : fleet_mission_handlers_.handlers) {
          auto                                     trigger_req = std::make_shared<std_srvs::srv::Trigger::Request>();
          const auto                               resp        = callService<std_srvs::srv::Trigger>(rh.sc_robot_activation, trigger_req);
          iroc_mission_handler::msg::MissionResult robot_result;
          robot_result.name    = rh.robot_name;
          robot_result.success = resp.success;
          robot_result.message = resp.message;
          response->robot_results.push_back(robot_result);
          if (resp.success) {
            succeeded++;
          } else {
            success = false;
            RCLCPP_WARN(node_->get_logger(), " Activation call for robot '%s' failed: %s", rh.robot_name.c_str(), resp.message.c_str());
          }
        }
        if (succeeded == 0) {
          updateFleetState(fleet_mission_state_t::PAUSED);
        }
        ss << "Activated " << succeeded << "/" << total << " robots.";
        break;
      }
      case Req::TYPE_PAUSE: {
        updateFleetState(fleet_mission_state_t::PAUSED);
        RCLCPP_INFO(node_->get_logger(), "Pausing the mission for all robots.");
        int       succeeded = 0;
        const int total     = static_cast<int>(fleet_mission_handlers_.handlers.size());
        for (auto &rh : fleet_mission_handlers_.handlers) {
          auto                                     trigger_req = std::make_shared<std_srvs::srv::Trigger::Request>();
          const auto                               resp        = callService<std_srvs::srv::Trigger>(rh.sc_robot_pausing, trigger_req);
          iroc_mission_handler::msg::MissionResult robot_result;
          robot_result.name    = rh.robot_name;
          robot_result.success = resp.success;
          robot_result.message = resp.message;
          response->robot_results.push_back(robot_result);
          if (resp.success) {
            succeeded++;
          } else {
            success = false;
            RCLCPP_WARN(node_->get_logger(), " Pausing call for robot '%s' failed: %s", rh.robot_name.c_str(), resp.message.c_str());
          }
        }
        if (succeeded == 0) {
          updateFleetState(fleet_mission_state_t::EXECUTING);
        }
        ss << "Paused " << succeeded << "/" << total << " robots.";
        break;
      }
      case Req::TYPE_STOP: {
        const int total = static_cast<int>(fleet_mission_handlers_.handlers.size());
        RCLCPP_INFO(node_->get_logger(), "Cancelling the mission for all robots.");
        cancelRobotClients();
        ss << "Stop requested for " << total << " robot(s).";
        break;
      }
      default: {
        success = false;
        ss << "Unsupported type: " << static_cast<int>(request->type) << "\n";
        break;
      }
    }
  } else {
    success = false;
    ss << "No active mission.\n";
  }

  if (success) {
    RCLCPP_INFO(node_->get_logger(), " %s", ss.str().c_str());
  } else {
    RCLCPP_WARN(node_->get_logger(), " Failure: %s", ss.str().c_str());
  }

  response->success = success;
  response->message = ss.str();
  return true;
}

/*!
 * Handles the incoming request to change the
 * state of an individual robot mission: Start, Pause or Stop.
 *
 */
bool IROCFleetManager::changeRobotMissionStateCallback(const std::shared_ptr<iroc_fleet_manager::srv::ChangeRobotMissionStateSrv::Request>  &request,
                                                       const std::shared_ptr<iroc_fleet_manager::srv::ChangeRobotMissionStateSrv::Response> &response) {
  using Req = iroc_fleet_manager::srv::ChangeRobotMissionStateSrv::Request;

  std::stringstream ss;
  std::scoped_lock  lock(action_server_mutex_, fleet_mission_handlers_.mtx);

  RCLCPP_INFO(node_->get_logger(), " Received mission state change request (type=%u) for robot '%s'.", request->type, request->robot_name.c_str());

  auto *rh_ptr = findRobotHandler(request->robot_name, fleet_mission_handlers_);

  if (rh_ptr == nullptr) {
    ss << "Robot \"" << request->robot_name << "\" not found as a part of the mission.\n";
    RCLCPP_WARN(node_->get_logger(), " Robot '%s' not found as a part of the mission. Skipping.", request->robot_name.c_str());
    response->message = ss.str();
    response->success = false;
    return true;
  }

  bool success = true;
  if (current_goal_handle_ && current_goal_handle_->is_active()) {
    switch (request->type) {
      case Req::TYPE_START: {
        RCLCPP_INFO(node_->get_logger(), " Calling mission activation for robot '%s'.", request->robot_name.c_str());
        auto       trigger_req = std::make_shared<std_srvs::srv::Trigger::Request>();
        const auto resp        = callService<std_srvs::srv::Trigger>(rh_ptr->sc_robot_activation, trigger_req);
        if (!resp.success) {
          success = false;
          RCLCPP_WARN(node_->get_logger(), " Activation call for robot '%s' failed: %s", request->robot_name.c_str(), resp.message.c_str());
          ss << "Activation call for robot \"" << request->robot_name << "\" failed: " << resp.message << "\n";
        } else {
          ss << "Activation call successful.\n";
        }
        break;
      }
      case Req::TYPE_PAUSE: {
        RCLCPP_INFO(node_->get_logger(), " Calling mission pausing for robot '%s'.", request->robot_name.c_str());
        auto       trigger_req = std::make_shared<std_srvs::srv::Trigger::Request>();
        const auto resp        = callService<std_srvs::srv::Trigger>(rh_ptr->sc_robot_pausing, trigger_req);
        if (!resp.success) {
          success = false;
          RCLCPP_WARN(node_->get_logger(), " Pausing call for robot '%s' failed: %s", request->robot_name.c_str(), resp.message.c_str());
          ss << "Pausing call for robot \"" << request->robot_name << "\" failed: " << resp.message << "\n";
        } else {
          ss << "Pausing call successful.\n";
        }
        break;
      }
      case Req::TYPE_STOP: {
        RCLCPP_INFO(node_->get_logger(), " Calling mission stopping for robot '%s'.", request->robot_name.c_str());
        auto cancel_callback = [this, robot_name = rh_ptr->robot_name](std::shared_ptr<rclcpp_action::Client<RobotMission>::CancelResponse> response) {
          if (response->return_code == action_msgs::srv::CancelGoal::Response::ERROR_NONE) {
            RCLCPP_INFO(node_->get_logger(), "Cancel accepted for robot '%s'.", robot_name.c_str());
          } else {
            RCLCPP_WARN(node_->get_logger(), "Cancel rejected for robot '%s'.", robot_name.c_str());
          }
        };
        rh_ptr->action_client_ptr->async_cancel_goal(rh_ptr->current_goal_handle, cancel_callback);
        ss << "Stop requested for robot '" << request->robot_name << "'.";
        break;
      }
      default: {
        success = false;
        ss << "Unsupported type: " << static_cast<int>(request->type) << "\n";
        break;
      }
    }
  } else {
    success = false;
    ss << "No active mission.\n";
  }

  if (success) {
    RCLCPP_INFO(node_->get_logger(), " Successfully processed mission state change (type=%u) for robot '%s'.", request->type, request->robot_name.c_str());
    ss << "Successfully processed request for robot \"" << request->robot_name << "\".\n";
  } else {
    RCLCPP_WARN(node_->get_logger(), " Failure: %s", ss.str().c_str());
  }

  response->success = success;
  response->message = ss.str();
  return true;
}

bool IROCFleetManager::getWorldOriginCallback([[maybe_unused]] const std::shared_ptr<iroc_fleet_manager::srv::GetWorldOriginSrv::Request> &request,
                                              const std::shared_ptr<iroc_fleet_manager::srv::GetWorldOriginSrv::Response>                 &response) {

  std::scoped_lock lck(robot_handlers_.mtx);
  RCLCPP_INFO(node_->get_logger(), " Processing a getWorldOriginCallback.");

  if (robot_handlers_.handlers.empty()) {
    response->success = false;
    response->message = "No robots registered in the fleet.";
    return true;
  }

  std::map<std::string, std::string> robot_hashes;
  double                             origin_x    = 0.0;
  double                             origin_y    = 0.0;
  bool                               first_robot = true;

  for (const auto &rh : robot_handlers_.handlers) {

    if (!rh.sh_safety_area_info.hasMsg()) {
      response->message = "No safety area info received from robot '" + rh.robot_name + "', check if the Safety Area Manager is running!";
      response->success = false;
      return true;
    }

    const auto msg       = rh.sh_safety_area_info.peekMsg();
    const bool is_latlon = (msg->world_origin.units == "LATLON");

    std::ostringstream hash_stream;
    hash_stream << std::fixed << std::setprecision(is_latlon ? 7 : 4);
    hash_stream << msg->world_origin.x << "|" << msg->world_origin.y;
    robot_hashes[rh.robot_name] = hash_stream.str();

    if (first_robot) {
      origin_x    = msg->world_origin.x;
      origin_y    = msg->world_origin.y;
      first_robot = false;
    }
  }

  std::set<std::string> unique_hashes;
  for (const auto &[name, hash] : robot_hashes) {
    unique_hashes.insert(hash);
  }

  if (unique_hashes.size() > 1) {
    for (const auto &[name, hash] : robot_hashes) {
      RCLCPP_WARN_STREAM(node_->get_logger(), "Robot '" << name << "' world origin: " << hash);
    }
    RCLCPP_WARN(node_->get_logger(), " Discrepancy with the robot origins!!");
    response->message = "Discrepancy in the origins between the fleet, please set the origin!";
    response->success = false;
    return true;
  }

  response->message  = "All robots in the fleet with same origin";
  response->success  = true;
  response->origin_x = origin_x;
  response->origin_y = origin_y;
  return true;
}

bool IROCFleetManager::getSafetyBorderCallback([[maybe_unused]] const std::shared_ptr<iroc_fleet_manager::srv::GetSafetyBorderSrv::Request> &request,
                                               const std::shared_ptr<iroc_fleet_manager::srv::GetSafetyBorderSrv::Response>                 &response) {
  std::scoped_lock lck(robot_handlers_.mtx);
  RCLCPP_INFO(node_->get_logger(), " Processing a getSafetyBorderCallback.");

  if (robot_handlers_.handlers.empty()) {
    response->success = false;
    response->message = "No robots registered in the fleet.";
    return true;
  }

  std::map<std::string, std::string> robot_hashes;
  mrs_msgs::msg::Prism               reference_border;
  bool                               first_robot = true;

  for (const auto &rh : robot_handlers_.handlers) {

    if (!rh.sh_safety_area_info.hasMsg()) {
      response->message = "No safety area info received from robot '" + rh.robot_name + "', check if the Safety Area Manager is running!";
      response->success = false;
      return true;
    }

    const auto    msg       = rh.sh_safety_area_info.peekMsg();
    const bool    is_latlon = (msg->border.horizontal_frame == "latlon_origin");
    const int     xy_prec   = is_latlon ? 7 : 4;
    constexpr int z_prec    = 4; // altitude is always metric, independent of horizontal frame

    std::ostringstream hash_stream;
    hash_stream << std::fixed;

    // Altitude and metadata fields use metric precision
    hash_stream << std::setprecision(z_prec);
    hash_stream << msg->border.max_z << "|" << msg->border.min_z << "|";
    hash_stream << msg->border.horizontal_frame << "|" << msg->border.vertical_frame << "|";
    hash_stream << msg->safety_area_enabled << "|";

    // Border polygon points — vertex order is semantically significant, do not sort
    hash_stream << std::setprecision(xy_prec);
    for (const auto &point : msg->border.points) {
      hash_stream << "[" << point.x << "," << point.y << "]";
    }

    robot_hashes[rh.robot_name] = hash_stream.str();

    if (first_robot) {
      reference_border = msg->border;
      first_robot      = false;
    }
  }

  std::set<std::string> unique_hashes;
  for (const auto &[name, hash] : robot_hashes) {
    unique_hashes.insert(hash);
  }

  if (unique_hashes.size() > 1) {
    for (const auto &[name, hash] : robot_hashes) {
      RCLCPP_WARN_STREAM(node_->get_logger(), "Robot '" << name << "' safety border hash: " << hash);
    }
    RCLCPP_WARN(node_->get_logger(), " Discrepancy with the robot borders!!");
    response->success = false;
    response->message = "Discrepancy in the borders between the fleet, please set the safety borders!";
    return true;
  }

  response->success = true;
  response->message = "All robots in the fleet with the same safety border";
  response->border  = reference_border;
  return true;
}

bool IROCFleetManager::getObstaclesCallback([[maybe_unused]] const std::shared_ptr<iroc_fleet_manager::srv::GetObstaclesSrv::Request> &request,
                                            const std::shared_ptr<iroc_fleet_manager::srv::GetObstaclesSrv::Response>                 &response) {

  std::scoped_lock lck(robot_handlers_.mtx);
  RCLCPP_INFO(node_->get_logger(), " Processing a getObstaclesCallback.");

  if (robot_handlers_.handlers.empty()) {
    response->success = false;
    response->message = "No robots registered in the fleet.";
    return true;
  }

  std::map<std::string, std::string> robot_hashes;
  std::vector<mrs_msgs::msg::Prism>  reference_obstacles;
  bool                               first_robot = true;

  for (const auto &rh : robot_handlers_.handlers) {

    if (!rh.sh_safety_area_info.hasMsg()) {
      response->message = "No safety area info received from robot '" + rh.robot_name + "', check if the Safety Area Manager is running!";
      response->success = false;
      return true;
    }

    const auto    msg       = rh.sh_safety_area_info.peekMsg();
    const bool    is_latlon = (msg->border.horizontal_frame == "latlon_origin");
    const int     xy_prec   = is_latlon ? 7 : 4;
    constexpr int z_prec    = 4; // altitude is always metric

    // Build a canonical hash for each prism individually, then sort the list so
    // that obstacle ordering differences between robots do not produce false discrepancies.
    // Vertex order within each prism is preserved (it defines the polygon boundary).
    std::vector<std::string> prism_hashes;
    prism_hashes.reserve(msg->obstacles.size());

    for (const auto &prism : msg->obstacles) {
      std::ostringstream ps;
      ps << std::fixed << std::setprecision(xy_prec);
      for (const auto &point : prism.points) {
        ps << "[" << point.x << "," << point.y << "]";
      }
      ps << std::setprecision(z_prec);
      ps << "{z:" << prism.max_z << "," << prism.min_z << "}";
      prism_hashes.push_back(ps.str());
    }

    std::sort(prism_hashes.begin(), prism_hashes.end());

    std::ostringstream hash_stream;
    for (const auto &ph : prism_hashes) {
      hash_stream << ph;
    }
    robot_hashes[rh.robot_name] = hash_stream.str();

    if (first_robot) {
      reference_obstacles = msg->obstacles;
      first_robot         = false;
    }
  }

  std::set<std::string> unique_hashes;
  for (const auto &[name, hash] : robot_hashes) {
    unique_hashes.insert(hash);
  }

  if (unique_hashes.size() > 1) {
    for (const auto &[name, hash] : robot_hashes) {
      RCLCPP_WARN_STREAM(node_->get_logger(), "Robot '" << name << "' obstacles hash: " << hash);
    }
    RCLCPP_WARN(node_->get_logger(), " Discrepancy with the robot obstacles!!");
    response->success = false;
    response->message = "Discrepancy in the obstacles between the fleet, please set the obstacles!";
    return true;
  }

  response->success   = true;
  response->message   = "All robots in the fleet with the same obstacles";
  response->obstacles = reference_obstacles;
  return true;
}

bool IROCFleetManager::getMissionData([[maybe_unused]] const std::shared_ptr<iroc_fleet_manager::srv::GetMissionPointsSrv::Request> &request,
                                      const std::shared_ptr<iroc_fleet_manager::srv::GetMissionPointsSrv::Response>                 &response) {

  std::scoped_lock lck(mission_goals_mtx_);

  {
    const auto state = fleet_state_.load();
    if (state != fleet_mission_state_t::EXECUTING && state != fleet_mission_state_t::PAUSED && state != fleet_mission_state_t::STAGED) {
      response->success = false;
      response->message = "No active mission.";
      return true;
    }
  }

  response->success      = true;
  response->message      = "Successfully got the mission goals";
  response->mission_goal = current_mission_goal_;

  return true;
}

// | ---------------------- action server callbacks --------------------- |

void IROCFleetManager::missionActiveCallback(const std::string &robot_name) const {
  RCLCPP_INFO(node_->get_logger(), " Action server on robot %s is processing the goal.", robot_name.c_str());
}

/*!
 * Handles and store the result from the action client in
 * the  struct fleet_mission_handlers_.
 *
 * Workflow:
 *
 * 1. In case any disconnection from a robot (Mission Handler node dies), the
 * connection with that robot is lost, this is saved in a vector
 * lost_robot_names_ for the proper handling.
 *
 */

void IROCFleetManager::missionDoneCallback(const rclcpp_action::ClientGoalHandle<RobotMission>::WrappedResult &result) {

  {
    const auto state = fleet_state_.load();
    if (state == fleet_mission_state_t::IDLE || state == fleet_mission_state_t::STAGED) {
      return;
    }
  }
  const auto robot_name = result.result->robot_result.name;

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO_STREAM(node_->get_logger(), "Action server on robot " << robot_name << " reported success.");
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_WARN_STREAM(node_->get_logger(), "Action server on robot " << robot_name << " was aborted");
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_WARN_STREAM(node_->get_logger(), "Action server on robot " << robot_name << " was canceled");
      break;
    default:
      RCLCPP_ERROR_STREAM(node_->get_logger(), "Action server on robot " << robot_name << " returned unknown result code");
      break;
  }

  {
    std::scoped_lock lck(fleet_mission_handlers_.mtx);
    auto            *rh_ptr = findRobotHandler(robot_name, fleet_mission_handlers_);
    if (rh_ptr == nullptr) {
      RCLCPP_WARN_STREAM(node_->get_logger(), "missionDoneCallback: no handler for '" << robot_name << "', ignoring result.");
      return;
    }
    rh_ptr->current_result = *result.result;
    rh_ptr->got_result     = true;
  }
}

/*!
 * Handles and store the feedback from the action
 * client in the  struct fleet_mission_handlers_.
 *
 */

void IROCFleetManager::missionFeedbackCallback(const RobotMission::Feedback::ConstSharedPtr feedback) {

  {
    const auto state = fleet_state_.load();
    if (state == fleet_mission_state_t::IDLE || state == fleet_mission_state_t::STAGED) {
      return;
    }
  }

  auto robot_name = feedback->robot_feedback.name;

  {
    std::scoped_lock lck(fleet_mission_handlers_.mtx);
    auto            *rh_ptr = findRobotHandler(robot_name, fleet_mission_handlers_);
    if (rh_ptr == nullptr) {
      RCLCPP_WARN_STREAM(node_->get_logger(), "missionFeedbackCallback: no handler for '" << robot_name << "', ignoring feedback.");
      return;
    }
    rh_ptr->current_feedback = *feedback;
  }
}

/*!
 * Handles and processes goals from action clients.
 *
 * Workflow:
 * 1. Calls virtual methods defined in child classes to get goals for each robot
 * 2. Ensures all missions follow the MissionRobotGoal message structure
 *    required by Mission Handler
 *
 * @param goal The incoming goal from the action client
 */
rclcpp_action::GoalResponse IROCFleetManager::handle_goal(const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Mission::Goal> goal) {
  RCLCPP_INFO(node_->get_logger(), "Received goal request with ID %s", rclcpp_action::to_string(uuid).c_str());

  if (!is_initialized_) {
    RCLCPP_WARN(node_->get_logger(), "Rejecting goal: not initialized yet.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  {
    const auto state = fleet_state_.load();
    if (state == fleet_mission_state_t::EXECUTING || state == fleet_mission_state_t::PAUSED) {
      RCLCPP_WARN(node_->get_logger(), "Rejecting goal: fleet mission already active (state: %s).", to_string(state));
      return rclcpp_action::GoalResponse::REJECT;
    }

    // Empty goal (start-path from bridge) requires a pre-staged mission.
    if (goal->type.empty() && state != fleet_mission_state_t::STAGED) {
      RCLCPP_WARN(node_->get_logger(), "Rejecting goal: no staged mission and no goal details provided.");
      return rclcpp_action::GoalResponse::REJECT;
    }
  }

  RCLCPP_INFO(node_->get_logger(), "Accepting goal.");
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void IROCFleetManager::handle_accepted(const std::shared_ptr<GoalHandleMission> goal_handle) {

  std::scoped_lock lock(action_server_mutex_);

  // --- Fast-path: use pre-staged mission if available ---
  std::vector<iroc_mission_handler::msg::MissionGoal> staged_robots;
  bool                                                use_staged = false;
  {
    std::scoped_lock lk(staged_mission_mtx_);
    if (fleet_state_.load() == fleet_mission_state_t::STAGED) {
      staged_robots = std::move(staged_mission_robots_);
      use_staged    = true;
    }
  }

  if (use_staged) {
    RCLCPP_INFO(node_->get_logger(), " Using pre-staged mission for execution.");
    // auto_activate=true: each robot is activated inside goal_response_callback
    // as soon as it accepts the goal, with no blocking in this callback.
    const auto results     = sendRobotGoals(staged_robots, true);
    bool       all_success = std::all_of(results.begin(), results.end(), [](const auto &pair) { return pair.second.success; });

    if (!all_success) {
      auto                                     result_ptr = std::make_shared<Mission::Result>();
      iroc_mission_handler::msg::MissionResult robot_result;
      for (const auto &res : results) {
        robot_result.name    = res.first;
        robot_result.message = res.second.message;
        robot_result.success = res.second.success;
        result_ptr->robot_results.emplace_back(robot_result);
        if (!res.second.success) {
          RCLCPP_WARN(node_->get_logger(), " Failure starting robot client for %s: %s", res.first.c_str(), res.second.message.c_str());
        }
      }
      result_ptr->success = false;
      result_ptr->message = "Failure starting robot clients (staged path).";
      goal_handle->abort(result_ptr);
      RCLCPP_INFO(node_->get_logger(), " Mission Aborted (staged path).");
      return;
    }

    RCLCPP_INFO(node_->get_logger(), " Successfully sent staged goal to robots. Activation will happen per-robot on goal acceptance.");
    current_goal_handle_ = goal_handle;
    updateFleetState(fleet_mission_state_t::EXECUTING);
    return;
  }

  // --- Slow-path (backward compat): process goal from action message ---
  const auto goal = goal_handle->get_goal();

  if (goal->details.empty()) {
    auto result_ptr     = std::make_shared<Mission::Result>();
    result_ptr->success = false;
    result_ptr->message = "No staged mission and no goal details provided. Upload first via POST /mission.";
    RCLCPP_WARN(node_->get_logger(), " Received empty goal with no staged mission, aborting.");
    goal_handle->abort(result_ptr);
    return;
  }

  const auto [result, mission_robots] = processGoal(goal_handle);

  if (!result.success) {
    auto result_ptr           = std::make_shared<Mission::Result>();
    result_ptr->success       = false;
    result_ptr->message       = result.message;
    result_ptr->robot_results = getRobotResults();
    RCLCPP_WARN(node_->get_logger(), " Goal creation process failed");
    goal_handle->abort(result_ptr);
    return;
  }

  // Start each robot action/service clients with mission_handler
  const auto results = sendRobotGoals(mission_robots);

  bool all_success = std::all_of(results.begin(), results.end(), [](const auto &pair) { return pair.second.success; });

  if (!all_success) {
    auto                                     result_ptr = std::make_shared<Mission::Result>();
    iroc_mission_handler::msg::MissionResult robot_result;
    for (const auto &res : results) {
      robot_result.name    = res.first;
      robot_result.message = res.second.message;
      robot_result.success = res.second.success;
      result_ptr->robot_results.emplace_back(robot_result);
      if (!res.second.success) {
        RCLCPP_WARN(node_->get_logger(), " Failure starting robot client for %s: %s", res.first.c_str(), res.second.message.c_str());
      }
    }
    result_ptr->success = false;
    result_ptr->message = "Failure starting robot clients.";
    goal_handle->abort(result_ptr);
    RCLCPP_INFO(node_->get_logger(), " Mission Aborted.");
    return;
  }
  RCLCPP_INFO(node_->get_logger(), " Successfully sent the goal to robots in mission.");
  current_goal_handle_ = goal_handle;
  updateFleetState(fleet_mission_state_t::EXECUTING);
}

rclcpp_action::CancelResponse IROCFleetManager::handle_cancel([[maybe_unused]] const std::shared_ptr<GoalHandleMission> goal_handle) {
  RCLCPP_INFO(node_->get_logger(), "Received request to cancel goal");

  auto result     = std::make_shared<Mission::Result>();
  result->success = false;
  result->message = "Mission cancelled by client request.";
  current_goal_handle_->abort(result);

  cancelRobotClients();
  updateFleetState(fleet_mission_state_t::IDLE);
  RCLCPP_INFO(node_->get_logger(), "Mission stopped by cancel request.");
  return rclcpp_action::CancelResponse::ACCEPT;
}

/*!
 * Collects the feedback from the active robots in mission and aggregates them
 * to provide a general mission feedback.
 */
void IROCFleetManager::actionPublishFeedback() {
  std::scoped_lock lock(action_server_mutex_);

  // Collect the feedback from active robots in the mission
  std::vector<iroc_mission_handler::msg::MissionFeedback> robot_feedbacks;
  {
    std::scoped_lock lck(fleet_mission_handlers_.mtx);

    // Fill the robots feedback vector
    for (const auto &rh : fleet_mission_handlers_.handlers)
      robot_feedbacks.emplace_back(rh.current_feedback.robot_feedback);

    if (current_goal_handle_ && current_goal_handle_->is_active()) {
      auto action_server_feedback = processAggregatedFeedbackInfo(robot_feedbacks);
      current_goal_handle_->publish_feedback(action_server_feedback);
    }
  }
}

/*!
 * Obtains the results from each robot.
 *
 * Workflow
 * 1. While obtaining the results in case there is not a result yet --because an
 * ongoing mission -- the mission for that robot is aborted.
 *
 */

std::vector<iroc_mission_handler::msg::MissionResult> IROCFleetManager::getRobotResults() {
  // Get the robot results
  std::vector<iroc_mission_handler::msg::MissionResult> robot_results;
  {
    std::scoped_lock lock(fleet_mission_handlers_.mtx);
    for (auto &handler : fleet_mission_handlers_.handlers) {
      iroc_mission_handler::msg::MissionResult robot_result;
      if (handler.got_result && !handler.current_result.robot_result.success) {
        robot_result.name    = handler.robot_name;
        robot_result.message = handler.current_result.robot_result.message;
        robot_result.success = handler.current_result.robot_result.success;
      }

      if (handler.got_result) {
        robot_result.name    = handler.robot_name;
        robot_result.message = handler.current_result.robot_result.message;
        robot_result.success = handler.current_result.robot_result.success;
      } else {
        robot_result.name    = handler.robot_name;
        robot_result.message = "Robot did not finish its mission, mission was aborted.";
        robot_result.success = false;
      }
      robot_results.emplace_back(robot_result);
    }
  }
  // Print the robots result
  for (auto &robot_result : robot_results) {
    RCLCPP_INFO(node_->get_logger(), " Robot: %s, result: %s success: %d", robot_result.name.c_str(), robot_result.message.c_str(), robot_result.success);
  }

  return robot_results;
}

/*!
 * Initializes the missions for each robot through Mission Handler.
 *
 * Workflow:
 * 1. Connects to the robots server.
 * 2. Creates the action clients for each robot topics, initializes the service
 * clients for the mission features and sends the goals for each robot.
 * 3. Provides a successful response if all the requested robots for the mission
 * where successfully initialized.
 */

std::map<std::string, result_t> IROCFleetManager::sendRobotGoals(const std::vector<iroc_mission_handler::msg::MissionGoal> &robots, bool auto_activate) {
  std::scoped_lock                lck(fleet_mission_handlers_.mtx);
  std::map<std::string, result_t> robot_results;

  // Clear the previous handlers
  fleet_mission_handlers_.handlers.clear();
  lost_robot_names_.clear();

  fleet_mission_handlers_.handlers.reserve(robots.size());
  // Initialize the robots received in the goal request
  for (const auto &robot : robots) {
    std::stringstream ss;
    const std::string action_client_topic = "/" + robot.name + "/action_client_mission_in";

    auto action_client_ptr = rclcpp_action::create_client<iroc_mission_handler::action::Mission>(node_, action_client_topic);

    RCLCPP_INFO(node_->get_logger(), "Creating action client on topic '%s'", action_client_topic.c_str());

    // Wait for server
    if (!action_client_ptr->wait_for_action_server(std::chrono::seconds(5))) {
      RCLCPP_WARN(node_->get_logger(), " Action server from robot: %s is not connected. Check the iroc_mission_handler node.", robot.name.c_str());
      robot_results[robot.name].message = ss.str();
      robot_results[robot.name].success = false;
      continue;
    }

    RCLCPP_INFO(node_->get_logger(), " Created action client on topic '%s'", action_client_topic.c_str());

    // Goal message creation
    auto mission_goal                       = RobotMission::Goal();
    mission_goal.robot_goal.frame_id        = robot.frame_id;
    mission_goal.robot_goal.height_id       = robot.height_id;
    mission_goal.robot_goal.terminal_action = robot.terminal_action;
    mission_goal.robot_goal.points          = robot.points;

    mission_goal.robot_goal.override_constraints                = robot.override_constraints;
    mission_goal.robot_goal.override_max_velocity_horizontal     = robot.override_max_velocity_horizontal;
    mission_goal.robot_goal.override_max_acceleration_horizontal = robot.override_max_acceleration_horizontal;
    mission_goal.robot_goal.override_max_jerk_horizontal         = robot.override_max_jerk_horizontal;
    mission_goal.robot_goal.override_max_velocity_vertical       = robot.override_max_velocity_vertical;
    mission_goal.robot_goal.override_max_acceleration_vertical   = robot.override_max_acceleration_vertical;
    mission_goal.robot_goal.override_max_jerk_vertical           = robot.override_max_jerk_vertical;

    // Robot handler creation
    robot_mission_handler_t robot_handler;
    robot_handler.robot_name        = robot.name;
    robot_handler.action_client_ptr = action_client_ptr;
    robot_handler.got_result        = false;
    robot_handler.auto_activate     = auto_activate;

    // Save the ros service clients from mission_manager
    const std::string mission_activation_client_topic = "/" + robot.name + "/mission_activation_svc_in";
    robot_handler.sc_robot_activation = mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>(node_, mission_activation_client_topic, cbkgrp_sc_);

    const std::string mission_pausing_client_topic = "/" + robot.name + "/mission_pausing_svc_in";
    robot_handler.sc_robot_pausing                 = mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>(node_, mission_pausing_client_topic, cbkgrp_sc_);

    const std::string upload_mission_client_topic = "/" + robot.name + "/upload_mission_svc_in";
    robot_handler.sc_upload_mission =
        mrs_lib::ServiceClientHandler<iroc_mission_handler::srv::UploadMissionSrv>(node_, upload_mission_client_topic, cbkgrp_sc_);

    const std::string unload_mission_client_topic = "/" + robot.name + "/unload_mission_svc_in";
    robot_handler.sc_unload_mission =
        mrs_lib::ServiceClientHandler<iroc_mission_handler::srv::UnloadMissionSrv>(node_, unload_mission_client_topic, cbkgrp_sc_);

    // Save the handler
    fleet_mission_handlers_.handlers.emplace_back(std::move(robot_handler));

    auto send_goal_options = rclcpp_action::Client<RobotMission>::SendGoalOptions();

    send_goal_options.goal_response_callback = [this, robot_name = robot.name](MissionGoalHandle::SharedPtr goal_handle) {
      // Extract what we need under the mutex, then release before any service call.
      bool                                                  should_activate = false;
      mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger> sc_activation;
      {
        std::scoped_lock lock(fleet_mission_handlers_.mtx);
        auto            *handler = findRobotHandler(robot_name, fleet_mission_handlers_);
        if (!goal_handle) {
          RCLCPP_WARN_STREAM(node_->get_logger(), "Goal was rejected by robot '" << robot_name << "'");
          if (handler) {
            handler->got_result                          = true;
            handler->current_result.robot_result.success = false;
            handler->current_result.robot_result.message = "Goal rejected by mission handler";
          }
          return;
        }
        RCLCPP_INFO(node_->get_logger(), "Goal accepted by robot '%s'", robot_name.c_str());
        if (handler) {
          handler->current_goal_handle = goal_handle;
          should_activate              = handler->auto_activate;
          sc_activation                = handler->sc_robot_activation;
        }
      }
      // Activate outside the mutex to avoid holding it during a blocking service call.
      if (should_activate) {
        RCLCPP_INFO(node_->get_logger(), " Auto-activating robot '%s' (staged path).", robot_name.c_str());
        auto       req  = std::make_shared<std_srvs::srv::Trigger::Request>();
        const auto resp = callService<std_srvs::srv::Trigger>(sc_activation, req);
        if (!resp.success) {
          RCLCPP_WARN(node_->get_logger(), " Failed to activate robot '%s': %s", robot_name.c_str(), resp.message.c_str());
        }
      }
    };

    // Result callback
    send_goal_options.result_callback = [this](const MissionGoalHandle::WrappedResult &result) { this->missionDoneCallback(result); };

    // Feedback callback
    send_goal_options.feedback_callback = [this](MissionGoalHandle::SharedPtr, const RobotMission::Feedback::ConstSharedPtr feedback) {
      this->missionFeedbackCallback(feedback);
    };

    action_client_ptr->async_send_goal(mission_goal, send_goal_options);

    ss << "Mission goal sent successfully to robot '" << robot.name << "'";
    robot_results[robot.name].success = true;
    robot_results[robot.name].message = ss.str();

    RCLCPP_INFO(node_->get_logger(), "%s", ss.str().c_str());
  }

  return robot_results;
}

std::tuple<result_t, std::vector<iroc_mission_handler::msg::MissionGoal>>
IROCFleetManager::processGoalFromRequest(const std::string &type, const std::string &details, const std::string &uuid) {
  result_t result;
  bool     check       = false;
  int      planner_idx = 0;

  for (int i = 0; i < int(_planner_names_.size()); i++) {
    if (_planner_names_[i] == type) {
      check       = true;
      planner_idx = i;
      break;
    }
  }

  if (!check) {
    RCLCPP_WARN(node_->get_logger(), " The requested planner (%s) is not within the loaded planners", type.c_str());
    result.success = false;
    result.message = "Requested planner is not within the loaded planners";
    return std::make_tuple(result, std::vector<iroc_mission_handler::msg::MissionGoal>());
  }

  RCLCPP_INFO(node_->get_logger(), " Received a request for %s, activating the planner...", type.c_str());

  planner_list_[planner_idx]->activate();
  active_planner_idx_ = planner_idx;

  std::scoped_lock lck(robot_handlers_.mtx, mission_goals_mtx_);

  const auto [goal_creation_result, mission_robots] = planner_list_[planner_idx]->createGoal(details);

  if (!goal_creation_result.success) {
    result.success = false;
    result.message = goal_creation_result.message;
    return std::make_tuple(result, std::vector<iroc_mission_handler::msg::MissionGoal>());
  }

  result.success                    = true;
  result.message                    = "Goal created successfully";
  current_mission_goal_.type        = type;
  current_mission_goal_.uuid        = uuid;
  current_mission_goal_.robot_goals = mission_robots;

  RCLCPP_INFO(node_->get_logger(), " Mission goal created successfully for %zu robots.", mission_robots.size());

  return std::make_tuple(result, mission_robots);
}

std::tuple<result_t, std::vector<iroc_mission_handler::msg::MissionGoal>> IROCFleetManager::processGoal(const std::shared_ptr<GoalHandleMission> goal_handle) {
  auto goal = goal_handle->get_goal();
  return processGoalFromRequest(goal->type, goal->details, goal->uuid);
}

std::map<std::string, result_t> IROCFleetManager::uploadRobotMissions(const std::vector<iroc_mission_handler::msg::MissionGoal> &robots) {
  std::scoped_lock                lck(fleet_mission_handlers_.mtx);
  std::map<std::string, result_t> robot_results;

  fleet_mission_handlers_.handlers.clear();
  lost_robot_names_.clear();
  fleet_mission_handlers_.handlers.reserve(robots.size());

  for (const auto &robot : robots) {
    robot_mission_handler_t handler;
    handler.robot_name       = robot.name;
    handler.got_result       = false;
    handler.is_upload_staged = false;

    const std::string upload_topic   = "/" + robot.name + "/upload_mission_svc_in";
    const std::string unload_topic   = "/" + robot.name + "/unload_mission_svc_in";
    const std::string activate_topic = "/" + robot.name + "/mission_activation_svc_in";
    const std::string pausing_topic  = "/" + robot.name + "/mission_pausing_svc_in";

    handler.sc_upload_mission   = mrs_lib::ServiceClientHandler<iroc_mission_handler::srv::UploadMissionSrv>(node_, upload_topic, cbkgrp_sc_);
    handler.sc_unload_mission   = mrs_lib::ServiceClientHandler<iroc_mission_handler::srv::UnloadMissionSrv>(node_, unload_topic, cbkgrp_sc_);
    handler.sc_robot_activation = mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>(node_, activate_topic, cbkgrp_sc_);
    handler.sc_robot_pausing    = mrs_lib::ServiceClientHandler<std_srvs::srv::Trigger>(node_, pausing_topic, cbkgrp_sc_);

    fleet_mission_handlers_.handlers.emplace_back(std::move(handler));

    auto &h         = fleet_mission_handlers_.handlers.back();
    auto  req       = std::make_shared<iroc_mission_handler::srv::UploadMissionSrv::Request>();
    req->robot_goal = robot;

    RCLCPP_INFO(node_->get_logger(), " Uploading mission to robot '%s' via '%s'", robot.name.c_str(), upload_topic.c_str());
    const auto resp = callService<iroc_mission_handler::srv::UploadMissionSrv>(h.sc_upload_mission, req);

    robot_results[robot.name] = resp;
    if (resp.success) {
      h.is_upload_staged = true;
      RCLCPP_INFO(node_->get_logger(), " Mission uploaded successfully to robot '%s'", robot.name.c_str());
    } else {
      RCLCPP_WARN(node_->get_logger(), " Mission upload failed for robot '%s': %s", robot.name.c_str(), resp.message.c_str());
    }
  }

  return robot_results;
}

std::map<std::string, result_t> IROCFleetManager::rollbackUpload(const std::vector<std::string> &succeeded_robots) {
  std::scoped_lock lck(fleet_mission_handlers_.mtx);

  std::map<std::string, result_t> rollback_results;

  for (const auto &robot_name : succeeded_robots) {
    auto *h = findRobotHandler(robot_name, fleet_mission_handlers_);
    if (!h || !h->is_upload_staged) {
      continue;
    }

    RCLCPP_INFO(node_->get_logger(), " Rolling back upload for robot '%s'", robot_name.c_str());
    auto       req      = std::make_shared<iroc_mission_handler::srv::UnloadMissionSrv::Request>();
    const auto resp     = callService<iroc_mission_handler::srv::UnloadMissionSrv>(h->sc_unload_mission, req);
    h->is_upload_staged = false;

    rollback_results[robot_name] = resp;

    if (!resp.success) {
      // TODO consider retrying or marking the robot as needing manual intervention for cleanup
      RCLCPP_ERROR(node_->get_logger(), " Rollback failed for robot '%s': %s", robot_name.c_str(), resp.message.c_str());
    }
  }
  return rollback_results;
}

bool IROCFleetManager::uploadFleetMissionCallback(const std::shared_ptr<iroc_fleet_manager::srv::UploadFleetMissionSrv::Request>  &request,
                                                  const std::shared_ptr<iroc_fleet_manager::srv::UploadFleetMissionSrv::Response> &response) {
  RCLCPP_INFO(node_->get_logger(), " Received upload fleet mission request (type=%s).", request->type.c_str());

  {
    const auto state = fleet_state_.load();
    if (state == fleet_mission_state_t::EXECUTING || state == fleet_mission_state_t::PAUSED) {
      response->success = false;
      response->message = "Fleet mission is executing, cannot upload";
      RCLCPP_WARN(node_->get_logger(), " Upload rejected: %s", response->message.c_str());
      return true;
    }

    if (state == fleet_mission_state_t::STAGED) {
      response->success = false;
      response->message = "Mission already staged, stop or unload first";
      RCLCPP_WARN(node_->get_logger(), " Upload rejected: %s", response->message.c_str());
      return true;
    }
  }

  // Validate goal with planner and produce per-robot goals
  const auto [goal_result, mission_robots] = processGoalFromRequest(request->type, request->details, request->uuid);

  if (!goal_result.success) {
    response->success = false;
    response->message = goal_result.message;
    RCLCPP_WARN(node_->get_logger(), " Upload rejected: planner failed: %s", goal_result.message.c_str());
    return true;
  }

  // Upload to each robot (synchronous)
  const auto upload_results = uploadRobotMissions(mission_robots);

  std::vector<std::string>                              succeeded;
  std::vector<iroc_mission_handler::msg::MissionResult> robot_results_msg;
  bool                                                  all_success = true;

  for (const auto &[name, res] : upload_results) {
    iroc_mission_handler::msg::MissionResult mission_result;
    mission_result.name    = name;
    mission_result.success = res.success;
    mission_result.message = res.message;
    robot_results_msg.emplace_back(mission_result);

    if (res.success) {
      succeeded.push_back(name);
    } else {
      all_success = false;
    }
  }

  if (!all_success) {
    rollbackUpload(succeeded);
    response->success       = false;
    response->message       = "Upload failed on one or more robots";
    response->robot_results = robot_results_msg;
    RCLCPP_WARN(node_->get_logger(), " Upload failed, rolled back.");
    return true;
  }

  // Commit staged mission
  {
    std::scoped_lock lk(staged_mission_mtx_);
    staged_mission_robots_ = mission_robots;
    staged_mission_uuid_   = request->uuid;
  }
  updateFleetState(fleet_mission_state_t::STAGED);

  response->success       = true;
  response->message       = "Mission uploaded to all robots successfully";
  response->robot_results = robot_results_msg;
  RCLCPP_INFO(node_->get_logger(), " Mission uploaded successfully to %zu robots.", mission_robots.size());
  return true;
}

bool IROCFleetManager::unloadFleetMissionCallback(const std::shared_ptr<iroc_fleet_manager::srv::UnloadFleetMissionSrv::Request> & /*request*/,
                                                  const std::shared_ptr<iroc_fleet_manager::srv::UnloadFleetMissionSrv::Response> &response) {
  RCLCPP_INFO(node_->get_logger(), " Received unload fleet mission request.");

  {
    const auto state = fleet_state_.load();
    if (state == fleet_mission_state_t::EXECUTING || state == fleet_mission_state_t::PAUSED) {
      response->success = false;
      response->message = "Fleet mission is executing, cannot unload";
      RCLCPP_WARN(node_->get_logger(), " Unload rejected: %s", response->message.c_str());
      return true;
    }

    if (state != fleet_mission_state_t::STAGED) {
      response->success = false;
      response->message = "No staged mission to unload";
      RCLCPP_WARN(node_->get_logger(), " Unload rejected: %s", response->message.c_str());
      return true;
    }
  }

  std::vector<std::string> robots_to_unload;
  robots_to_unload.reserve(staged_mission_robots_.size());
  {
    std::scoped_lock lk(staged_mission_mtx_);
    for (const auto &robot_goal : staged_mission_robots_) {
      robots_to_unload.push_back(robot_goal.name);
    }
  }
  auto rollback_results = rollbackUpload(robots_to_unload);

  std::vector<iroc_mission_handler::msg::MissionResult> robot_results_msg;
  for (const auto &[name, res] : rollback_results) {
    iroc_mission_handler::msg::MissionResult mission_result;
    mission_result.name    = name;
    mission_result.success = res.success;
    mission_result.message = res.message;
    robot_results_msg.emplace_back(mission_result);
  }
  response->robot_results = robot_results_msg;

  if (std::all_of(rollback_results.begin(), rollback_results.end(), [](const auto &pair) { return pair.second.success; })) {
    {
      std::scoped_lock lk(staged_mission_mtx_);
      staged_mission_robots_.clear();
      staged_mission_uuid_.clear();
    }
    updateFleetState(fleet_mission_state_t::IDLE);

    response->success = true;
    response->message = "Mission unloaded from all robots successfully";
    RCLCPP_INFO(node_->get_logger(), " ission unloaded successfully from all robots.");
  } else {
    std::scoped_lock lk(staged_mission_mtx_);
    for (const auto &[name, _] : rollback_results) {
      auto it = std::find_if(staged_mission_robots_.begin(), staged_mission_robots_.end(), [&name](const auto &robot_goal) { return robot_goal.name == name; });
      if (it != staged_mission_robots_.end()) {
        staged_mission_robots_.erase(it);
      }
    }

    response->success = false;
    response->message = "Mission unload failed on one or more robots";
    RCLCPP_WARN(node_->get_logger(), "Unload failed on one or more robots.");
  }

  return true;
}

/*!
 * Aggregates the feedback status message from the robots feedback.
 *
 */

std::shared_ptr<Mission::Feedback>
IROCFleetManager::processAggregatedFeedbackInfo(const std::vector<iroc_mission_handler::msg::MissionFeedback> &robot_feedbacks) const {

  Mission::Feedback feedback;
  // FeedbackType action_server_feedback;
  std::vector<std::string> robots_msg;
  std::vector<double>      robots_progress;

  if (robot_feedbacks.empty()) {
    feedback.info.progress = 0.0;
    feedback.info.message  = "No robot feedback available";
    feedback.info.state    = iroc_fleet_manager::msg::WaypointMissionInfo::STATE_INVALID;
    return std::make_shared<Mission::Feedback>(feedback);
  }

  for (const auto &rbf : robot_feedbacks) {
    robots_msg.emplace_back(rbf.message);
    robots_progress.emplace_back(rbf.mission_progress);
  }

  // Get average of active robots progress for the general progress
  auto mission_progress = std::accumulate(robots_progress.begin(), robots_progress.end(), 0.0) / robots_progress.size();

  // Checks if ALL messages are exactly "MISSION_LOADED"
  auto [message, state] = processFeedbackMsg();

  feedback.info.progress        = mission_progress;
  feedback.info.message         = message;
  feedback.info.state           = state;
  feedback.info.robot_feedbacks = robot_feedbacks;

  return std::make_shared<Mission::Feedback>(feedback);
}

/*!
 * Obtains the feedback from each robot to provide a status for the general
 * mission.
 *
 */

std::tuple<std::string, std::string> IROCFleetManager::processFeedbackMsg() const {
  using RobotMissionInfo = iroc_fleet_manager::msg::WaypointMissionInfo;

  // Robot mission equivalent states for the general mission state
  static const std::set<std::string> loaded_states    = {"", "MISSION_LOADED"};
  static const std::set<std::string> executing_states = {"TAKEOFF", "EXECUTING", "EXECUTING_SUBTASK"};
  static const std::set<std::string> finishing_states = {"FINISHED", "RTH", "LAND"};
  static const std::set<std::string> paused_states    = {"PAUSED", "PAUSED_DUE_TO_RC_MODE"};

  size_t n_loaded = 0, n_executing = 0, n_finishing = 0, n_paused = 0, n_idle = 0, n_unknown = 0;
  for (const auto &handler : fleet_mission_handlers_.handlers) {
    const auto &msg = handler.current_feedback.robot_feedback.message;
    if (loaded_states.count(msg)) {
      n_loaded++;
    } else if (executing_states.count(msg)) {
      n_executing++;
    } else if (finishing_states.count(msg)) {
      n_finishing++;
    } else if (paused_states.count(msg)) {
      n_paused++;
    } else if (msg == "IDLE") {
      n_idle++;
    } else {
      n_unknown++;
    }
  }
  const size_t n_robots = fleet_mission_handlers_.handlers.size();

  if (n_idle > 0)
    return std::make_tuple("One robot is idle, check mission_manager", RobotMissionInfo::STATE_ERROR);

  if (n_unknown > 0)
    return std::make_tuple("Not defined message", RobotMissionInfo::STATE_INVALID);

  if (n_loaded == n_robots)
    return std::make_tuple("All missions loaded", RobotMissionInfo::STATE_TRAJECTORIES_LOADED);

  if (n_paused == n_robots)
    return std::make_tuple("All robots paused", RobotMissionInfo::STATE_PAUSED);

  if (n_finishing == n_robots)
    return std::make_tuple("Robots finishing the mission", RobotMissionInfo::STATE_EXECUTING);

  if (n_paused > 0 && n_executing == 0)
    return std::make_tuple("Robots paused", RobotMissionInfo::STATE_PAUSED);

  return std::make_tuple("Robots executing mission", RobotMissionInfo::STATE_EXECUTING);
}

/*!
 * Helper method to obtain a robot handler
 *
 */
IROCFleetManager::robot_mission_handler_t *IROCFleetManager::findRobotHandler(const std::string        &robot_name,
                                                                              fleet_mission_handlers_t &fleet_mission_handlers) const {
  for (auto &rh : fleet_mission_handlers.handlers) {
    if (rh.robot_name == robot_name)
      return &rh;
  }
  RCLCPP_WARN(node_->get_logger(), " Robot handler not found!");
  return nullptr;
}

/*!
 * Cancel the mission for all the robots in the current active mission.
 *
 * Workflow:
 * 1. Aborts the active mission for all robots.
 * 2. Cancelling is skipped if the mission robot was already done (got a result
 * already).
 *
 */
void IROCFleetManager::cancelRobotClients() {

  RCLCPP_INFO(node_->get_logger(), " Canceling robot clients...");
  std::scoped_lock lock(fleet_mission_handlers_.mtx);

  for (auto &handler : fleet_mission_handlers_.handlers) {
    if (handler.current_goal_handle && !handler.got_result) {
      RCLCPP_INFO(node_->get_logger(), "Canceling goal for robot '%s'", handler.robot_name.c_str());

      auto cancel_callback = [this, robot_name = handler.robot_name](std::shared_ptr<rclcpp_action::Client<RobotMission>::CancelResponse> response) {
        if (response->return_code == action_msgs::srv::CancelGoal::Response::ERROR_NONE) {
          RCLCPP_INFO(node_->get_logger(), "Cancel accepted for robot '%s'", robot_name.c_str());
        } else {
          RCLCPP_WARN(node_->get_logger(), "Cancel rejected for robot '%s'", robot_name.c_str());
        }
      };

      // Send the cancel request
      handler.action_client_ptr->async_cancel_goal(handler.current_goal_handle, cancel_callback);
    }
  }
}

template <typename ServiceType>
result_t IROCFleetManager::callService(mrs_lib::ServiceClientHandler<ServiceType> &sc, const std::shared_ptr<typename ServiceType::Request> &request) {
  return iroc_common::callService(sc, request, node_->get_logger(), clock_);
}

} // namespace iroc_fleet_manager
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(iroc_fleet_manager::IROCFleetManager)
