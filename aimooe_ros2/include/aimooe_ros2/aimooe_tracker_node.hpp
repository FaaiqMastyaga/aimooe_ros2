#ifndef AIMOOE_ROS2__AIMOOE_TRACKER_NODE_HPP_
#define AIMOOE_ROS2__AIMOOE_TRACKER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <std_srvs/srv/trigger.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

// Custom Messages
#include "aimooe_msgs/msg/tool.hpp"
#include "aimooe_msgs/msg/tool_array.hpp"

// Custom Services
#include "aimooe_msgs/action/tool_creation.hpp"
#include "aimooe_msgs/action/self_calibration.hpp"
#include "aimooe_msgs/action/tip_calibration.hpp"
#include "aimooe_msgs/action/tip_pivot.hpp"

#include "aimooe_core/aimooe_tracker.hpp"

#include <memory>
#include <string>
#include <vector>

#include <thread>
#include <mutex>
#include <atomic>
#include <csignal>
#include <cstdlib>
#include <cstdio>
#include <filesystem>
#include <algorithm>
#include <chrono>
#include <optional>

namespace aimooe_ros2
{

enum class SystemState {
    IDLE,               // Camera is disconnected intentionally
    CONNECTING,         // Trying to establish.recover connection
    TRACKING,           // Broadcasting tool trasnform
    TOOL_CREATING,      // Running tool registration
    SELF_CALIBRATING,   // Running self calibration
    TIP_CALIBRATING,    // Running tip calibration
    PIVOT_CALIBRATING,  // Running pivot calibration
};

// Stream health counters for one stats window (only touched by the tracking thread)
struct StreamStats {
    std::chrono::steady_clock::time_point window_start{};
    uint64_t reads{0};              // Completed find_valid_tools() calls
    uint64_t new_frames{0};         // Reads that returned a camera frame ID not seen before
    uint64_t duplicate_frames{0};   // Reads that returned the same frame ID as the previous read
    uint64_t skipped_frames{0};     // Camera frame IDs that were never read (gaps in the ID sequence)
    uint64_t retried_reads{0};      // Reads where the SDK reported "no new frame" and had to retry
    uint64_t slow_reads{0};         // Reads slower than stall_warn_ms
    uint64_t errors{0};             // Reads that returned an error code
    double read_ms_sum{0.0};
    double read_ms_max{0.0};
    double fetch_ms_sum{0.0};
    double find_ms_sum{0.0};
    uint64_t marker_sum{0};
};

class AimooeTrackerNode : public rclcpp::Node
{
public:
    AimooeTrackerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~AimooeTrackerNode() override;

private:
    bool initialize_tracker();

    // High Speed Loop
    void tracking_loop();

    // Stream monitoring
    void record_read(aimooe_core::ReturnCode code, double read_ms, size_t tool_count);
    void log_stream_stats(std::chrono::steady_clock::time_point now);
    void check_stalled_read();   // Watchdog timer callback

    // Read pacing
    void schedule_next_read(std::chrono::steady_clock::time_point read_end);
    void reset_read_pacing();
    void log_leaked_sockets();

    // Service Callbacks
    void handle_connect(const std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void handle_disconnect(const std::shared_ptr<std_srvs::srv::Trigger::Request> request, std::shared_ptr<std_srvs::srv::Trigger::Response> response);

    // Action Callbacks
    // Tool Creation
    rclcpp_action::GoalResponse handle_tool_create_goal(const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const aimooe_msgs::action::ToolCreation::Goal> goal);
    rclcpp_action::CancelResponse handle_tool_create_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::ToolCreation>> goal_handle);
    void handle_tool_create_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::ToolCreation>> goal_handle);
    void execute_tool_create_action(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::ToolCreation>> goal_handle);

    // Self Calibration
    rclcpp_action::GoalResponse handle_self_calib_goal(const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const aimooe_msgs::action::SelfCalibration::Goal> goal);
    rclcpp_action::CancelResponse handle_self_calib_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::SelfCalibration>> goal_handle);
    void handle_self_calib_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::SelfCalibration>> goal_handle);
    void execute_self_calib_action(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::SelfCalibration>> goal_handle);

    // Tip Calibration
    rclcpp_action::GoalResponse handle_tip_calib_goal(const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const aimooe_msgs::action::TipCalibration::Goal> goal);
    rclcpp_action::CancelResponse handle_tip_calib_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::TipCalibration>> goal_handle);
    void handle_tip_calib_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::TipCalibration>> goal_handle);
    void execute_tip_calib_action(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::TipCalibration>> goal_handle);

    // Tip Pivot
    rclcpp_action::GoalResponse handle_tip_pivot_goal(const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const aimooe_msgs::action::TipPivot::Goal> goal);
    rclcpp_action::CancelResponse handle_tip_pivot_cancel(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::TipPivot>> goal_handle);
    void handle_tip_pivot_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::TipPivot>> goal_handle);
    void execute_tip_pivot_action(const std::shared_ptr<rclcpp_action::ServerGoalHandle<aimooe_msgs::action::TipPivot>> goal_handle);

    // Core Components
    std::unique_ptr<aimooe_core::AimooeTracker> tracker_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    
    // Parameters
    std::string tracking_frame_;
    std::string connection_type_;
    std::string camera_ip_;
    std::string tools_dir_;
    std::vector<std::string> tools_to_track_;
    int min_match_points_;
    double stall_warn_ms_;      // Warn about any single camera read slower than this
    double no_frame_warn_ms_;   // Watchdog: warn while a camera read has been blocked longer than this
    double stats_period_s_;     // Period of the stream statistics log line (0 disables it)
    bool pace_reads_;           // Wait until the next frame is nearly due before reading the camera
    double pace_lead_ms_;       // How long before the predicted next frame to start the read

    // Read Pacing (only touched by the tracking thread)
    // The SDK read asks the camera again and again until a new frame exists. Reading right
    // after a frame made it ask ~11 times per frame, which loads the camera for every client.
    double frame_period_ms_{0.0};                              // Measured camera frame period; 0 = not known yet
    std::optional<unsigned int> pace_frame_id_;                // Frame ID of the last new frame
    std::chrono::steady_clock::time_point pace_frame_time_{};  // When that frame arrived
    std::chrono::steady_clock::time_point next_read_time_{};   // Do not start the next read before this

    // State Variables
    rclcpp::Time last_reconnect_time_;

    // Stream Monitoring
    StreamStats stream_stats_;
    std::optional<unsigned int> last_frame_id_;
    std::atomic<int64_t> read_started_ns_{0};   // steady_clock ns when the current camera read began; 0 when idle
    rclcpp::CallbackGroup::SharedPtr watchdog_group_;   // Must be owned here: the node only keeps a weak reference
    rclcpp::TimerBase::SharedPtr watchdog_timer_;

    // Multithreading Variables
    std::atomic<SystemState> current_state_{SystemState::IDLE};
    std::atomic<bool> running_{true};   // Used to safely stop the thread on shutdown
    std::mutex api_mutex_;
    std::thread tracking_thread_;

    // --- Publishers 
    rclcpp::Publisher<aimooe_msgs::msg::ToolArray>::SharedPtr tool_info_pub_;

    // --- Services ---
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_connect_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_disconnect_;

    // --- Action Servers ---
    rclcpp_action::Server<aimooe_msgs::action::ToolCreation>::SharedPtr action_tool_create_;
    rclcpp_action::Server<aimooe_msgs::action::SelfCalibration>::SharedPtr action_self_calib_;
    rclcpp_action::Server<aimooe_msgs::action::TipCalibration>::SharedPtr action_tip_calib_;
    rclcpp_action::Server<aimooe_msgs::action::TipPivot>::SharedPtr action_tip_pivot_;
};

} // namespace aimooe_ros2

#endif // AIMOOE_ROS2__AIMOOE_TRACKER_NODE_HPP_