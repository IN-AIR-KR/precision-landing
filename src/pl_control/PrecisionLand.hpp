#pragma once
#include <Eigen/Geometry>
#include <chrono>
#include <optional>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/odometry/attitude.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include <px4_ros2/control/setpoint_types/experimental/trajectory.hpp>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <pl_msgs/msg/target_observation.hpp>
#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <vector>
#include "ContinuousCondition.hpp"
#include "HorizontalGains.hpp"
#include "TimedVehicleState.hpp"
#include "DelayedTargetFilter.hpp"

class PrecisionLand : public px4_ros2::ModeBase
{
public:
	explicit PrecisionLand(rclcpp::Node& node);

	void targetObservationCallback(const pl_msgs::msg::TargetObservation::SharedPtr msg);
	void vehicleLandDetectedCallback(const px4_msgs::msg::VehicleLandDetected::SharedPtr msg);

	// See ModeBasep
	void onActivate() override;
	void onDeactivate() override;
	void updateSetpoint(float dt_s) override;

private:
	struct ArucoTag {
		// Initialize position with NaN values directly in the struct
		Eigen::Vector3d position = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
		Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
		rclcpp::Time timestamp{0};

		bool valid() { return timestamp.nanoseconds() > 0; };
	};

	void loadParameters();
	using Trigger = std_srvs::srv::Trigger;
	using SteadyClock = std::chrono::steady_clock;
	void setupStartService();
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr _monitor_pub;
	rclcpp::TimerBase::SharedPtr _monitor_timer;
	void respondStart(bool success, const std::string& message);
	rclcpp::Service<Trigger>::SharedPtr _start_service;
	rclcpp::TimerBase::SharedPtr _start_timer;
	rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr _command_pub;
	rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr _ack_sub;
	rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr _status_sub;
	px4_msgs::msg::VehicleStatus _status{};
	SteadyClock::time_point _status_received{}, _land_received{}, _start_deadline{};
	std::vector<std::shared_ptr<rmw_request_id_t>> _start_requests;


	ArucoTag getTagWorld(const ArucoTag& tag, const TimedVehiclePose& vehicle_pose);
	void recordClock();
	std::optional<int64_t> sampleStamp(uint64_t timestamp_us);
	void resetTemporalEstimator();
	void processObservations();
	void publishTargetEstimate();

	// Target Kalman filter: constant-velocity model of the (possibly moving) landing target in the
	// world/NED frame. predictTarget() runs every control tick regardless of detections, so the
	// estimate keeps advancing smoothly through brief gaps where the tag isn't visible.
	// correctTarget() runs whenever a new /pl/target_observation detection arrives.
	void predictTarget(float dt_s);

	Eigen::Vector2f calculateVelocitySetpointXY(float dt_s);
	bool checkTargetTimeout();
	bool horizontalAlignmentReached(const Eigen::Vector2f& target) const;

	enum class State {
		IDLE,
		ALIGN, 	// Positioning over landing target while maintaining altitude
		APPROACH, 	// Stay over landing target while descending
		FINISHED,
		ABORTED
	};

	void switchToState(State state);
	std::string stateName(State state);

	// ros2
	rclcpp::Node& _node;
	rclcpp::Subscription<pl_msgs::msg::TargetObservation>::SharedPtr _target_observation_sub;
	rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr _vehicle_land_detected_sub;
	rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr _target_pose_world_pub;

	// px4_ros2_cpp
	std::shared_ptr<px4_ros2::OdometryLocalPosition> _vehicle_local_position;
	std::shared_ptr<px4_ros2::OdometryAttitude> _vehicle_attitude;
	std::shared_ptr<px4_ros2::TrajectorySetpointType> _trajectory_setpoint;

	// Data
	State _state = State::IDLE;
	std::optional<Eigen::Vector3f> _hold_position;
	std::optional<int64_t> _first_detection_stamp_ns;
	std::optional<int64_t> _last_observation_stamp_ns;
	std::optional<rclcpp::Time> _last_detection;
	ContinuousCondition _align_stability;
	SampleClock _sample_clock;
	VehicleStateHistory _vehicle_history;
	rclcpp::Clock _system_clock{RCL_SYSTEM_TIME};
	rclcpp::TimerBase::SharedPtr _clock_timer;
	std::deque<pl_msgs::msg::TargetObservation::SharedPtr> _pending_observations;
	std::optional<int64_t> _last_queued_stamp_ns;
	std::optional<std::pair<uint8_t, uint8_t>> _position_reset;
	std::optional<uint8_t> _attitude_reset;
	int64_t _activation_stamp_ns = 0;
	int64_t _history_ns = 2'000'000'000LL;
	bool _param_target_delayed_update = true;
	bool _px4_samples_use_ros_clock = false;
	uint64_t _accepted_observations = 0, _dropped_observations = 0;

	ArucoTag _tag;
	float _approach_altitude = {};
	Eigen::Affine3d _camera_transform = Eigen::Affine3d::Identity();

	// Target Kalman filter state (world/NED frame): position + velocity, and their covariance.
	// State vector order is [px, py, pz, vx, vy, vz].
	Eigen::Vector3d _target_position = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
	Eigen::Vector3d _target_velocity = Eigen::Vector3d::Zero();
	DelayedTargetFilter _target_filter;
	bool _target_initialized = false;
	std::optional<Eigen::Vector3d> _used_target_frd;

	// Land detection
	bool _land_detected = false;
	bool _target_lost_prev = true;

	// Parameters
	float _param_descent_vel = {};
	Eigen::Vector2f _param_vel_p_gain = Eigen::Vector2f::Zero();
	Eigen::Vector2f _param_vel_i_gain = Eigen::Vector2f::Zero();
	Eigen::Vector2f _param_vel_d_gain = Eigen::Vector2f::Zero();
	float _param_max_velocity = {};
	float _param_target_timeout = {};
	float _param_delta_position = {};
	float _param_delta_velocity = {};
	float _param_align_stable_duration = {};
	float _param_align_max_tilt_deg = {};
	float _param_target_accel_noise = {};
	float _param_target_pos_noise = {};

	Eigen::Vector2f _xy_integral_velocity = Eigen::Vector2f::Zero();
};
