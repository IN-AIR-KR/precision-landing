#include "PrecisionLand.hpp"
#include "CameraExtrinsics.hpp"
#include <px4_ros2/utils/message_version.hpp>

#include <px4_ros2/components/node_with_mode.hpp>
#include <px4_ros2/utils/geometry.hpp>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <stdexcept>

static const std::string kModeName = "PrecisionLandCustom";
static const bool kEnableDebugOutput = true;
static constexpr int64_t kDetectionConfirmTimeNs = 300'000'000;
static constexpr int64_t kDetectionMaxGapNs = 200'000'000;

using namespace px4_ros2::literals;

PrecisionLand::PrecisionLand(rclcpp::Node& node)
	: ModeBase(node, kModeName)
	, _node(node)
{

	_trajectory_setpoint = std::make_shared<px4_ros2::TrajectorySetpointType>(*this);

	_vehicle_local_position = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);

	_vehicle_attitude = std::make_shared<px4_ros2::OdometryAttitude>(*this);

	_target_observation_sub = _node.create_subscription<pl_msgs::msg::TargetObservation>("/pl/target_observation",
			   rclcpp::QoS(1).best_effort(), std::bind(&PrecisionLand::targetObservationCallback, this, std::placeholders::_1));

	_vehicle_land_detected_sub = _node.create_subscription<px4_msgs::msg::VehicleLandDetected>("/fmu/out/vehicle_land_detected",
				     rclcpp::QoS(1).best_effort(), std::bind(&PrecisionLand::vehicleLandDetectedCallback, this, std::placeholders::_1));

	_target_pose_world_pub = _node.create_publisher<geometry_msgs::msg::PoseStamped>("/pl/target_pose_world", rclcpp::QoS(1).best_effort());

	loadParameters();
	_clock_timer = _node.create_wall_timer(std::chrono::milliseconds(10), [this]() { recordClock(); });
	_vehicle_local_position->onUpdate([this](const px4_msgs::msg::VehicleLocalPosition& msg) {
		recordClock();
		const auto counters = std::make_pair(msg.xy_reset_counter, msg.z_reset_counter);
		if (_position_reset && *_position_reset != counters) resetTemporalEstimator();
		_position_reset = counters;
		const auto stamp = sampleStamp(msg.timestamp_sample);
		if (stamp && msg.xy_valid && msg.z_valid) _vehicle_history.position(*stamp, {msg.x, msg.y, msg.z});
		processObservations();
	});
	_vehicle_attitude->onUpdate([this](const px4_msgs::msg::VehicleAttitude& msg) {
		recordClock();
		if (_attitude_reset && *_attitude_reset != msg.quat_reset_counter) resetTemporalEstimator();
		_attitude_reset = msg.quat_reset_counter;
		const auto stamp = sampleStamp(msg.timestamp_sample);
		if (stamp) _vehicle_history.attitude(*stamp, {msg.q[0], msg.q[1], msg.q[2], msg.q[3]});
		processObservations();
	});

	modeRequirements().manual_control = false;
	setupStartService();
    _monitor_pub = _node.create_publisher<std_msgs::msg::String>("/pl/control/status", rclcpp::QoS(1).best_effort());
    _monitor_timer = _node.create_wall_timer(std::chrono::milliseconds(100), [this]() {
        if (!_monitor_pub->get_subscription_count()) { return; }
        std_msgs::msg::String message;
        message.data = "{\"ros_time_ns\":" + std::to_string(_node.now().nanoseconds()) +
            ",\"state\":\"" + stateName(_state) + "\",\"active\":" +
            (isActive() ? "true" : "false") + ",\"target_lost\":" +
            (checkTargetTimeout() ? "true" : "false") + ",\"mode_id\":" + std::to_string(id()) + ",\"kf_target_frd_m\":";
        if (isActive() && _used_target_frd) {
            const auto& position = *_used_target_frd;
            message.data += "[" + std::to_string(position.x()) + "," +
                std::to_string(position.y()) + "," + std::to_string(position.z()) + "]";
        } else {
            message.data += "null";
        }
        message.data += ",\"px4_sample_clock\":\"" + std::string(_px4_samples_use_ros_clock ? "ros" : "system") +
            "\",\"clock_ready\":" + (_vehicle_history.receivedThrough(_node.now().nanoseconds()-kDetectionMaxGapNs) ? "true" : "false") +
            ",\"estimator\":\"" + std::string(_param_target_delayed_update ? "delayed_kf" : "capture_time_kf") +
            "\",\"accepted_observations\":" + std::to_string(_accepted_observations) +
            ",\"dropped_observations\":" + std::to_string(_dropped_observations) +
            ",\"pending_observations\":" + std::to_string(_pending_observations.size()) + ",\"kf_velocity_ned_mps\":";
        if (isActive() && _target_initialized) {
            message.data += "[" + std::to_string(_target_velocity.x()) + "," + std::to_string(_target_velocity.y()) +
                "," + std::to_string(_target_velocity.z()) + "]";
            const auto& residual = _target_filter.innovation();
            message.data += ",\"kf_innovation_m\":[" + std::to_string(residual.x()) + "," +
                std::to_string(residual.y()) + "," + std::to_string(residual.z()) + "]";
        } else message.data += "null";
        if (_tag.valid()) message.data += ",\"measurement_age_s\":" +
            std::to_string((_node.now()-_tag.timestamp).seconds());
        message.data += "}";
        _monitor_pub->publish(message);
    });
}

// Deferred service responses keep the single ROS executor free to receive
// PX4 status/acknowledgements and run the landing controller while we wait.
void PrecisionLand::setupStartService()
{
    using Status = px4_msgs::msg::VehicleStatus;
    using Command = px4_msgs::msg::VehicleCommand;
    using Ack = px4_msgs::msg::VehicleCommandAck;
    _command_pub = _node.create_publisher<Command>(
        "/fmu/in/vehicle_command" + px4_ros2::getMessageNameVersion<Command>(), 10);
    _status_sub = _node.create_subscription<Status>(
        "/fmu/out/vehicle_status" + px4_ros2::getMessageNameVersion<Status>(), rclcpp::QoS(1).best_effort(),
        [this](Status::SharedPtr msg) { _status = *msg; _status_received = SteadyClock::now(); });
    _ack_sub = _node.create_subscription<Ack>(
        "/fmu/out/vehicle_command_ack" + px4_ros2::getMessageNameVersion<Ack>(), rclcpp::QoS(10).best_effort(),
        [this](Ack::SharedPtr msg) {
            if (!_start_requests.empty() && msg->command == Command::VEHICLE_CMD_SET_NAV_STATE &&
                msg->target_system == 255 && msg->target_component == 191 &&
                msg->result != Ack::VEHICLE_CMD_RESULT_ACCEPTED && msg->result != Ack::VEHICLE_CMD_RESULT_IN_PROGRESS) {
                respondStart(false, "PX4 rejected mode request: result=" + std::to_string(msg->result));
            }
        });
    _start_service = _node.create_service<Trigger>("/pl/start_landing",
        [this](std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Trigger::Request>) {
            auto reply = [this, &header](bool success, const std::string& message) {
                Trigger::Response response; response.success = success; response.message = message + "; mode=" + std::to_string(id());
                _start_service->send_response(*header, response);
            };
            const auto now = SteadyClock::now();
            if (id() == kModeIDInvalid) { reply(false, "Mode is not registered"); return; }
            if (now - _status_received > std::chrono::seconds(2) || now - _land_received > std::chrono::seconds(2) ||
                !_vehicle_local_position->positionXYValid() || !_vehicle_local_position->positionZValid()) {
                reply(false, "Missing or stale vehicle state"); return;
            }
            if (_status.arming_state != Status::ARMING_STATE_ARMED || _land_detected) {
                reply(false, "Vehicle must already be armed and airborne"); return;
            }
            if (_status.nav_state == id() && isActive()) { reply(true, "Already active"); return; }
            if (!_vehicle_history.receivedThrough(_node.now().nanoseconds()-kDetectionMaxGapNs)) {
                reply(false, "PX4 sample timestamps do not match the ROS clock, or telemetry is stale"); return;
            }
            _start_requests.push_back(header);
            if (_start_requests.size() > 1) { return; }
            Command command{};
            command.command = Command::VEHICLE_CMD_SET_NAV_STATE;
            command.param1 = id();
            command.target_system = _status.system_id;
            command.target_component = _status.component_id;
            command.source_system = 255; command.source_component = 191; command.from_external = true;
            _start_deadline = now + std::chrono::seconds(5);
            _command_pub->publish(command);
        });
    _start_timer = _node.create_wall_timer(std::chrono::milliseconds(50), [this]() {
        if (_start_requests.empty()) { return; }
        const auto now = SteadyClock::now();
        if (now - _status_received < std::chrono::seconds(2) && _status.nav_state == id() && isActive()) {
            respondStart(true, "Activated: mode=" + std::to_string(id()));
        } else if (now >= _start_deadline) {
            respondStart(false, "Timed out waiting for PX4 mode activation");
        }
    });
}

void PrecisionLand::respondStart(bool success, const std::string& message)
{
    Trigger::Response response; response.success = success; response.message = message;
    for (const auto& header : _start_requests) { _start_service->send_response(*header, response); }
    _start_requests.clear();
}

void PrecisionLand::loadParameters()
{
	// Defaults reproduce the original downward-camera transform exactly in meaning.
	const auto camera_position = _node.declare_parameter<std::vector<double>>(
		"camera_position_body", {0.0, 0.0, -0.1});
	const auto camera_orientation = _node.declare_parameter<std::vector<double>>(
		"camera_orientation_body", {0.7071067811865476, 0.0, 0.0, 0.7071067811865476});
	_camera_transform = cameraExtrinsics(camera_position, camera_orientation);

	_node.declare_parameter<float>("descent_vel", 1.0);
	// Legacy common gains remain defaults for older launch/config files.
	const float common_p = _node.declare_parameter<float>("vel_p_gain", 1.5);
	const float common_i = _node.declare_parameter<float>("vel_i_gain", 0.0);
	const float common_d = _node.declare_parameter<float>("vel_d_gain", 0.0);
	for (int axis = 0; axis < 2; ++axis) {
		const std::string prefix = axis == 0 ? "pitch_" : "roll_";
		_param_vel_p_gain(axis) = _node.declare_parameter<float>(prefix + "vel_p_gain", common_p);
		_param_vel_i_gain(axis) = _node.declare_parameter<float>(prefix + "vel_i_gain", common_i);
		_param_vel_d_gain(axis) = _node.declare_parameter<float>(prefix + "vel_d_gain", common_d);
	}
	if (!_param_vel_p_gain.allFinite() || !_param_vel_i_gain.allFinite() || !_param_vel_d_gain.allFinite() ||
	    (_param_vel_p_gain.array() < 0).any() || (_param_vel_i_gain.array() < 0).any() ||
	    (_param_vel_d_gain.array() < 0).any()) {
		throw std::invalid_argument("Horizontal PID gains must be finite and nonnegative");
	}
	_node.declare_parameter<float>("max_velocity", 3.0);
	_node.declare_parameter<float>("target_timeout", 3.0);
	_node.declare_parameter<float>("delta_position", 0.25);
	_node.declare_parameter<float>("delta_velocity", 0.25);
	_param_align_stable_duration = _node.declare_parameter<float>("align_stable_duration_s", 0.8);
	_param_align_max_tilt_deg = _node.declare_parameter<float>("align_max_tilt_deg", 15.0);
	if (!std::isfinite(_param_align_stable_duration) || _param_align_stable_duration <= 0.0f ||
	    !std::isfinite(_param_align_max_tilt_deg) || _param_align_max_tilt_deg <= 0.0f ||
	    _param_align_max_tilt_deg >= 90.0f) {
		throw std::invalid_argument("ALIGN requires positive stable duration and max tilt in (0, 90) degrees");
	}
	_node.declare_parameter<float>("target_accel_noise", 1.0);
	_node.declare_parameter<float>("target_pos_noise", 0.1);

	_node.get_parameter("descent_vel", _param_descent_vel);
	_node.get_parameter("max_velocity", _param_max_velocity);
	_node.get_parameter("target_timeout", _param_target_timeout);
	_node.get_parameter("delta_position", _param_delta_position);
	_node.get_parameter("delta_velocity", _param_delta_velocity);
	_node.get_parameter("target_accel_noise", _param_target_accel_noise);
	_node.get_parameter("target_pos_noise", _param_target_pos_noise);
	const double history_s = _node.declare_parameter<double>("target_history_s", 2.0);
	if (!std::isfinite(history_s) || history_s < 0.2 || history_s > 10.0)
		throw std::invalid_argument("target_history_s must be in [0.2, 10.0]");
	_history_ns = static_cast<int64_t>(std::llround(history_s * 1e9));
	_vehicle_history.setDuration(_history_ns);
	_param_target_delayed_update = _node.declare_parameter<bool>("target_delayed_update", true);
	const auto sample_clock = _node.declare_parameter<std::string>("px4_sample_clock", "system");
	if (sample_clock != "system" && sample_clock != "ros")
		throw std::invalid_argument("px4_sample_clock must be system or ros");
	_px4_samples_use_ros_clock = sample_clock == "ros";
	if (_px4_samples_use_ros_clock && !_node.get_parameter("use_sim_time").as_bool())
		throw std::invalid_argument("px4_sample_clock=ros requires use_sim_time and UXRCE_DDS_SYNCT=0");
	_target_filter.configure(_param_target_accel_noise, _param_target_pos_noise, _history_ns, _param_target_delayed_update);

	RCLCPP_INFO(_node.get_logger(), "descent_vel: %f", _param_descent_vel);
	RCLCPP_INFO(_node.get_logger(), "Pitch PID: %.3f %.3f %.3f; Roll PID: %.3f %.3f %.3f",
		_param_vel_p_gain.x(), _param_vel_i_gain.x(), _param_vel_d_gain.x(),
		_param_vel_p_gain.y(), _param_vel_i_gain.y(), _param_vel_d_gain.y());
}

void PrecisionLand::vehicleLandDetectedCallback(const px4_msgs::msg::VehicleLandDetected::SharedPtr msg)
{
	_land_detected = msg->landed;
	_land_received = SteadyClock::now();
}

void PrecisionLand::recordClock()
{
    if (_sample_clock.record(_system_clock.now().nanoseconds(), _node.now().nanoseconds())) {
        resetTemporalEstimator();
        RCLCPP_WARN(_node.get_logger(), "Clock moved backwards; cleared vehicle history and delayed KF");
    }
}

std::optional<int64_t> PrecisionLand::sampleStamp(uint64_t timestamp_us)
{
    if (_px4_samples_use_ros_clock) {
        return rosSampleStamp(timestamp_us, _node.now().nanoseconds(), _history_ns);
    }
    if (!timestamp_us || timestamp_us > static_cast<uint64_t>(INT64_MAX / 1000)) return {};
    const int64_t stamp_ns = static_cast<int64_t>(timestamp_us) * 1000;
    if (!_node.get_clock()->ros_time_is_active()) {
        const int64_t age_ns = _node.now().nanoseconds()-stamp_ns;
        if (age_ns < 0 || age_ns > _history_ns) return {};
        return stamp_ns;
    }
    return _sample_clock.toRos(stamp_ns);
}

void PrecisionLand::resetTemporalEstimator()
{
    _vehicle_history.clear();
    _target_filter.reset();
    _target_initialized = false;
    _target_position.setConstant(std::numeric_limits<double>::quiet_NaN());
    _target_velocity.setZero();
    _pending_observations.clear();
    _last_queued_stamp_ns.reset();
    _last_observation_stamp_ns.reset();
    _first_detection_stamp_ns.reset();
    _last_detection.reset();
    _tag = ArucoTag{};
    _used_target_frd.reset();
    _align_stability.reset();
}

void PrecisionLand::targetObservationCallback(const pl_msgs::msg::TargetObservation::SharedPtr msg)
{
    if (!isActive() || _state == State::ABORTED || _state == State::FINISHED) return;
    recordClock();
    const int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    const int64_t now_ns = _node.now().nanoseconds();
    if (stamp_ns < _activation_stamp_ns || stamp_ns > now_ns+kDetectionMaxGapNs || stamp_ns < now_ns-_history_ns ||
        (_last_queued_stamp_ns && stamp_ns <= *_last_queued_stamp_ns)) {
        ++_dropped_observations;
        return;
    }
    _last_queued_stamp_ns = stamp_ns;
    _pending_observations.push_back(msg);
    if (_pending_observations.size() > 256) { _pending_observations.pop_front(); ++_dropped_observations; }
    processObservations();
}

void PrecisionLand::processObservations()
{
    if (!isActive() || _state == State::ABORTED || _state == State::FINISHED) {
        _pending_observations.clear();
        return;
    }
    const auto now = _node.now();
    while (!_pending_observations.empty()) {
        const auto msg = _pending_observations.front();
        const int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
        if (stamp_ns > now.nanoseconds()) return; // /clock can arrive just after the image bridge.
        if (stamp_ns < now.nanoseconds()-_history_ns) {
            _pending_observations.pop_front(); ++_dropped_observations;
            _first_detection_stamp_ns.reset();
            continue;
        }
        // Wait for telemetry on both sides of capture time, rather than extrapolating
        // the most recent pose into the future or silently using receipt-time pose.
        const auto pose = msg->detected ? _vehicle_history.at(stamp_ns) : std::optional<TimedVehiclePose>{};
        if (msg->detected && !pose) {
            if (!_vehicle_history.receivedThrough(stamp_ns)) return;
            // Telemetry has passed this frame, but its bracket is invalid/missing.
            _pending_observations.pop_front(); ++_dropped_observations;
            _first_detection_stamp_ns.reset();
            continue;
        }
        _pending_observations.pop_front();
        if (_state == State::IDLE && _last_observation_stamp_ns &&
            stamp_ns-*_last_observation_stamp_ns > kDetectionMaxGapNs) _first_detection_stamp_ns.reset();
        _last_observation_stamp_ns = stamp_ns;
        if (!msg->detected) { _first_detection_stamp_ns.reset(); continue; }
        auto tag = ArucoTag{
            .position = {msg->pose.position.x, msg->pose.position.y, msg->pose.position.z},
            .orientation = {msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z},
            .timestamp = rclcpp::Time(stamp_ns, _node.get_clock()->get_clock_type()),
        };
        if (!tag.position.allFinite() || !tag.orientation.coeffs().allFinite() ||
            tag.orientation.squaredNorm() < 1e-12 || tag.position.z() <= 0.) {
            _first_detection_stamp_ns.reset(); ++_dropped_observations; continue;
        }
        const auto world_tag = getTagWorld(tag, *pose);
        if (!world_tag.position.allFinite() || !world_tag.orientation.coeffs().allFinite()) {
            _first_detection_stamp_ns.reset(); ++_dropped_observations; continue;
        }
        if (_state == State::IDLE && !_first_detection_stamp_ns) {
            _first_detection_stamp_ns = stamp_ns;
            _target_filter.reset();
        }
        if (!_target_filter.observe(stamp_ns, world_tag.position, now.nanoseconds())) {
            ++_dropped_observations; continue;
        }
        _last_detection = tag.timestamp;
        _tag = world_tag;
        ++_accepted_observations;
    }
}

PrecisionLand::ArucoTag PrecisionLand::getTagWorld(const ArucoTag& tag, const TimedVehiclePose& vehicle_pose)
{
    const Eigen::Affine3d drone_transform = Eigen::Translation3d(vehicle_pose.position) * vehicle_pose.attitude;
    const Eigen::Affine3d tag_transform = Eigen::Translation3d(tag.position) * tag.orientation.normalized();
    const Eigen::Affine3d world = drone_transform * _camera_transform * tag_transform;
    return ArucoTag{.position = world.translation(), .orientation = Eigen::Quaterniond(world.rotation()), .timestamp = tag.timestamp};
}

void PrecisionLand::predictTarget(float dt_s)
{
    (void)dt_s; // Absolute ROS time prevents double prediction when a correction replays history.
    _target_filter.advanceTo(_node.now().nanoseconds());
    _target_initialized = _target_filter.initialized();
    if (_target_initialized) {
        _target_position = _target_filter.state().x.head<3>();
        _target_velocity = _target_filter.state().x.tail<3>();
    }
}

void PrecisionLand::publishTargetEstimate()
{
    if (!_target_initialized || !_target_pose_world_pub->get_subscription_count()) return;
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = rclcpp::Time(_target_filter.state().stamp_ns, _node.get_clock()->get_clock_type());
    msg.header.frame_id = "map";
    msg.pose.position.x = _target_position.x();
    msg.pose.position.y = _target_position.y();
    msg.pose.position.z = _target_position.z();
    msg.pose.orientation.w = _tag.orientation.w();
    msg.pose.orientation.x = _tag.orientation.x();
    msg.pose.orientation.y = _tag.orientation.y();
    msg.pose.orientation.z = _tag.orientation.z();
    _target_pose_world_pub->publish(msg);
}

void PrecisionLand::onActivate()
{
	// Wait for a new target observation on every activation.
	_tag = ArucoTag{};
	_target_position.setConstant(std::numeric_limits<double>::quiet_NaN());
	_target_velocity.setZero();
	_target_filter.reset();
	_pending_observations.clear();
	_last_queued_stamp_ns.reset();
	_activation_stamp_ns = _node.now().nanoseconds();
	_accepted_observations = _dropped_observations = 0;
	_target_initialized = false;
	_used_target_frd.reset();
	_target_lost_prev = true;
	_xy_integral_velocity.setZero();
	_first_detection_stamp_ns.reset();
	_last_observation_stamp_ns.reset();
	_last_detection.reset();
	_hold_position.reset();
	switchToState(State::IDLE);
}

void PrecisionLand::onDeactivate()
{
	_used_target_frd.reset();
	_align_stability.reset();
	_pending_observations.clear();
}

void PrecisionLand::updateSetpoint(float dt_s)
{
	_used_target_frd.reset();
	if (_state == State::ABORTED) {
		return;
	}
	recordClock();
	processObservations();
	predictTarget(dt_s);
	publishTargetEstimate();
	const bool target_lost = checkTargetTimeout();

	if (target_lost && !_target_lost_prev) {
		RCLCPP_INFO(_node.get_logger(), "Target lost: State %s", stateName(_state).c_str());

	} else if (!target_lost && _target_lost_prev) {
		RCLCPP_INFO(_node.get_logger(), "Target acquired");
	}

	_target_lost_prev = target_lost;

	// State machine
	switch (_state) {
	case State::IDLE: {
		if (!_hold_position) {
			const Eigen::Vector3f position = _vehicle_local_position->positionNed();
			if (!_vehicle_local_position->positionXYValid() ||
			    !_vehicle_local_position->positionZValid() || !position.allFinite()) {
				break;
			}
			_hold_position = position;
		}
		_trajectory_setpoint->updatePosition(*_hold_position);
		if (_target_initialized && !target_lost &&
		    _first_detection_stamp_ns && _last_observation_stamp_ns &&
		    *_last_observation_stamp_ns - *_first_detection_stamp_ns >= kDetectionConfirmTimeNs &&
		    _last_detection &&
		    (_node.now() - *_last_detection).nanoseconds() >= 0 &&
		    (_node.now() - *_last_detection).nanoseconds() <= kDetectionMaxGapNs) {
			_approach_altitude = _hold_position->z();
			switchToState(State::ALIGN);
		}
		break;
	}

	case State::ALIGN: {

		if (target_lost) {
			RCLCPP_INFO(_node.get_logger(), "Failed! Target lost during %s", stateName(_state).c_str());
			ModeBase::completed(px4_ros2::Result::ModeFailureOther);
			switchToState(State::ABORTED);
			return;
		}

		// In ALIGN, use the same feedforward-compensated horizontal velocity controller as
		// APPROACH, holding altitude fixed at _approach_altitude. A plain position setpoint here
		// structurally lags a moving target (PX4's internal position controller has no
		// feedforward for a moving setpoint), so delta_pos would never shrink below the
		// ALIGN->APPROACH threshold once the target moves fast enough.
		Eigen::Vector2f vel = calculateVelocitySetpointXY(dt_s);
		px4_ros2::TrajectorySetpoint setpoint;
		setpoint.withHorizontalVelocity(vel).withPositionZ(_approach_altitude);
		_trajectory_setpoint->update(setpoint);

		const Eigen::Vector2f target_position = _target_position.head<2>().cast<float>();

		// Total tilt of the body down axis, independent of yaw (not separate roll/pitch limits).
		const Eigen::Quaternionf attitude = _vehicle_attitude->attitude();
		const bool valid_attitude = attitude.coeffs().allFinite() && attitude.squaredNorm() > 1e-12f;
		const float down_dot = valid_attitude ?
			(attitude.normalized() * Eigen::Vector3f::UnitZ()).z() : -1.0f;
		const float min_down_dot = std::cos(_param_align_max_tilt_deg * static_cast<float>(M_PI) / 180.0f);
		const bool settled = valid_attitude && down_dot > min_down_dot && horizontalAlignmentReached(target_position);
		if (_align_stability.update(settled, _node.now().nanoseconds(),
			static_cast<int64_t>(std::llround(static_cast<double>(_param_align_stable_duration) * 1e9)))) {
			RCLCPP_INFO(_node.get_logger(), "ALIGN stable for %.2f s, tilt %.2f deg; descending",
				_param_align_stable_duration, std::acos(std::clamp(down_dot, -1.0f, 1.0f)) * 180.0f / static_cast<float>(M_PI));
			switchToState(State::APPROACH);
		}

		break;
	}

	case State::APPROACH: {

		if (target_lost) {
			RCLCPP_INFO(_node.get_logger(), "Failed! Target lost during %s", stateName(_state).c_str());
			ModeBase::completed(px4_ros2::Result::ModeFailureOther);
			switchToState(State::ABORTED);
			return;
		}

		// Descend at the configured rate while tracking the target with the XY PID.
		Eigen::Vector2f vel = calculateVelocitySetpointXY(dt_s);
		_trajectory_setpoint->update(Eigen::Vector3f(vel.x(), vel.y(), _param_descent_vel), std::nullopt,
					     px4_ros2::quaternionToYaw(_tag.orientation));

		if (_land_detected) {
			switchToState(State::FINISHED);
		}

		break;
	}

	case State::FINISHED: {
		ModeBase::completed(px4_ros2::Result::Success);
		break;
	}

	case State::ABORTED:
		break;
	} // end switch/case
}

Eigen::Vector2f PrecisionLand::calculateVelocitySetpointXY(float dt_s)
{
	const Eigen::Vector3d relative_ned =
		_target_position - _vehicle_local_position->positionNed().cast<double>();
	const Eigen::Vector2f position_error = relative_ned.head<2>().cast<float>();
	// Record the exact KF sample used by the XY controller in the same frame as the HUD.
	const Eigen::Quaterniond attitude = _vehicle_attitude->attitude().cast<double>();
	if (!attitude.coeffs().allFinite() || attitude.squaredNorm() <= 1e-12) {
		return Eigen::Vector2f::Zero();
	}
	if (relative_ned.allFinite()) {
		_used_target_frd = attitude.normalized().conjugate() * relative_ned;
	}
	const Eigen::Vector2f target_velocity = _target_velocity.head<2>().cast<float>();
	const float yaw = px4_ros2::quaternionToYaw(attitude.normalized().cast<float>());
	const Eigen::Vector2f p_term = applyHorizontalGains(position_error, yaw, _param_vel_p_gain);

	// Relative velocity is the derivative of relative position error.
	Eigen::Vector2f d_term = Eigen::Vector2f::Zero();
	if ((_param_vel_d_gain.array() != 0.0f).any()) {
		const Eigen::Vector2f vehicle_velocity = _vehicle_local_position->velocityNed().head<2>();
		const Eigen::Vector2f velocity_error = target_velocity - vehicle_velocity;
		if (velocity_error.allFinite()) {
			d_term = applyHorizontalGains(velocity_error, yaw, _param_vel_d_gain);
		}
	}

	const Eigen::Vector2f pd_with_feedforward = target_velocity + p_term + d_term;
	const float limit = _param_max_velocity;
	if (std::isfinite(dt_s) && dt_s > 0.0f && (_param_vel_i_gain.array() != 0.0f).any()) {
		const Eigen::Vector2f integral_step = applyHorizontalGains(position_error, yaw, _param_vel_i_gain) * dt_s;
		for (int axis = 0; axis < 2; ++axis) {
			const float candidate = std::clamp(
				_xy_integral_velocity(axis) + integral_step(axis), -limit, limit);
			const float candidate_command = pd_with_feedforward(axis) + candidate;
			const bool winds_up = (candidate_command > limit && integral_step(axis) > 0.0f)
				|| (candidate_command < -limit && integral_step(axis) < 0.0f);
			if (!winds_up) {
				_xy_integral_velocity(axis) = candidate;
			}
		}
	}

	// Store the integral in NED so yaw changes preserve its physical direction.
	const Eigen::Vector2f i_term = _xy_integral_velocity;
	const Eigen::Vector2f command = pd_with_feedforward + i_term;
	return command.cwiseMax(-limit).cwiseMin(limit);
}

bool PrecisionLand::checkTargetTimeout()
{
	if (!_tag.valid()) {
		return true;
	}

	if (_node.now().seconds() - _tag.timestamp.seconds() > _param_target_timeout) {
		return true;
	}

	return false;
}

bool PrecisionLand::horizontalAlignmentReached(const Eigen::Vector2f& target) const
{
	const Eigen::Vector2f position = _vehicle_local_position->positionNed().head<2>();
	const Eigen::Vector2f velocity = _vehicle_local_position->velocityNed().head<2>();

	const auto delta_pos = target - position;
	// Compare against velocity relative to the target instead of absolute vehicle velocity:
	// for a moving target (e.g. ALIGN tracking the tag), the vehicle must keep moving at the
	// target's speed, so absolute velocity would never settle near zero.
	// Vertical hold remains active, but altitude error and climb rate do not gate descent.
	const Eigen::Vector2f relative_velocity = velocity - _target_velocity.head<2>().cast<float>();
	return (delta_pos.norm() < _param_delta_position) && (relative_velocity.norm() < _param_delta_velocity);
}

std::string PrecisionLand::stateName(State state)
{
	switch (state) {
	case State::IDLE:
		return "IDLE";

	case State::ALIGN:
		return "ALIGN";

	case State::APPROACH:
		return "APPROACH";

	case State::FINISHED:
		return "FINISHED";

	case State::ABORTED:
		return "ABORTED";

	default:
		return "Unknown";
	}
}

void PrecisionLand::switchToState(State state)
{
	_align_stability.reset();
	RCLCPP_INFO(_node.get_logger(), "Switching to %s", stateName(state).c_str());
	_state = state;
}

int main(int argc, char* argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<px4_ros2::NodeWithMode<PrecisionLand>>(kModeName, kEnableDebugOutput));
	rclcpp::shutdown();
	return 0;
}
