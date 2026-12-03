#include "ur_arm_state.hpp"

// NOLINTEND(readability-convert-member-functions-to-static)

std::chrono::milliseconds URArm::state_::state_connected_::get_timeout() const {
    return std::chrono::milliseconds{1000UL / arm_conn_->driver->getControlFrequency()};
}

URArm::state_::state_connected_::state_connected_(std::unique_ptr<arm_connection_> arm_conn) : arm_conn_{std::move(arm_conn)} {}

std::optional<URArm::state_::event_variant_> URArm::state_::state_connected_::send_noop() const {
    if (!arm_conn_->driver->writeTrajectoryControlMessage(
            control::TrajectoryControlMessage::TRAJECTORY_NOOP, 0, RobotReceiveTimeout::off())) {
        VIAM_RESOURCE_LOG(arm_conn_->log_resource, error)
            << "While in a connected state, failed to write a NOOP trajectory control message; dropping connection";
        return event_connection_lost_::trajectory_control_failure();
    }
    return std::nullopt;
}

bool URArm::state_::state_connected_::is_in_remote_control() const {
    if (!arm_conn_->polyscope_x) {
        return arm_conn_->dashboard->commandIsInRemoteControl();
    }
    constexpr auto k_check_period = std::chrono::milliseconds{100};
    auto& last_check = arm_conn_->polyscope_x->last_remote_control_check;
    const auto now = std::chrono::steady_clock::now();
    if (!last_check || (now - last_check->checked_at) >= k_check_period) {
        last_check = arm_connection_::polyscope_x_state::remote_control_check{
            .checked_at = now,
            .in_remote_control = arm_conn_->dashboard->commandIsInRemoteControl(),
        };
    }
    return last_check->in_remote_control;
}

bool URArm::state_::state_connected_::program_ready() const {
    namespace urtde = urcl::rtde_interface;
    return arm_conn_->robot_status_bits->test(static_cast<size_t>(urtde::UrRtdeRobotStatusBits::IS_PROGRAM_RUNNING)) &&
           arm_conn_->driver->isReverseInterfaceConnected();
}

std::optional<URArm::state_::event_variant_> URArm::state_::state_connected_::recv_arm_data(state_& state) {
    const auto prior_robot_status_bits = std::exchange(arm_conn_->robot_status_bits, std::nullopt);
    const auto prior_safety_status_bits = std::exchange(arm_conn_->safety_status_bits, std::nullopt);

    // On failure, getDataPackage leaves data_package unmodified, so we retain the last good packet.
    if (!arm_conn_->driver->getDataPackage(*arm_conn_->data_package)) {
        consecutive_missed_packets++;
        // how many packets we can drop before restarting the connection
        if (consecutive_missed_packets > 3) {
            VIAM_RESOURCE_LOG(state.log_resource_, error) << "Failed to read a data package from the arm: dropping connection";
            return event_connection_lost_::data_communication_failure();
        }
        VIAM_RESOURCE_LOG(state.log_resource_, warn)
            << "Failed to read a data package from the arm: missed a packet: " << consecutive_missed_packets;
    } else {
        consecutive_missed_packets = 0;
    }

    static const std::string k_robot_status_bits_key = "robot_status_bits";
    decltype(arm_conn_->robot_status_bits)::value_type robot_status_bits;
    if (!arm_conn_->data_package->getData<std::uint32_t>(k_robot_status_bits_key, robot_status_bits)) {
        VIAM_RESOURCE_LOG(state.log_resource_, error)
            << "While in a connected state, the data package did not contain the expected `robot_status_bits` information; "
               "dropping connection";
        return event_connection_lost_::data_communication_failure();
    }

    static const std::string k_safety_status_bits_key = "safety_status_bits";
    decltype(arm_conn_->safety_status_bits)::value_type safety_status_bits;
    if (!arm_conn_->data_package->getData<std::uint32_t>(k_safety_status_bits_key, safety_status_bits)) {
        VIAM_RESOURCE_LOG(state.log_resource_, error)
            << "While in connected state, the data package did not contain the expected `safety_status_bits` information; "
               "dropping connection";
        return event_connection_lost_::data_communication_failure();
    }

    if (!prior_robot_status_bits) {
        VIAM_RESOURCE_LOG(state.log_resource_, debug) << "Obtained robot status bits: `" << robot_status_bits;
    } else if (*prior_robot_status_bits != robot_status_bits) {
        VIAM_RESOURCE_LOG(state.log_resource_, debug)
            << "Updated robot status bits: `" << robot_status_bits << "` (previously `" << *prior_robot_status_bits << "`)`";
    }
    arm_conn_->robot_status_bits = robot_status_bits;

    if (!prior_safety_status_bits) {
        VIAM_RESOURCE_LOG(state.log_resource_, debug) << "Obtained safety status bits: `" << safety_status_bits << "`";
    } else if (*prior_safety_status_bits != safety_status_bits) {
        VIAM_RESOURCE_LOG(state.log_resource_, debug)
            << "Updated safety status bits: `" << safety_status_bits << "` (previously `" << *prior_safety_status_bits << "`)`";
    }
    arm_conn_->safety_status_bits = safety_status_bits;

    static const std::string k_actual_current_key = "actual_current";
    static const std::string k_actual_joint_voltage_key = "actual_joint_voltage";
    static const std::string k_actual_tcp_speed_key = "actual_TCP_speed";
    static const std::string k_joint_control_output_key = "joint_control_output";
    static const std::string k_joint_temperatures_key = "joint_temperatures";
    static const std::string k_joints_position_key = "actual_q";
    static const std::string k_joints_velocity_key = "actual_qd";
    static const std::string k_safety_status_key = "safety_status";
    static const std::string k_speed_scaling_key = "speed_scaling";
    static const std::string k_target_current_key = "target_current";
    static const std::string k_target_moment_key = "target_moment";
    static const std::string k_target_q_key = "target_q";
    static const std::string k_target_qd_key = "target_qd";
    static const std::string k_target_qdd_key = "target_qdd";
    static const std::string k_target_tcp_speed_key = "target_TCP_speed";
    static const std::string k_tcp_force_key = "actual_TCP_force";
    static const std::string k_tcp_key = "actual_TCP_pose";

    bool data_good = true;
    vector6d_t joint_positions{};
    if (!arm_conn_->data_package->getData(k_joints_position_key, joint_positions)) {
        VIAM_RESOURCE_LOG(state.log_resource_, error) << "getData(\"actual_q\") returned false - joint positions will not be available";
        data_good = false;
    }

    // read current joint velocities from robot data
    vector6d_t joint_velocities{};
    if (!arm_conn_->data_package->getData(k_joints_velocity_key, joint_velocities)) {
        VIAM_RESOURCE_LOG(state.log_resource_, error) << "getData(\"actual_qd\") returned false - joint velocities will not be available";
        data_good = false;
    }

    vector6d_t tcp_state{};
    if (!arm_conn_->data_package->getData(k_tcp_key, tcp_state)) {
        VIAM_RESOURCE_LOG(state.log_resource_, warn)
            << "getData(\"actual_TCP_pos\") returned false - end effector pose will not be available";
        data_good = false;
    }

    vector6d_t tcp_force{};
    if (!arm_conn_->data_package->getData(k_tcp_force_key, tcp_force)) {
        VIAM_RESOURCE_LOG(state.log_resource_, warn)
            << "getData(\"actual_TCP_force\") returned false - end effector force will not be available";
        data_good = false;
    }

    // Read new telemetry fields (best-effort: don't fail if missing)
    vector6d_t target_q{};
    arm_conn_->data_package->getData(k_target_q_key, target_q);

    vector6d_t target_qd{};
    arm_conn_->data_package->getData(k_target_qd_key, target_qd);

    vector6d_t target_qdd{};
    arm_conn_->data_package->getData(k_target_qdd_key, target_qdd);

    vector6d_t target_current{};
    arm_conn_->data_package->getData(k_target_current_key, target_current);

    vector6d_t target_moment{};
    arm_conn_->data_package->getData(k_target_moment_key, target_moment);

    vector6d_t target_tcp_speed{};
    arm_conn_->data_package->getData(k_target_tcp_speed_key, target_tcp_speed);

    vector6d_t actual_tcp_speed{};
    arm_conn_->data_package->getData(k_actual_tcp_speed_key, actual_tcp_speed);

    vector6d_t joint_temperatures{};
    arm_conn_->data_package->getData(k_joint_temperatures_key, joint_temperatures);

    vector6d_t joint_control_output{};
    arm_conn_->data_package->getData(k_joint_control_output_key, joint_control_output);

    vector6d_t actual_current{};
    arm_conn_->data_package->getData(k_actual_current_key, actual_current);

    vector6d_t actual_joint_voltage{};
    arm_conn_->data_package->getData(k_actual_joint_voltage_key, actual_joint_voltage);

    double speed_scaling_val{};
    arm_conn_->data_package->getData(k_speed_scaling_key, speed_scaling_val);

    std::optional<uint32_t> safety_status_val;
    int32_t safety_status_raw{};
    if (arm_conn_->data_package->getData(k_safety_status_key, safety_status_raw)) {
        safety_status_val = static_cast<uint32_t>(safety_status_raw);
    }

    // For consistency, update cached data only after all critical getData
    // calls succeed.
    if (data_good) {
        state.ephemeral_ = {
            std::move(actual_current),
            std::move(actual_joint_voltage),
            std::move(actual_tcp_speed),
            std::move(joint_control_output),
            std::move(joint_positions),
            std::move(joint_temperatures),
            std::move(joint_velocities),
            safety_status_val,
            speed_scaling_val,
            std::move(target_current),
            std::move(target_qdd),
            std::move(target_q),
            std::move(target_qd),
            std::move(target_moment),
            std::move(target_tcp_speed),
            std::move(tcp_force),
            std::move(tcp_state),
        };
    }

    // Kinematics-info producer. On the first tick of this connection period,
    // adopt the slot on `state_`: if the previous period's promise was
    // already fulfilled (so `state.kinematics_promise_` is empty), install a
    // fresh promise/future pair; otherwise keep the existing in-flight
    // promise so this period's worker continues fulfilling the same
    // shared_future that any waiting readers already hold.
    if (!arm_conn_->kinematics_claimed_) {
        if (!state.kinematics_promise_) {
            state.kinematics_promise_.emplace();
            state.kinematics_future_ = state.kinematics_promise_->get_future().share();
        }
        arm_conn_->kinematics_claimed_ = true;
    }

    if (state.kinematics_promise_) {
        // A null primary client mid-connection indicates URCL has somehow
        // lost internal state -- the primary client is set up at
        // `UrDriver` construction and isn't expected to disappear. Rather
        // than burn the kinematics promise on what is almost certainly a
        // broader URCL state problem, treat it as a connection-level
        // failure: tearing down the `arm_connection_` here forces a fresh
        // `UrDriver` (and thus a fresh primary client) on reconnect, and
        // the next period's first tick will adopt the kinematics slot
        // afresh via `kinematics_claimed_{false}` on the new
        // `arm_connection_`. This matches the policy used elsewhere in
        // `recv_arm_data` for analogous failures (missed RTDE packages,
        // missing status-bit fields, etc.).
        const auto primary = arm_conn_->driver->getPrimaryClient();
        if (!primary) {
            return event_connection_lost_::data_communication_failure();
        }
        try {
            // URCL data race note: `PrimaryConsumer::kinematics_info_` is
            // assigned from URCL's primary-stream background thread (see
            // `primary_consumer.h` ~110) and read here (see
            // `primary_consumer.h` ~196) without synchronization on either
            // side. The window is narrow in practice (assigned at most once
            // per connection, just after the primary handshake) but is
            // formally a data race.
            // TODO(RSDK-XXXXX): file upstream against
            // UniversalRobots/Universal_Robots_Client_Library.
            if (auto kin = primary->getKinematicsInfo()) {
                state.kinematics_promise_->set_value({
                    .info = *kin,
                    .arm_model = state.configured_model_,
                });
                state.kinematics_promise_.reset();
            }
        } catch (...) {
            state.kinematics_promise_->set_exception(std::current_exception());
            state.kinematics_promise_.reset();
        }
    }

    return std::nullopt;
}

// NOLINTEND(readability-convert-member-functions-to-static)
