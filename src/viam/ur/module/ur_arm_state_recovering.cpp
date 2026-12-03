#include "ur_arm_state.hpp"

// NOLINTBEGIN(readability-convert-member-functions-to-static)

namespace urtde = urcl::rtde_interface;

std::optional<URArm::state_::event_variant_> URArm::state_::state_connected_::begin_recovery_step_(
    state_& state, std::string_view state_description, std::optional<urcl::RobotMode> requested_from) {
    // A false result or an exception from `command` drops the connection.
    const auto run_dashboard_command = [&](std::string_view action, const std::function<bool()>& command) -> std::optional<event_variant_> {
        try {
            if (!command()) {
                VIAM_RESOURCE_LOG(state.log_resource_, debug)
                    << "While in state " << state_description << ", unable to " << action << "; dropping connection";
                return event_connection_lost_::dashboard_command_failure();
            }
        } catch (...) {
            VIAM_RESOURCE_LOG(state.log_resource_, debug)
                << "While in state " << state_description << ", could not communicate with dashboard to " << action
                << "; dropping connection";
            return event_connection_lost_::dashboard_communication_failure();
        }
        return std::nullopt;
    };

    // Sends a request that moves the robot out of `from`. The RTDE sample this
    // tick acted on can predate the robot leaving `from`, in which case
    // PolyScope X rightly rejects the request, so a rejection only counts as a
    // failure if the dashboard still reports `from`.
    const auto request_mode_change = [&](urcl::RobotMode from, std::string_view action, const std::function<bool()>& command) {
        return run_dashboard_command(action, [&] {
            if (command()) {
                return true;
            }
            const auto from_name = urcl::robotModeString(from);
            std::string current_mode;
            if (arm_conn_->dashboard->commandRobotMode(current_mode) && current_mode != from_name) {
                VIAM_RESOURCE_LOG(state.log_resource_, debug)
                    << "While in state " << state_description << ", request to " << action << " was rejected because the arm already left "
                    << from_name << " for " << current_mode;
                return true;
            }
            return false;
        });
    };

    static const std::string k_robot_mode_key = "robot_mode";
    std::int32_t raw_robot_mode{};
    if (!arm_conn_->data_package->getData<std::int32_t>(k_robot_mode_key, raw_robot_mode)) {
        VIAM_RESOURCE_LOG(state.log_resource_, error)
            << "While in state " << state_description
            << ", the data package did not contain the expected `robot_mode` information; dropping connection";
        return event_connection_lost_::data_communication_failure();
    }
    const auto robot_mode = static_cast<urcl::RobotMode>(raw_robot_mode);

    // RTDE can keep reporting the mode a request moves the robot out of for a
    // while after the controller accepted it (on real hardware the brakes take
    // time to release). Waiting instead of requesting again is the point of
    // the recovery states.
    if (robot_mode == requested_from) {
        return std::nullopt;
    }

    switch (robot_mode) {
        case urcl::RobotMode::POWER_OFF: {
            VIAM_RESOURCE_LOG(state.log_resource_, debug)
                << "While in state " << state_description
                << ", arm is powered off; requesting power on - ensure the dashboard is in remote mode";
            if (auto failure = request_mode_change(robot_mode, "power on arm", [this] { return arm_conn_->dashboard->commandPowerOn(); })) {
                return failure;
            }
            return event_power_on_requested_{};
        }
        case urcl::RobotMode::IDLE: {
            VIAM_RESOURCE_LOG(state.log_resource_, debug)
                << "While in state " << state_description
                << ", arm is idle; requesting brake release - ensure the dashboard is in remote mode";
            if (auto failure =
                    request_mode_change(robot_mode, "release brakes", [this] { return arm_conn_->dashboard->commandBrakeRelease(); })) {
                return failure;
            }
            return event_brake_release_requested_{};
        }
        case urcl::RobotMode::RUNNING: {
            // The control script can stop on some stops and when the arm is
            // driven directly in local mode, so resend it if it isn't running.
            if (!arm_conn_->robot_status_bits->test(static_cast<size_t>(urtde::UrRtdeRobotStatusBits::IS_PROGRAM_RUNNING))) {
                VIAM_RESOURCE_LOG(state.log_resource_, debug)
                    << "While in state " << state_description << ", program is not running on arm; attempting to resend program";
                try {
                    if (!arm_conn_->driver->sendRobotProgram()) {
                        VIAM_RESOURCE_LOG(state.log_resource_, warn) << "While in state " << state_description
                                                                     << ", could not send program to robot via driver; dropping connection";
                        return event_connection_lost_::robot_program_failure();
                    }
                } catch (...) {
                    VIAM_RESOURCE_LOG(state.log_resource_, warn)
                        << "While in state " << state_description << ", failed sending program to robot via driver; dropping connection";
                    return event_connection_lost_::robot_program_failure();
                }
            }
            return event_robot_running_{};
        }
        default: {
            // Booting, powering on, or otherwise between modes.
            return std::nullopt;
        }
    }
}

URArm::state_::state_recovering_::state_recovering_(std::unique_ptr<arm_connection_> arm_conn,
                                                    std::string_view name,
                                                    std::chrono::steady_clock::duration timeout)
    : state_connected_(std::move(arm_conn)), name_(name), deadline_(std::chrono::steady_clock::now() + timeout) {}

std::string URArm::state_::state_recovering_::describe() const {
    return std::string{name_};
}

void URArm::state_::state_recovering_::clear_pstop() const {
    throw std::runtime_error("cannot clear the protective stop, arm is not currently pstopped");
}

void URArm::state_::state_recovering_::zero_ftsensor() const {
    throw std::runtime_error("cannot zero the force-torque sensor, arm is still recovering from a stop");
}

std::optional<URArm::state_::event_variant_> URArm::state_::state_recovering_::handle_move_request(state_& state) const {
    if (state.move_request_) {
        std::exchange(state.move_request_, {})
            ->complete_error("move request failed: arm is recovering from a stop; current state: " + describe());
    }
    return std::nullopt;
}

std::optional<URArm::state_::event_variant_> URArm::state_::state_recovering_::send_noop() const {
    // Only a running control script can receive the NOOP.
    if (!program_ready()) {
        return std::nullopt;
    }
    return state_connected_::send_noop();
}

std::optional<URArm::state_::event_variant_> URArm::state_::state_recovering_::check_interruptions_(state_& state) const {
    if (!arm_conn_->safety_status_bits || !arm_conn_->robot_status_bits) {
        VIAM_RESOURCE_LOG(state.log_resource_, debug)
            << "While in state " << describe() << ", robot and safety status bits were not available; dropping connection";
        return event_connection_lost_::data_communication_failure();
    }

    if (!arm_conn_->safety_status_bits->test(static_cast<size_t>(urtde::UrRtdeSafetyStatusBits::IS_NORMAL_MODE))) {
        return event_stop_detected_{};
    }

    try {
        if (!is_in_remote_control()) {
            return event_local_mode_detected_{};
        }
    } catch (...) {
        VIAM_RESOURCE_LOG(state.log_resource_, debug)
            << "While in state " << describe()
            << ", could not communicate with dashboard to determine remote control state; dropping connection";
        return event_connection_lost_::dashboard_communication_failure();
    }

    return std::nullopt;
}

bool URArm::state_::state_recovering_::timed_out_() const {
    return std::chrono::steady_clock::now() >= deadline_;
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_recovering_::handle_event(event_connection_lost_ event) {
    return state_disconnected_{std::move(event)};
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_recovering_::handle_event(event_stop_detected_) {
    // Recovery starts over once the new stop clears.
    return state_independent_{std::move(arm_conn_), state_independent_::reason::k_stopped};
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_recovering_::handle_event(event_local_mode_detected_) {
    // The program isn't running yet, so the arm still counts as stopped.
    return state_independent_{std::move(arm_conn_), state_independent_::reason::k_both};
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_recovering_::handle_event(event_enter_freedrive_) {
    throw std::runtime_error("cannot enter manual mode: arm is still recovering from a stop");
}

// powering_on

URArm::state_::state_powering_on_::state_powering_on_(std::unique_ptr<arm_connection_> arm_conn)
    : state_recovering_(std::move(arm_conn), name(), k_timeout) {}

std::string_view URArm::state_::state_powering_on_::name() {
    using namespace std::literals::string_view_literals;
    return "powering_on"sv;
}

std::optional<URArm::state_::event_variant_> URArm::state_::state_powering_on_::upgrade_downgrade(state_& state) {
    if (auto event = check_interruptions_(state)) {
        return event;
    }

    if (auto event = begin_recovery_step_(state, describe(), urcl::RobotMode::POWER_OFF)) {
        return event;
    }

    if (timed_out_()) {
        VIAM_RESOURCE_LOG(state.log_resource_, warn)
            << "While in state " << describe() << ", arm did not power on within "
            << std::chrono::duration_cast<std::chrono::seconds>(k_timeout).count() << "s of the request; dropping connection";
        return event_connection_lost_::dashboard_command_failure();
    }
    return std::nullopt;
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_powering_on_::handle_event(event_brake_release_requested_) {
    return state_releasing_brakes_{std::move(arm_conn_)};
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_powering_on_::handle_event(event_robot_running_) {
    return state_starting_program_{std::move(arm_conn_)};
}

// releasing_brakes

URArm::state_::state_releasing_brakes_::state_releasing_brakes_(std::unique_ptr<arm_connection_> arm_conn)
    : state_recovering_(std::move(arm_conn), name(), k_timeout) {}

std::string_view URArm::state_::state_releasing_brakes_::name() {
    using namespace std::literals::string_view_literals;
    return "releasing_brakes"sv;
}

std::optional<URArm::state_::event_variant_> URArm::state_::state_releasing_brakes_::upgrade_downgrade(state_& state) {
    if (auto event = check_interruptions_(state)) {
        return event;
    }

    if (auto event = begin_recovery_step_(state, describe(), urcl::RobotMode::IDLE)) {
        return event;
    }

    if (timed_out_()) {
        VIAM_RESOURCE_LOG(state.log_resource_, warn)
            << "While in state " << describe() << ", arm did not release its brakes within "
            << std::chrono::duration_cast<std::chrono::seconds>(k_timeout).count() << "s of the request; dropping connection";
        return event_connection_lost_::dashboard_command_failure();
    }
    return std::nullopt;
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_releasing_brakes_::handle_event(event_power_on_requested_) {
    return state_powering_on_{std::move(arm_conn_)};
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_releasing_brakes_::handle_event(event_robot_running_) {
    return state_starting_program_{std::move(arm_conn_)};
}

// starting_program

URArm::state_::state_starting_program_::state_starting_program_(std::unique_ptr<arm_connection_> arm_conn)
    : state_recovering_(std::move(arm_conn), name(), k_timeout) {}

std::string_view URArm::state_::state_starting_program_::name() {
    using namespace std::literals::string_view_literals;
    return "starting_program"sv;
}

std::optional<URArm::state_::event_variant_> URArm::state_::state_starting_program_::upgrade_downgrade(state_& state) {
    if (auto event = check_interruptions_(state)) {
        return event;
    }

    // Waiting across ticks, rather than blocking this one, keeps the worker
    // from holding `mutex_` while the program starts; status bits only
    // refresh in `recv_arm_data`.
    if (program_ready()) {
        return event_stop_cleared_{};
    }

    if (timed_out_()) {
        VIAM_RESOURCE_LOG(state.log_resource_, warn)
            << "While in state " << describe() << ", robot program did not start within "
            << std::chrono::duration_cast<std::chrono::milliseconds>(k_timeout).count() << "ms; dropping connection";
        return event_connection_lost_::robot_program_failure();
    }
    return std::nullopt;
}

std::optional<URArm::state_::state_variant_> URArm::state_::state_starting_program_::handle_event(event_stop_cleared_) {
    return state_controlled_{std::move(arm_conn_)};
}

// NOLINTEND(readability-convert-member-functions-to-static)
