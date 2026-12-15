#pragma once

#include "core.hpp"

#include <cstddef>
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace robot_sim {

enum class RobotStatus { completed, battery_depleted, faulted };
enum class TelemetryKind { route_started, step, wait, battery_depleted, injected_fault, route_completed };

struct SimulationConfig {
    std::int64_t battery_capacity;
    std::int64_t energy_per_move;
    // One-based transition index. Zero disables fault injection.
    std::size_t fault_at_transition;
};

struct TelemetryEvent {
    std::uint64_t sequence;
    std::size_t tick;
    int robot_id;
    TelemetryKind kind;
    Point position;
    std::int64_t battery_remaining;
};

struct SimulationResult {
    int robot_id;
    RobotStatus status;
    Point position;
    std::int64_t battery_remaining;
    std::int64_t energy_used;
    std::size_t planned_transitions;
    std::size_t completed_transitions;
    std::vector<TelemetryEvent> telemetry;
};

inline const char* telemetry_name(TelemetryKind kind) {
    switch (kind) {
    case TelemetryKind::route_started: return "route_started";
    case TelemetryKind::step: return "step";
    case TelemetryKind::wait: return "wait";
    case TelemetryKind::battery_depleted: return "battery_depleted";
    case TelemetryKind::injected_fault: return "injected_fault";
    case TelemetryKind::route_completed: return "route_completed";
    }
    throw std::invalid_argument("unknown telemetry event");
}

inline const char* status_name(RobotStatus status) {
    switch (status) {
    case RobotStatus::completed: return "completed";
    case RobotStatus::battery_depleted: return "battery_depleted";
    case RobotStatus::faulted: return "faulted";
    }
    throw std::invalid_argument("unknown robot status");
}

// Execute a planner-produced route as a deterministic, offline simulation.
// Battery values are integer abstract energy units. A wait transition uses no
// energy; each orthogonal move consumes energy_per_move before arrival. Fault
// injection happens immediately before the selected transition and leaves the
// robot at its last completed position.
inline SimulationResult simulate_route(int robot_id,
                                       const std::vector<Point>& path,
                                       std::int64_t initial_battery,
                                       const SimulationConfig& config) {
    constexpr std::size_t max_transitions = 1000000;
    if (robot_id < 0 || path.empty() || path.size() > max_transitions + 1 ||
        config.battery_capacity <= 0 || config.energy_per_move <= 0 ||
        initial_battery < 0 || initial_battery > config.battery_capacity) {
        throw std::invalid_argument("invalid robot simulation input");
    }

    const std::size_t planned_transitions = path.size() - 1;
    if (config.fault_at_transition > planned_transitions) {
        throw std::invalid_argument("fault transition is outside the planned route");
    }
    for (std::size_t i = 0; i < path.size(); ++i) {
        if (path[i].first < 0 || path[i].second < 0 || path[i].first >= 2000 || path[i].second >= 2000) {
            throw std::invalid_argument("route coordinate is outside the planner limit");
        }
        if (i == 0) continue;
        const auto row_delta = static_cast<std::int64_t>(path[i].first) - path[i - 1].first;
        const auto col_delta = static_cast<std::int64_t>(path[i].second) - path[i - 1].second;
        const auto abs_row = row_delta < 0 ? -row_delta : row_delta;
        const auto abs_col = col_delta < 0 ? -col_delta : col_delta;
        if (abs_row + abs_col > 1) {
            throw std::invalid_argument("route contains a non-adjacent transition");
        }
    }

    SimulationResult result{robot_id, RobotStatus::completed, path.front(),
                            initial_battery, 0, planned_transitions, 0, {}};
    auto emit = [&](std::size_t tick, TelemetryKind kind) {
        result.telemetry.push_back(TelemetryEvent{
            static_cast<std::uint64_t>(result.telemetry.size()), tick, robot_id,
            kind, result.position, result.battery_remaining});
    };
    emit(0, TelemetryKind::route_started);

    for (std::size_t transition = 1; transition <= planned_transitions; ++transition) {
        if (config.fault_at_transition == transition) {
            result.status = RobotStatus::faulted;
            emit(transition, TelemetryKind::injected_fault);
            return result;
        }

        const Point next = path[transition];
        if (next != result.position && result.battery_remaining < config.energy_per_move) {
            result.status = RobotStatus::battery_depleted;
            emit(transition, TelemetryKind::battery_depleted);
            return result;
        }

        const bool moved = next != result.position;
        if (moved) {
            result.battery_remaining -= config.energy_per_move;
            result.energy_used += config.energy_per_move;
            result.position = next;
        }
        ++result.completed_transitions;
        emit(transition, moved ? TelemetryKind::step : TelemetryKind::wait);
    }

    emit(planned_transitions, TelemetryKind::route_completed);
    return result;
}

// Stable JSONL serialization for local replay and regression tests. Event names
// are closed enum values and all other fields are integers/coordinates.
inline std::string telemetry_jsonl(const std::vector<TelemetryEvent>& events) {
    std::ostringstream output;
    for (const auto& event : events) {
        output << "{\"sequence\":" << event.sequence
               << ",\"tick\":" << event.tick
               << ",\"robot_id\":" << event.robot_id
               << ",\"event\":\"" << telemetry_name(event.kind) << "\""
               << ",\"row\":" << event.position.first
               << ",\"col\":" << event.position.second
               << ",\"battery_remaining\":" << event.battery_remaining
               << "}\n";
    }
    return output.str();
}

} // namespace robot_sim
