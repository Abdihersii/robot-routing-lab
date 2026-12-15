#include "fleet_sim.hpp"

#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    try {
        bool use_astar = false;
        bool simulate = false;
        for (int i = 1; i < argc; ++i) {
            const std::string argument(argv[i]);
            if (argument == "--astar") use_astar = true;
            else if (argument == "--simulate") simulate = true;
            else return 2;
        }

        int height = 0;
        int width = 0;
        if (!(std::cin >> height >> width) || height < 1 || width < 1 || height > 2000 || width > 2000) return 1;
        std::vector<std::string> grid(static_cast<std::size_t>(height));
        for (auto& row : grid) {
            if (!(std::cin >> row) || row.size() != static_cast<std::size_t>(width)) return 1;
        }
        Point start{};
        Point goal{};
        if (!(std::cin >> start.first >> start.second >> goal.first >> goal.second)) return 1;

        const auto path = use_astar ? route_a_star(grid, start, goal) : route(grid, start, goal);
        if (simulate) {
            std::int64_t battery_capacity = 0;
            std::int64_t initial_battery = 0;
            std::int64_t energy_per_move = 0;
            long long fault_transition = 0;
            if (!(std::cin >> battery_capacity >> initial_battery >> energy_per_move >> fault_transition) ||
                fault_transition < 0 || fault_transition > 1000000) return 1;
            if (path.empty()) {
                std::cerr << "no route to simulate\n";
                return 1;
            }
            const robot_sim::SimulationConfig config{
                battery_capacity, energy_per_move, static_cast<std::size_t>(fault_transition)};
            const auto result = robot_sim::simulate_route(0, path, initial_battery, config);
            std::cout << robot_sim::telemetry_jsonl(result.telemetry);
            return 0;
        }

        std::cout << path.size() << "\n";
        for (const auto& [row, column] : path) std::cout << row << " " << column << "\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << "\n";
        return 1;
    }
}
