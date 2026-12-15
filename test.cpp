#include "core.hpp"
#include "fleet_sim.hpp"
#include <cassert>
#include <cstdint>
#include <limits>
int main(){
 const std::vector<std::string> grid={"...",".#.","..."};
 auto p=route(grid,{0,0},{2,2});assert(p.size()==5);assert((p.front()==Point{0,0}));assert((p.back()==Point{2,2}));for(auto v:p)assert((v!=Point{1,1}));assert(route({".#."},{0,0},{0,2}).empty());bool failed=false;try{route({"#"},{0,0},{0,0});}catch(const std::invalid_argument&){failed=true;}assert(failed);
 const auto path_is_traversable=[](const auto& map,const auto& path){if(path.empty())return false;for(std::size_t i=0;i<path.size();++i){const auto [r,c]=path[i];if(r<0||c<0||r>=static_cast<int>(map.size())||c>=static_cast<int>(map[0].size())||map[r][c]!='.')return false;if(i&&robot_detail::manhattan(path[i-1],path[i])>1)return false;}return true;};
 assert(path_is_traversable(grid,p));

 // A* remains shortest on the same static map as the legacy BFS.
 const auto astar=route_a_star(grid,{0,0},{2,2});
 assert(astar.size()==p.size());assert((astar.front()==Point{0,0}));assert((astar.back()==Point{2,2}));
 assert(path_is_traversable(grid,astar));
 assert(route_a_star({".#."},{0,0},{0,2}).empty());
 std::uint32_t seed=1;
 for(int sample=0;sample<64;++sample){
  std::vector<std::string> map(8,std::string(9,'.'));
  for(auto& row:map)for(auto& cell:row){seed=seed*1664525U+1013904223U;if(seed%5U==0U)cell='#';}
  map[0][0]='.';map[7][8]='.';
  const auto breadth=route(map,{0,0},{7,8});const auto heuristic=route_a_star(map,{0,0},{7,8});
  assert(breadth.size()==heuristic.size());
 }

 // Reservations prevent both same-cell occupancy and head-on edge swaps.
 ReservationTable swap_table(2,2,1);
 assert(swap_table.reserve_path(1,{{0,0},{0,1}}));
 assert(!swap_table.reserve_path(2,{{0,1},{0,0}}));
 ReservationTable vertex_table(2,2,1);
 assert(vertex_table.reserve_path(1,{{0,0},{0,1}}));
 assert(!vertex_table.reserve_path(2,{{1,1},{0,1}}));
 ReservationTable transactional(2,2,2);
 assert(transactional.reserve_path(1,{{0,0},{0,1}}));
 assert(!transactional.reserve_path(2,{{0,1},{0,0}}));
 assert(transactional.reserve_path(2,{{1,0},{1,1}}));
 ReservationTable committed(2,3,2);
 const std::vector<Point> original_path={{0,0},{0,1}};
 assert(committed.reserve_path(7,original_path));
 assert(committed.reserve_path(7,original_path));
 assert(!committed.reserve_path(7,{{1,0},{1,1}}));
 assert(!committed.reserve_path(8,{{1,1},{0,1}}));
 assert(committed.reserve_path(8,{{1,0},{1,1}}));

 // A* finds a timed detour/wait for a second robot sharing a corridor.
 const std::vector<std::string> open={"....","....","...."};
 ReservationTable table(3,4,12);
 const auto first=route_time_a_star(open,{1,0},{1,2},table,1);
 assert(first.size()==3);assert(path_is_traversable(open,first));assert(table.reserve_path(1,first));
 assert(route_time_a_star(open,{1,0},{1,2},table,1)==first);
 assert(route_time_a_star(open,{1,0},{1,1},table,1).empty());
 auto changed_map=open;changed_map[1][1]='#';
 assert(route_time_a_star(changed_map,{1,0},{1,2},table,1).empty());
 const auto second=route_time_a_star(open,{1,2},{1,0},table,2);
 assert(!second.empty());assert((second.front()==Point{1,2}));assert((second.back()==Point{1,0}));
 assert(path_is_traversable(open,second));
 assert(table.reserve_path(2,second));
 assert(!table.reserve_path(3,first));

 // Route execution is deterministic and consumes integer battery units only
 // for movement transitions (wait actions consume no energy).
 const std::vector<Point> simulated_path={{0,0},{0,1},{0,1},{0,2}};
 const robot_sim::SimulationConfig config{10,2,0};
 const auto completed=robot_sim::simulate_route(4,simulated_path,5,config);
 assert(completed.status==robot_sim::RobotStatus::completed);
 assert(completed.position==Point(0,2));
 assert(completed.battery_remaining==1);
 assert(completed.energy_used==4);
 assert(completed.planned_transitions==3);
 assert(completed.completed_transitions==3);
 assert(completed.telemetry.size()==5);
 assert(completed.telemetry[2].kind==robot_sim::TelemetryKind::wait);
 const auto repeated=robot_sim::simulate_route(4,simulated_path,5,config);
 assert(robot_sim::telemetry_jsonl(completed.telemetry)==robot_sim::telemetry_jsonl(repeated.telemetry));

 const auto depleted=robot_sim::simulate_route(5,{{1,0},{1,1},{1,2}},3,{5,2,0});
 assert(depleted.status==robot_sim::RobotStatus::battery_depleted);
 assert(depleted.position==Point(1,1));
 assert(depleted.battery_remaining==1);
 assert(depleted.energy_used==2);
 assert(depleted.completed_transitions==1);
 assert(depleted.telemetry.back().kind==robot_sim::TelemetryKind::battery_depleted);

 const auto faulted=robot_sim::simulate_route(6,{{2,0},{2,1},{2,2}},8,{8,2,2});
 assert(faulted.status==robot_sim::RobotStatus::faulted);
 assert(faulted.position==Point(2,1));
 assert(faulted.battery_remaining==6);
 assert(faulted.completed_transitions==1);
 assert(faulted.telemetry.back().kind==robot_sim::TelemetryKind::injected_fault);

 const auto rejects=[](auto operation){bool rejected=false;try{operation();}catch(const std::invalid_argument&){rejected=true;}return rejected;};
 assert(rejects([&]{robot_sim::simulate_route(-1,{{0,0}},1,{1,1,0});}));
 assert(rejects([&]{robot_sim::simulate_route(1,{{0,0}},1,{0,1,0});}));
 assert(rejects([&]{robot_sim::simulate_route(1,{{0,0}},2,{1,1,0});}));
 assert(rejects([&]{robot_sim::simulate_route(1,{{0,0}},1,{1,0,0});}));
 assert(rejects([&]{robot_sim::simulate_route(1,{},1,{1,1,0});}));
 assert(rejects([&]{robot_sim::simulate_route(1,{{0,0},{2,2}},1,{1,1,0});}));
 assert(rejects([&]{robot_sim::simulate_route(1,{{0,0},{0,1}},1,{1,1,2});}));
 assert(rejects([&]{robot_sim::simulate_route(1,{{-1,0}},1,{1,1,0});}));
 assert(rejects([&]{robot_sim::simulate_route(1,{{2000,0}},1,{1,1,0});}));
 const auto maximum=std::numeric_limits<std::int64_t>::max();
 const auto full_scale=robot_sim::simulate_route(9,{{0,0},{0,1}},maximum,{maximum,maximum,0});
 assert(full_scale.status==robot_sim::RobotStatus::completed);
 assert(full_scale.battery_remaining==0);
 assert(full_scale.energy_used==maximum);
}
