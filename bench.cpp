#include "fleet_sim.hpp"
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using Clock=std::chrono::steady_clock;

template<class Planner>
void measure(const char* name,Planner planner,const std::vector<std::string>& grid,Point start,Point goal){
 constexpr int runs=9;
 std::vector<double> micros;micros.reserve(runs);std::size_t checksum=0;
 for(int i=0;i<runs;++i){const auto begin=Clock::now();const auto path=planner(grid,start,goal);const auto end=Clock::now();micros.push_back(std::chrono::duration<double,std::micro>(end-begin).count());checksum+=path.size();}
 std::sort(micros.begin(),micros.end());std::cout<<name<<" median_us="<<micros[micros.size()/2]<<" runs="<<runs<<" path_cells="<<checksum/runs<<" checksum="<<checksum<<"\n";
}

int main(){
 constexpr int side=320;std::vector<std::string> grid(side,std::string(side,'.'));
 measure("bfs",[](const auto& map,Point start,Point goal){return route(map,start,goal);},grid,{0,0},{side-1,side-1});
 measure("astar",[](const auto& map,Point start,Point goal){return route_a_star(map,start,goal);},grid,{0,0},{side-1,side-1});

 // 64 robots use distinct rows, so the benchmark stresses sequential
 // reservation planning and telemetry without introducing artificial
 // collision failures. The 64x64x64 space-time table is below its 1M-state cap.
 constexpr int fleet_side=64;
 constexpr int robot_count=64;
 std::vector<std::string> fleet_grid(fleet_side,std::string(fleet_side,'.'));
 constexpr int runs=9;
 std::vector<double> millis;millis.reserve(runs);
 std::size_t telemetry_records=0;
 std::uint64_t checksum=0;
 bool have_reference=false;
 for(int run=0;run<runs;++run){
  const auto begin=Clock::now();
  ReservationTable reservations(fleet_side,fleet_side,fleet_side-1);
  std::size_t records=0;
  std::uint64_t run_checksum=0;
  for(int robot=0;robot<robot_count;++robot){
   const auto path=route_time_a_star(fleet_grid,{robot,0},{robot,fleet_side-1},reservations,robot);
   if(path.empty()||!reservations.reserve_path(robot,path))throw std::runtime_error("stress benchmark route reservation failed");
   const auto result=robot_sim::simulate_route(robot,path,200,{200,2,0});
   if(result.status!=robot_sim::RobotStatus::completed)throw std::runtime_error("stress benchmark robot did not complete");
   records+=result.telemetry.size();
   run_checksum+=static_cast<std::uint64_t>(result.energy_used)+static_cast<std::uint64_t>(result.battery_remaining)+result.completed_transitions;
  }
  const auto end=Clock::now();
  if(have_reference&&(records!=telemetry_records||run_checksum!=checksum))throw std::runtime_error("fleet benchmark output was not deterministic");
  millis.push_back(std::chrono::duration<double,std::milli>(end-begin).count());
  telemetry_records=records;checksum=run_checksum;
  have_reference=true;
 }
 std::sort(millis.begin(),millis.end());
 std::cout<<"fleet_sim robots="<<robot_count<<" grid="<<fleet_side<<"x"<<fleet_side
          <<" median_ms="<<millis[millis.size()/2]<<" range_ms="<<millis.front()<<"-"<<millis.back()
          <<" runs="<<runs<<" telemetry_records="<<telemetry_records<<" checksum="<<checksum<<"\n";
}
