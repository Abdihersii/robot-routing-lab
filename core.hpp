#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
using Point=std::pair<int,int>;

namespace robot_detail {
inline std::pair<int,int> dimensions(const std::vector<std::string>& g){
 if(g.empty()||g[0].empty()||g.size()>2000||g[0].size()>2000)throw std::invalid_argument("invalid grid");
 const int h=static_cast<int>(g.size()),w=static_cast<int>(g[0].size());
 for(const auto& row:g)if(row.size()!=static_cast<std::size_t>(w)||row.find_first_not_of(".#")!=std::string::npos)throw std::invalid_argument("invalid row");
 return {h,w};
}
inline bool traversable(const std::vector<std::string>& g,Point p){return p.first>=0&&p.second>=0&&p.first<static_cast<int>(g.size())&&p.second<static_cast<int>(g[0].size())&&g[p.first][p.second]=='.';}
inline int manhattan(Point a,Point b){return std::abs(a.first-b.first)+std::abs(a.second-b.second);}
}

inline std::vector<Point> route(const std::vector<std::string>& g,Point s,Point t){
 const auto [h,w]=robot_detail::dimensions(g);auto ok=[&](Point p){return robot_detail::traversable(g,p);};if(!ok(s)||!ok(t))throw std::invalid_argument("blocked endpoint");
 auto id=[&](Point p){return p.first*w+p.second;};std::vector<int> parent(h*w,-1);std::queue<Point> q;q.push(s);parent[id(s)]=id(s);constexpr int dr[]={1,-1,0,0},dc[]={0,0,1,-1};
 while(!q.empty()){auto p=q.front();q.pop();if(p==t)break;for(int k=0;k<4;++k){Point v={p.first+dr[k],p.second+dc[k]};if(ok(v)&&parent[id(v)]<0){parent[id(v)]=id(p);q.push(v);}}}
 if(parent[id(t)]<0)return {};
 std::vector<Point> path;for(int i=id(t);;i=parent[i]){path.push_back({i/w,i%w});if(i==id(s))break;}std::reverse(path.begin(),path.end());return path;
}

inline std::vector<Point> route_a_star(const std::vector<std::string>& g,Point s,Point t){
 const auto [h,w]=robot_detail::dimensions(g);if(!robot_detail::traversable(g,s)||!robot_detail::traversable(g,t))throw std::invalid_argument("blocked endpoint");
 const int cells=h*w;auto id=[&](Point p){return p.first*w+p.second;};
 struct Node{int f,g,cell;std::uint64_t sequence;};
 struct Later{bool operator()(const Node& a,const Node& b)const{return a.f!=b.f?a.f>b.f:(a.g!=b.g?a.g<b.g:a.sequence>b.sequence);}};
 std::priority_queue<Node,std::vector<Node>,Later> open;std::vector<int> parent(cells,-1),cost(cells,std::numeric_limits<int>::max());
 const int start=id(s),goal=id(t);std::uint64_t sequence=0;cost[start]=0;parent[start]=start;open.push({robot_detail::manhattan(s,t),0,start,sequence++});constexpr int dr[]={1,-1,0,0},dc[]={0,0,1,-1};
 while(!open.empty()){
  const Node current=open.top();open.pop();if(current.g!=cost[current.cell])continue;if(current.cell==goal)break;
  const Point p={current.cell/w,current.cell%w};
  for(int k=0;k<4;++k){Point v={p.first+dr[k],p.second+dc[k]};if(!robot_detail::traversable(g,v))continue;const int next=id(v),next_cost=current.g+1;if(next_cost<cost[next]){cost[next]=next_cost;parent[next]=current.cell;open.push({next_cost+robot_detail::manhattan(v,t),next_cost,next,sequence++});}}
 }
 if(parent[goal]<0)return {};
 std::vector<Point> path;for(int cell=goal;;cell=parent[cell]){path.push_back({cell/w,cell%w});if(cell==start)break;}std::reverse(path.begin(),path.end());return path;
}

// Time-indexed simulation-only reservations. A robot remains at its goal for
// the rest of the table horizon. Conflicting reservations return false before
// writes; allocation exceptions during inserts roll back all reservations
// inserted by that call.
// Callers must reserve a path already validated as traversable on the map.
class ReservationTable{
 public:
  ReservationTable(int height,int width,int horizon):height_(height),width_(width),horizon_(horizon){
   if(height<1||width<1||height>2000||width>2000||horizon<0||horizon>1000000)throw std::invalid_argument("invalid reservation dimensions or horizon");
   const std::uint64_t cells=static_cast<std::uint64_t>(height)*static_cast<std::uint64_t>(width);
   if(cells*(static_cast<std::uint64_t>(horizon)+1)>1000000ULL)throw std::invalid_argument("reservation state limit exceeded");
  }
  int height()const{return height_;}
  int width()const{return width_;}
  int horizon()const{return horizon_;}
  bool reserve_path(int robot,const std::vector<Point>& path){
   if(robot<0||path.empty()||path.size()>static_cast<std::size_t>(horizon_)+1)throw std::invalid_argument("invalid reservation path");
   for(std::size_t i=0;i<path.size();++i){if(!valid(path[i]))throw std::invalid_argument("path outside reservation map");if(i&&robot_detail::manhattan(path[i-1],path[i])>1)throw std::invalid_argument("path contains a non-adjacent move");}
   auto committed=committed_paths_.find(robot);
   if(committed!=committed_paths_.end())return committed->second==path;
   for(std::size_t time=0;time<path.size();++time){if(!vertex_free(path[time],static_cast<int>(time),robot))return false;if(time&&!transition_free(path[time-1],path[time],static_cast<int>(time),robot))return false;}
   for(std::size_t time=path.size();time<=static_cast<std::size_t>(horizon_);++time)if(!vertex_free(path.back(),static_cast<int>(time),robot))return false;
   std::vector<std::uint64_t> inserted_vertices,inserted_edges;
   inserted_vertices.reserve(static_cast<std::size_t>(horizon_)+1);inserted_edges.reserve(path.size()-1);
   try{
    for(std::size_t time=0;time<path.size();++time){const auto key=vertex_key(path[time],static_cast<int>(time));if(vertices_.emplace(key,robot).second)inserted_vertices.push_back(key);}
    for(std::size_t time=1;time<path.size();++time){const auto key=edge_key(path[time-1],path[time],static_cast<int>(time));if(edges_.emplace(key,robot).second)inserted_edges.push_back(key);}
    for(std::size_t time=path.size();time<=static_cast<std::size_t>(horizon_);++time){const auto key=vertex_key(path.back(),static_cast<int>(time));if(vertices_.emplace(key,robot).second)inserted_vertices.push_back(key);}
    committed_paths_.emplace(robot,path);
   }catch(...){
    for(const auto key:inserted_vertices)vertices_.erase(key);
    for(const auto key:inserted_edges)edges_.erase(key);
    committed_paths_.erase(robot);
    throw;
   }
   return true;
  }
  const std::vector<Point>* committed_path(int robot)const{auto it=committed_paths_.find(robot);return it==committed_paths_.end()?nullptr:&it->second;}
  bool vertex_free(Point p,int time,int robot)const{if(!valid(p)||time<0||time>horizon_)return false;auto it=vertices_.find(vertex_key(p,time));return it==vertices_.end()||it->second==robot;}
  bool transition_free(Point from,Point to,int arrival_time,int robot)const{
   if(arrival_time<1||arrival_time>horizon_)return false;
   auto it=edges_.find(edge_key(to,from,arrival_time));return it==edges_.end()||it->second==robot;
  }
 private:
  bool valid(Point p)const{return p.first>=0&&p.second>=0&&p.first<height_&&p.second<width_;}
  std::uint64_t cell_id(Point p)const{return static_cast<std::uint64_t>(p.first)*static_cast<std::uint64_t>(width_)+static_cast<std::uint64_t>(p.second);}
  std::uint64_t vertex_key(Point p,int time)const{return static_cast<std::uint64_t>(time)*static_cast<std::uint64_t>(height_)*static_cast<std::uint64_t>(width_)+cell_id(p);}
  std::uint64_t edge_key(Point from,Point to,int time)const{
   const int dr=to.first-from.first,dc=to.second-from.second;int direction=4;
   if(dr==1)direction=0;else if(dr==-1)direction=1;else if(dc==1)direction=2;else if(dc==-1)direction=3;
   const std::uint64_t cells=static_cast<std::uint64_t>(height_)*static_cast<std::uint64_t>(width_);
   return (static_cast<std::uint64_t>(time)*cells+cell_id(from))*5ULL+static_cast<std::uint64_t>(direction);
  }
  int height_,width_,horizon_;
  std::unordered_map<std::uint64_t,int> vertices_;
  std::unordered_map<std::uint64_t,int> edges_;
  std::unordered_map<int,std::vector<Point>> committed_paths_;
};

inline std::vector<Point> route_time_a_star(const std::vector<std::string>& g,Point s,Point t,const ReservationTable& reservations,int robot){
 const auto [h,w]=robot_detail::dimensions(g);if(h!=reservations.height()||w!=reservations.width())throw std::invalid_argument("grid and reservations differ");
 if(robot<0)throw std::invalid_argument("invalid robot id");
 if(!robot_detail::traversable(g,s)||!robot_detail::traversable(g,t))throw std::invalid_argument("blocked endpoint");
 if(const auto* committed=reservations.committed_path(robot)){if(committed->front()!=s||committed->back()!=t)return {};for(const auto& point:*committed)if(!robot_detail::traversable(g,point))return {};return *committed;}
 const int cells=h*w,horizon=reservations.horizon();const std::size_t states=static_cast<std::size_t>(cells)*(static_cast<std::size_t>(horizon)+1);
 if(!reservations.vertex_free(s,0,robot))return {};
 struct Node{int f,time,cell;std::uint64_t sequence;};struct Later{bool operator()(const Node& a,const Node& b)const{return a.f!=b.f?a.f>b.f:(a.time!=b.time?a.time<b.time:a.sequence>b.sequence);}};
 std::priority_queue<Node,std::vector<Node>,Later> open;std::vector<std::int64_t> parent(states,-1);auto id=[&](Point p){return p.first*w+p.second;};auto state=[&](int time,int cell){return static_cast<std::size_t>(time)*static_cast<std::size_t>(cells)+static_cast<std::size_t>(cell);};
 const int start=id(s),goal=id(t);std::uint64_t sequence=0;parent[state(0,start)]=static_cast<std::int64_t>(state(0,start));open.push({robot_detail::manhattan(s,t),0,start,sequence++});constexpr int dr[]={1,-1,0,0,0},dc[]={0,0,1,-1,0};
 while(!open.empty()){
  const Node current=open.top();open.pop();const Point p={current.cell/w,current.cell%w};
  if(current.cell==goal){bool can_hold=true;for(int time=current.time;time<=horizon;++time)if(!reservations.vertex_free(p,time,robot)){can_hold=false;break;}if(can_hold){std::vector<Point> path;std::int64_t cursor=static_cast<std::int64_t>(state(current.time,current.cell));for(;;){const int cell=static_cast<int>(cursor%cells);path.push_back({cell/w,cell%w});if(cursor==parent[static_cast<std::size_t>(cursor)])break;cursor=parent[static_cast<std::size_t>(cursor)];}std::reverse(path.begin(),path.end());return path;}}
  if(current.time>=horizon)continue;
  const int next_time=current.time+1;
  for(int k=0;k<5;++k){Point v={p.first+dr[k],p.second+dc[k]};if(!robot_detail::traversable(g,v)||!reservations.vertex_free(v,next_time,robot)||!reservations.transition_free(p,v,next_time,robot))continue;const int next=id(v);const auto next_state=state(next_time,next);if(parent[next_state]>=0)continue;parent[next_state]=static_cast<std::int64_t>(state(current.time,current.cell));open.push({next_time+robot_detail::manhattan(v,t),next_time,next,sequence++});}
 }
 return {};
}
