#include "ferroclimb_control/stability.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>

namespace ferroclimb_control {
namespace {
struct P2 { double x, y; Eigen::Vector3d p; };
double cross(const P2&a,const P2&b,const P2&c){return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);}
std::vector<P2> hull(std::vector<P2> p) {
  std::sort(p.begin(),p.end(),[](const auto&a,const auto&b){return a.x<b.x || (a.x==b.x&&a.y<b.y);});
  std::vector<P2> h;
  for(const auto&q:p){while(h.size()>=2&&cross(h[h.size()-2],h.back(),q)<=1e-10)h.pop_back();h.push_back(q);}
  const auto lower=h.size();
  for(auto it=p.rbegin()+1;it!=p.rend();++it){while(h.size()>lower&&cross(h[h.size()-2],h.back(),*it)<=1e-10)h.pop_back();h.push_back(*it);}
  if (!h.empty()) {
    h.pop_back();
  }
  return h;
}
}
StabilityResult evaluateStability(const std::vector<FootContact>&cs,const Eigen::Vector3d&com,
 const Eigen::Vector3d&gravity,const SurfaceFrame&s,double minimum,double max_util) {
  StabilityResult out;
  if(!com.allFinite()||!gravity.allFinite()||gravity.norm()<1e-9||!s.normal.allFinite()||
     !s.tangent_x.allFinite()||!s.tangent_y.allFinite()){out.reason="invalid input";return out;}
  const auto n=s.normal.normalized(); const auto tx=s.tangent_x.normalized(); const auto ty=n.cross(tx).normalized();
  std::vector<P2> points;
  for(const auto&c:cs) if(c.position.allFinite()&&c.attached&&c.contact&&!c.slipping&&c.load_utilization<=max_util){
    auto d=c.position-s.origin; points.push_back({d.dot(tx),d.dot(ty),c.position});
  }
  if(points.size()<3){out.reason="fewer than three reliable contacts";return out;}
  auto poly=hull(points); if(poly.size()<3){out.reason="degenerate support region";return out;}
  const double denom=gravity.dot(n); if(std::abs(denom)<1e-8){out.reason="gravity parallel to support plane";return out;}
  const double t=(s.origin-com).dot(n)/denom; out.projected_com=com+t*gravity;
  auto d=out.projected_com-s.origin; P2 q{d.dot(tx),d.dot(ty),{}};
  double margin=std::numeric_limits<double>::infinity();
  for(size_t i=0;i<poly.size();++i){const auto&a=poly[i];const auto&b=poly[(i+1)%poly.size()];
    const double len=std::hypot(b.x-a.x,b.y-a.y); margin=std::min(margin,cross(a,b,q)/len); out.support_polygon.push_back(a.p);}
  out.valid=true;out.margin=margin;out.stable=margin>=minimum;out.reason=out.stable?"stable":"margin below threshold";return out;
}
}  // namespace ferroclimb_control
