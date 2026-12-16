#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include "support/universe_physics_access.hpp"
#include "support/universe_tick_access.hpp"

using namespace flop;
using namespace flop::world;
using test::UniversePhysicsAccess;
using test::UniverseTickAccess;
extern long trace_offset;
extern int trace_flags;
extern double trace_pre,trace_post;

constexpr physics::WeldSettings weld{8,6,1,1};
const std::vector<physics::PartColliders> box{{.polygons={{{-1,-1},{1,-1},{1,1},{-1,1}}}}};
CraftId pod(Universe& u,Vec2d p,Vec2d v) {
  craft::CraftConfig cfg{"Pod",craft::CraftOrbitState{"Root",{p,v},0},{},{{"Pod","pod","Pod",{},0,{},{}}}};
  cfg.parts.front().plugins.push_back({"CommandPlugin",true,craft::plugin::CommandConfig{true},"pilot"});
  cfg.plugins_resolved=true;
  return u.add_craft(std::move(cfg),{{"Pod","Pod",10,true,{},{},box.front()}});
}
struct Warp { int rate,steps; double dt() const {return rate/(60.*steps);} };
void run(std::string mode,Warp w,double speed,double f,double offset) {
  const auto trace_begin=trace_offset;
  trace_flags=0;
  trace_pre=trace_post=0;
  const bool automatic=mode=="auto" || mode=="controlled" || mode=="flyby";
  Universe u({.bodies={{"Root",3e6,9.8,86400,{}}},.physics={.enabled=automatic}});
  auto a=pod(u,{3e6,0},{0,5000-f*speed});
  auto b=pod(u,{3e6+offset,(mode=="flyby" ? 35. : 0.)},
               {0,5000+(mode=="flyby" ? -1 : 1)*(1-f)*speed});
  const auto *identity=&u.craft(b);
  auto frame_anchor=f==0 ? a : (f==1 ? b : pod(u,{3e6,200},{0,5000}));
  const RecenterThresholds thresholds=mode=="delayed" ? RecenterThresholds{1e8,1e8} : RecenterThresholds{100,10};
  const auto attach=mode=="shadow" ? LocalPhysicsPolicy::event_driven : LocalPhysicsPolicy::manual;
  if (!automatic)
    UniversePhysicsAccess::enable(u,a,frame_anchor,box,weld,thresholds,4,attach);
  if (!automatic && mode!="late") UniversePhysicsAccess::add(u,b,box,weld,attach);
  auto a_seed=u.craft(a).orbit_state(), b_seed=u.craft(b).orbit_state();
  auto apply=[&](CraftId id, orbit::OrbitState& ref,double dv) {
    auto world=const_cast<physics::PhysicsNeighborhood*>(UniversePhysicsAccess::neighborhood(u,id));
    const auto live=u.sample_live_craft(id).value();
    ref={u.ut_sec(),live.state,live.output_origin_id};
    ref.state.velocity.y+=dv;
    world->apply_impulse_at_part_center(id,0,{0,10*dv});
  };
  std::optional<ControlSessionId> sa,sb;
  if (mode=="controlled" || mode=="flyby") {
    sa=u.open_control(a);
    sb=u.open_control(b);
  }
  double errx=0,errv=0, frame_dv=0, previous_frame_y=0;
  double relative_before=0, relative_after=0;
  int blocked=0, joined=0, auth=0, resident=0, starts=0, releases=0, recentered=0;
  bool last_b=false;
  const int count=(mode=="auto" || mode=="controlled") ? std::max(1,int(std::ceil(.8/w.dt())))
                                                       : std::max(2,w.steps);
  for (int i=0;i<count;++i) {
    if (i==1 && mode=="late") UniversePhysicsAccess::add(u,b,box,weld);
    if (i==1 && mode=="depart") apply(b,b_seed,250);
    if (i==1 && mode=="actuation") {
      const auto live=u.sample_live_craft(b).value();
      b_seed={u.ut_sec(),live.state,live.output_origin_id};
      b_seed.state.velocity.y+=250;
      auto crafts=u.crafts();
      (*std::next(crafts.begin())).newtonian().apply_force_at_part(0,{},{0,2500/w.dt()});
    }
    if (i==1 && (mode=="recenter" || mode=="delayed")) {
      apply(a,a_seed,150);
      apply(b,b_seed,150);
    }
    const auto *before=UniversePhysicsAccess::neighborhood(u,a);
    if (before) {
      previous_frame_y=before->snapshot().origin.state.velocity.y;
      relative_before=before->part_state(a,0).velocity_m_per_s.y;
    }
    auto tick=UniverseTickAccess::tick(u,w.dt());
    if (tick.blocked) {++blocked;break;}
    const auto *wa=UniversePhysicsAccess::neighborhood(u,a);
    const auto *wb=UniversePhysicsAccess::neighborhood(u,b);
    starts+=!last_b && wb;
    releases+=last_b && !wb;
    last_b=bool(wb);
    if (wa && wa==wb) ++joined;
    if (wb) ++resident;
    if (UniversePhysicsAccess::authoritative(u,b)) ++auth;
    if (wa && before==wa) {
      const double dv=wa->snapshot().origin.state.velocity.y-previous_frame_y;
      if (std::abs(dv)>9) ++recentered;
      frame_dv=std::max(frame_dv,std::abs(dv));
      relative_after=wa->part_state(a,0).velocity_m_per_s.y;
    }
    for (auto [id,seed]:{std::pair{a,a_seed},std::pair{b,b_seed}}) {
      const auto actual=u.sample_live_craft(id).value();
      const auto expected=orbit::UniversalPropagator(
          u.orbital_origins().origin(seed.origin_id).gravitational_parameter,seed).state_at(u.ut_sec());
      errx=std::max(errx,(actual.state.position-expected.position).length());
      errv=std::max(errv,(actual.state.velocity-expected.velocity).length());
    }
  }
  std::cout << std::getenv("FLOP_PROBE_CAP") << ',' << mode << ',' << w.rate << ',' << w.dt() << ','
            << speed << ',' << f << ',' << offset << ',' << errx << ',' << errv << ',' << u.ut_sec() << ','
            << joined << ',' << resident << ',' << auth << ',' << starts << ',' << releases << ',' << blocked
            << ',' << recentered << ',' << frame_dv << ',' << relative_before << ',' << relative_after << ','
            << sa.has_value() << ',' << sb.has_value() << ',' << (&u.craft(b)==identity)
            << ',' << (sa && u.session_for_craft(a)==*sa) << ',' << (sb && u.session_for_craft(b)==*sb)
            << ',' << trace_flags << ',' << trace_pre << ',' << trace_post << ',' << trace_begin << ',' << trace_offset
            << '\n';
}
int main() {
  std::cout << std::setprecision(10)
            << "cap,mode,warp,dt,relative_mps,frame_fraction,offset_m,max_committed_dx,max_committed_dv,"
               "ut,joined_steps,resident_b_steps,authoritative_b_steps,starts_b,releases_b,blocked,recenter_count,"
               "max_frame_delta_vy,last_before_anchor_vy,last_after_anchor_vy,session_a_opened,session_b_opened,"
               "identity_b_preserved,session_a_preserved,session_b_preserved,flags_total,max_pre_mps,max_post_mps,"
               "trace_byte_begin,trace_byte_end\n";
  for (auto w:{Warp{1,1},Warp{2,2},Warp{5,5},Warp{10,8},Warp{20,8}}) {
    for (double speed:{300,399,401,550,850,1000,2000,4000})
      for (double f:{0.,.5,1.}) run("manual",w,speed,f,20);
    for (double speed:{300,550,850,2000}) {
      run("late",w,speed,0,20);
      run("shadow",w,speed,0,20);
      run("depart",w,speed,0,20);
      run("actuation",w,speed,0,20);
      run("auto",w,speed,0,4);
      run("controlled",w,speed,0,4);
      run("flyby",w,speed,0,4);
    }
    for (double offset:{100,1000,10000,16000}) {
      run("recenter",w,300,0,offset);
      run("delayed",w,300,0,offset);
    }
  }
}
