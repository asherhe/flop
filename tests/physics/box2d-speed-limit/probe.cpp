#include <box2d/box2d.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

extern "C" int probe_capped(b2WorldId, b2BodyId);
extern "C" int probe_pairs(b2WorldId);
extern "C" b2AABB probe_fat_bounds(b2WorldId,b2ShapeId);
constexpr std::array caps{400.f, 1000.f, 2000.f, 4000.f, 1000000.f};
struct Warp { int rate, steps; float dt() const { return rate / (60.f * steps); } };
constexpr std::array warps{Warp{1,1}, Warp{2,2}, Warp{5,5}, Warp{10,8}, Warp{20,8}};
double norm(b2Vec2 v) { return std::hypot(v.x, v.y); }
b2Vec2 pos(b2BodyId b) { auto p = b2Body_GetWorldCenter(b); return {p.x, p.y}; }
b2Vec2 vel(b2BodyId b) { return b2Body_GetLinearVelocity(b); }
float spin(b2BodyId b) { return b2Body_GetAngularVelocity(b); }
struct World {
  b2WorldId id;
  std::vector<b2BodyId> bodies;
  std::vector<b2ShapeId> shapes;
  std::vector<b2Polygon> polys;
  struct Weld { b2JointId id; b2BodyId a,b; b2Vec2 pa,pb; };
  std::vector<Weld> welds;
  World(float cap, bool ccd = true) {
    auto d = b2DefaultWorldDef();
    d.gravity = {0,0};
    d.enableSleep = false;
    d.enableContinuous = ccd;
    d.maximumLinearSpeed = cap;
    id = b2CreateWorld(&d);
  }
  ~World() { b2DestroyWorld(id); }
  b2BodyId body(float x, float y, float vx, float vy, float mass = 1, float hx = 1,
                float hy = 1, float angle = 0, float w = 0, float e = 0, float friction = .6f) {
    auto d = b2DefaultBodyDef();
    d.type = b2_dynamicBody;
    d.position = {x,y};
    d.linearVelocity = {vx,vy};
    d.rotation = b2MakeRot(angle);
    d.angularVelocity = w;
    auto b = b2CreateBody(id, &d);
    auto s = b2DefaultShapeDef();
    s.material.restitution = e;
    s.material.friction = friction;
    s.enableContactEvents = true;
    auto poly = b2MakeBox(hx,hy);
    bodies.push_back(b);
    polys.push_back(poly);
    shapes.push_back(b2CreatePolygonShape(b,&s,&poly));
    b2Body_SetMassData(b, {mass, {0,0}, mass * (hx*hx+hy*hy)/3});
    return b;
  }
  void weld(b2BodyId a, b2BodyId b, bool bad = false) {
    auto d = b2DefaultWeldJointDef();
    d.base.bodyIdA = a;
    d.base.bodyIdB = b;
    const auto offset = b2MulSV(.5f,b2Sub( pos(b),pos(a)));
    d.base.localFrameA.p = bad ? b2Vec2{0,0} : offset;
    d.base.localFrameB.p = bad ? b2Vec2{0,0} : b2Neg(offset);
    d.linearHertz = 8;
    d.angularHertz = 6;
    d.linearDampingRatio = d.angularDampingRatio = 1;
    welds.push_back({b2CreateWeldJoint(id,&d),a,b,d.base.localFrameA.p,d.base.localFrameB.p});
  }
};
struct State { double x{},y{},vx{},vy{},momentum_x{},momentum_y{}, L{}, E{}, internal{}, mass{}; };
State state(const World& s) {
  State a;
  for (auto b : s.bodies) {
    double m = b2Body_GetMass(b);
    a.mass += m;
    a.x += m * pos(b).x;
    a.y += m * pos(b).y;
    a.momentum_x += m * vel(b).x;
    a.momentum_y += m * vel(b).y;
  }
  a.x /= a.mass;
  a.y /= a.mass;
  a.vx = a.momentum_x/a.mass;
  a.vy = a.momentum_y/a.mass;
  for (auto b : s.bodies) {
    const auto p = pos(b), v = vel(b);
    const double m = b2Body_GetMass(b), I = b2Body_GetRotationalInertia(b), w = spin(b);
    const double dx = v.x-a.vx, dy = v.y-a.vy;
    a.L += m*((p.x-a.x)*dy-(p.y-a.y)*dx)+I*w;
    a.internal += .5*(m*(dx*dx+dy*dy)+I*w*w);
    a.E += .5*(m*(double(v.x)*v.x+double(v.y)*v.y)+I*w*w);
  }
  return a;
}
struct Metrics {
  double pre{}, post{}, pre_spin{}, post_spin{}, travel{}, stretch{}, force{}, depth{};
  double impact_time{-1}, impulse{}, last_unsettled{}, max_energy_gain{}, aabb{}, fat_aabb{}, net_travel{};
  size_t capped{}, contacts{}, pairs{}, nonfinite{};
  std::vector<size_t> clips;
  std::vector<b2Vec2> initial_positions;
  size_t step_index{};
};
void step(World& s, float dt, double time, Metrics& m, double e0, int substeps = 4) {
  ++m.step_index;
  std::vector<b2Vec2> p;
  for (auto b : s.bodies) {
    p.push_back(pos(b));
    m.pre = std::max(m.pre,norm(vel(b)));
    m.pre_spin = std::max(m.pre_spin,std::abs(double(spin(b))));
  }
  if (m.initial_positions.empty()) m.initial_positions=p;
  b2World_Step(s.id,dt,substeps);
  for (size_t i=0;i<s.bodies.size();++i) {
    auto b = s.bodies[i];
    const auto speed = norm(vel(b));
    m.nonfinite += !std::isfinite(speed+norm(pos(b))+spin(b));
    m.post = std::max(m.post,speed);
    m.post_spin = std::max(m.post_spin,std::abs(double(spin(b))));
    m.travel = std::max(m.travel,norm(b2Sub(pos(b),p[i])));
    m.net_travel=std::max(m.net_travel,norm(b2Sub(pos(b),m.initial_positions[i])));
    if (probe_capped(s.id,b)) {
      ++m.capped;
      if (std::find(m.clips.begin(),m.clips.end(),i) == m.clips.end()) m.clips.push_back(i);
    }
    const auto bounds = b2Shape_GetBounds(s.shapes[i]);
    m.aabb = std::max(m.aabb,norm(b2Sub(bounds.upperBound,bounds.lowerBound)));
    const auto fat=probe_fat_bounds(s.id,s.shapes[i]);
    m.fat_aabb=std::max(m.fat_aabb,norm(b2Sub(fat.upperBound,fat.lowerBound)));
  }
  double stretch = 0;
  for (const auto& w : s.welds) {
    stretch = std::max(stretch,norm(b2Sub(b2Body_GetWorldPoint(w.a,w.pa),b2Body_GetWorldPoint(w.b,w.pb))));
    m.force = std::max(m.force,norm(b2Joint_GetConstraintForce(w.id)));
  }
  m.stretch = std::max(m.stretch,stretch);
  if (stretch > .001) m.last_unsettled = time+dt;
  m.max_energy_gain = std::max(m.max_energy_gain,state(s).E-e0);
  m.contacts = std::max(m.contacts,size_t(b2World_GetCounters(s.id).contactCount));
  m.pairs = std::max(m.pairs,size_t(probe_pairs(s.id)));
  for (auto shape : s.shapes) {
    std::array<b2ContactData,256> contacts;
    const int n = b2Shape_GetContactData(shape,contacts.data(),int(contacts.size()));
    for (int i=0;i<n;++i) {
      auto& c = contacts[i];
      if (!B2_ID_EQUALS(shape,c.shapeIdA)) continue;
      for (int j=0;j<c.manifold.pointCount;++j) {
        auto& pt = c.manifold.points[j];
        m.depth = std::max(m.depth,double(-pt.separation));
        if (pt.totalNormalImpulse > 1e-5) {
          if (m.impact_time < 0) m.impact_time = time;
          m.impulse += pt.totalNormalImpulse;
        }
      }
    }
  }
}
void output(const Metrics& m, const State& a, const State& b) {
  std::cout << ',' << m.pre << ',' << m.post << ',' << m.pre_spin << ',' << m.post_spin
            << ',' << m.capped << ',';
  for (auto i : m.clips) std::cout << i << '|';
  std::cout << ',' << m.travel << ',' << m.stretch << ',' << m.force << ',' << m.last_unsettled
            << ',' << m.depth << ',' << m.impact_time << ',' << m.impulse << ',' << m.contacts
            << ',' << m.pairs << ',' << m.aabb << ',' << m.nonfinite
            << ',' << b.vx << ',' << b.vy << ',' << b.L-a.L << ',' << b.E-a.E
            << ',' << m.max_energy_gain << ',' << b.internal << ','
            << b.momentum_x-a.momentum_x << ',' << b.momentum_y-a.momentum_y
            << ',' << m.fat_aabb << ',' << m.net_travel;
}
constexpr auto metric_headers =
    "pre_mps,post_mps,pre_spin,post_spin,capped_body_steps,clipped_ids,step_travel_m,stretch_m,"
    "force_N,last_stretch_above_1mm_sec,penetration_m,first_impulse_step_begin_sec,total_normal_impulse,"
    "contacts,persistent_pairs,shape_aabb_diag_m,nonfinite_samples,com_vx,com_vy,delta_L,delta_E,"
    "peak_E_gain,final_internal_E,delta_Px,delta_Py,fat_aabb_diag_m,max_net_travel_m";

void frame() {
  std::cout << "cap,warp,dt,relative_mps,frame_fraction,position_error_m,velocity_error_mps," << metric_headers << '\n';
  for (auto cap:caps) for (auto w:warps) for (float rel:{300,399,401,550,850,1000,2000,4000})
    for (float f:{0.f,.5f,1.f}) {
      World s(cap);
      auto a = s.body(0,-10,-f*rel,0), b = s.body(0,10,(1-f)*rel,0);
      const auto initial=state(s);
      Metrics m;
      const auto dt=w.dt();
      for (int i=0;i<w.steps;++i) step(s,dt,double(i)*dt,m,initial.E);
      std::cout << cap << ',' << w.rate << ',' << dt << ',' << rel << ',' << f << ','
                << std::max(std::abs(pos(a).x+f*rel*w.steps*dt),std::abs(pos(b).x-(1-f)*rel*w.steps*dt)) << ','
                << std::max(std::abs(vel(a).x+f*rel),std::abs(vel(b).x-(1-f)*rel));
      output(m,initial,state(s));
      std::cout << '\n';
    }
}
struct Snapshot { std::vector<b2Vec2> x; std::vector<float> angle; double vx{}, vy{}, L{}, E{}; };
void assemble(World& s, int n, float radius, float tip, float boost, float offset,
              std::string mode) {
  for (int i=0;i<n;++i) {
    const float y=radius*(2.f*i/(n-1)-1.f);
    const float partmass=mode=="heavy_light" && i==0 ? 100 : 1;
    auto b = s.body(offset,y,boost-tip*y/radius,0,partmass,1,1,0,tip/radius);
    if (i>0) s.weld(s.bodies[i-1],b,mode=="bad_weld" || mode=="heavy_light");
  }
  if (mode=="concentrated" || mode=="extreme") {
    const float J=mode=="extreme" ? 100000.f : 200.f*n;
    b2Body_ApplyLinearImpulseToCenter(s.bodies.back(),{J,0},true);
  }
  if (mode=="part_impulse")
    b2Body_ApplyLinearImpulseToCenter(s.bodies.back(),{800,0},true);
  if (mode=="angular") b2Body_ApplyAngularImpulse(s.bodies.back(),500,true);
  if (mode=="distributed")
    for (size_t i=0;i<s.bodies.size();++i) {
      auto b=s.bodies[i];
      b2Body_SetLinearVelocity(b,b2Add(vel(b),{200-150*pos(b).y/radius,0}));
      b2Body_SetAngularVelocity(b,spin(b)+150/radius);
    }
  if (mode=="teleport") {
    auto b=s.bodies.back();
    b2Body_SetTransform(b,{offset+5000,radius},b2Rot_identity);
  }
  if (mode=="impact" || mode=="repeat") {
    s.body(offset-1.9999f,radius+.4f,boost+300,0,5);
    if (mode=="repeat") s.body(offset+1.9999f,-radius-.2f,boost-250,0,5);
  }
  if (mode=="overlap") s.body(offset+.1f,radius+.1f,boost,0,5);
}
Snapshot assembly_run(int n,float r,float tip,float boost,float offset,float cap,Warp w,
                      std::string mode, Metrics& m, State& initial, State& final,
                      const Snapshot* reference,double& pose_error,double& angle_error,
                      int& recenter_count,double& recenter_error) {
  World s(cap);
  assemble(s,n,r,tip,boost,offset,mode);
  initial=state(s);
  const float dt=w.dt();
  Snapshot snapshot;
  double shift=0;
  const int ticks=std::lround(.5f/dt);
  for (int i=0;i<ticks;++i) {
    step(s,dt,double(i)*dt,m,initial.E);
    auto a=state(s);
    for (size_t j=0;j<s.bodies.size();++j) {
      auto b=s.bodies[j];
      const b2Vec2 x{float(pos(b).x-a.x),float(pos(b).y-a.y)};
      const auto angle=b2Rot_GetAngle(b2Body_GetRotation(b));
      if (reference) {
        const auto k=i*s.bodies.size()+j;
        pose_error=std::max(pose_error,norm(b2Sub(x,reference->x[k])));
        angle_error=std::max(angle_error,std::abs(std::remainder(angle-reference->angle[k],2*3.141592653589793)));
      } else {
        snapshot.x.push_back(x);
        snapshot.angle.push_back(angle);
      }
    }
    if (mode=="recenter" && (std::abs(a.x)>100 || std::abs(a.vx)>10)) {
      // Translational shift only. The remaining common boost is the variable being measured.
      if (std::abs(a.x)>100) {
        ++recenter_count;
        for (auto b:s.bodies) {
          const auto p=pos(b);
          const float x=float(p.x-a.x);
          b2Body_SetTransform(b,{x,p.y},b2Body_GetRotation(b));
          recenter_error=std::max(recenter_error,std::abs(x+a.x-p.x));
        }
        shift+=a.x;
      }
    }
  }
  final=state(s);
  final.x+=shift;
  return snapshot;
}
void assembly() {
  std::cout << "mode,cap,warp,dt,n,radius_m,tip_mps,boost_mps,offset_m,com_vx_difference_mps,relative_pose_max_m,"
               "relative_angle_max_rad,delta_L_vs_zero_boost,internal_E_vs_zero_boost,initial_E,initial_L,"
               "initial_internal_E,recenter_count,recenter_error_m," << metric_headers << '\n';
  auto run=[](int n,float r,float tip,float boost,float offset,Warp w,const std::string& mode) {
    Metrics m; State a,b; double pe=0,ae=0,re=0; int rc=0;
    const auto ref=assembly_run(n,r,tip,0,0,1000000,w,mode,m,a,b,nullptr,pe,ae,rc,re);
    const auto baseline=b;
    for (float cap:caps) {
      m={}; pe=ae=re=0; rc=0;
      assembly_run(n,r,tip,boost,offset,cap,w,mode,m,a,b,&ref,pe,ae,rc,re);
      std::cout << mode << ',' << cap << ',' << w.rate << ',' << w.dt() << ',' << n << ',' << r << ','
                << tip << ',' << boost << ',' << offset << ',' << b.vx-baseline.vx-boost << ',' << pe << ','
                << ae << ',' << b.L-baseline.L << ',' << b.internal-baseline.internal << ',' << a.E << ','
                << a.L << ',' << a.internal << ',' << rc << ',' << re;
      output(m,a,b);
      std::cout << '\n';
    }
  };
  for (auto [n,r] : {std::pair{2,10}, {10,50},{50,100},{100,250}})
    for (float tip:{10,50,150,400,500}) for(float boost:{0,300,400,1000,2000,4000})
      for(auto w:{warps.front(),warps.back()}) run(n,r,tip,boost,0,w,"spin");
  for (auto w:warps) for (auto [n,r]:{std::pair{2,10},{10,50},{50,100},{100,250}})
    for (auto mode:{"concentrated","part_impulse","distributed","angular","impact","repeat","overlap","teleport","bad_weld","heavy_light","extreme","invalid"})
      run(n,r,0,std::string(mode)=="invalid" ? 100000 : 0,0,w,mode);
  for (auto w:warps) for (float offset:{100,1000,10000,16000}) for(auto mode:{"spin","recenter"})
    run(10,50,50,1000,offset,w,mode);
  for (auto w:warps) run(2,2,300,0,0,w,"spin");
}
void forces() {
  std::cout << "cap,warp,dt,boost,acceleration,ulp_mps,expected_mps,actual_mps," << metric_headers << '\n';
  for (float cap:caps) for(auto w:warps) for(float boost:{400,1000,2000,4000})
    for(float a:{.001f,.01f,.03f,.1f,1.f}) {
      World s(cap);
      auto b=s.body(0,0,boost,0);
      const auto initial=state(s);
      Metrics m;
      for (int i=0;i<w.steps;++i) {
        b2Body_ApplyForceToCenter(b,{a,0},true);
        step(s,w.dt(),i*w.dt(),m,initial.E);
      }
      std::cout << cap << ',' << w.rate << ',' << w.dt() << ',' << boost << ',' << a << ','
                << std::nextafter(boost,INFINITY)-boost << ',' << a*w.rate/60 << ',' << vel(b).x-boost;
      output(m,initial,state(s));
      std::cout << '\n';
    }
}
void collision() {
  std::cout << "fixture,cap,warp,dt,relative_mps,boost,mass_ratio,restitution,friction,phase,ccd,oracle_sec,"
               "vax,vay,vbx,vby,wa,wb,ideal_vax,ideal_vbx,initial_E,initial_internal_E,response_step_sec,first_response_x," << metric_headers << '\n';
  auto run=[](std::string style,float cap,Warp w,float speed,float boost,float ratio,
              float e,float mu,float phase,bool ccd,bool fine=false) {
    World s(cap,ccd);
    const float dt=w.dt()/(fine ? 32 : 1);
    const bool oblique=style=="oblique";
    const float hx=style=="thin" ? .075f : 1.f;
    const float angle=style=="corner" ? .7853982f : 0;
    const float y=style=="grazing" ? 1.97f : style=="miss" ? 2.1f :
                  style=="edge" ? 1.f : style=="corner" ? 1.1f : 0.f;
    const bool seeded=style=="elastic" || oblique;
    const float x=seeded ? 1.9999f : 2*hx+phase*speed*w.dt()+(style=="corner" ?.41421356f : 0);
    auto a=s.body(-x,y,boost+speed,0,ratio,hx,1,angle,0,e,mu);
    auto b=s.body(0,0,boost,oblique?350:0,1,hx,1,0,0,e,mu);
    const auto initial=state(s);
    const float duration=std::max(.18f,(x+5)/speed);
    b2ShapeCastPairInput oracle{};
    const auto& ap=s.polys[0]; const auto& bp=s.polys[1];
    oracle.proxyA=b2MakeProxy(bp.vertices,bp.count,bp.radius);
    oracle.proxyB=b2MakeProxy(ap.vertices,ap.count,ap.radius);
    oracle.transform=b2InvMulTransforms(b2Body_GetTransform(b),b2Body_GetTransform(a));

    oracle.translationB={speed*duration,0};
    oracle.maxFraction=1;
    const auto hit=b2CastShape(&oracle);
    Metrics m;
    double response=-1, response_x=0;
    const auto v0=vel(b);
    for (int i=0;i<int(std::ceil(duration/dt));++i) {
      const auto relative_x=pos(b).x-pos(a).x;
      step(s,dt,double(i)*dt,m,initial.E);
      if (response<0 && (norm(b2Sub(vel(b),v0))>.01 || std::abs(spin(b))>.001)) {
        response=double(i)*dt;
        response_x=relative_x;
      }
    }
    const auto va=vel(a), vb=vel(b);
    std::cout << style << (fine?"_fine":"") << ',' << cap << ',' << w.rate << ',' << dt << ','
              << speed << ',' << boost << ',' << ratio << ',' << e << ',' << mu << ',' << phase << ',' << ccd << ','
              << (hit.hit ? hit.fraction*duration : -1) << ',' << va.x << ',' << va.y << ',' << vb.x << ',' << vb.y << ','
              << spin(a) << ',' << spin(b) << ',' << boost+(ratio-e)*speed/(ratio+1) << ','
              << boost+(1+e)*ratio*speed/(ratio+1) << ',' << initial.E << ',' << initial.internal
              << ',' << response << ',' << response_x;
    output(m,initial,state(s));
    std::cout << '\n';
  };
  for (auto w:warps) {
    for (auto cap:caps) {
      for(float ratio:{1,10,100}) for(float e:{0.f,.25f,.5f,1.f})
        run("elastic",cap,w,300,0,ratio,e,0,.2f,true);
      run("oblique",cap,w,350,0,100,0,0,.2f,true);
    }
    for (float speed:{10,30,50,100,120,180,240,300,400,500,600,800})
      for (const auto* fixture:{"head","grazing","edge","corner","thin","miss"})
        for(float phase:{.2f,.8f}) {
          run(fixture,4000,w,speed,0,1,0,.6f,phase,true);
          run(fixture,4000,w,speed,400,1,0,.6f,phase,true);
          run(fixture,4000,w,speed,0,1,0,.6f,phase,true,true);
          if(w.rate==1 || w.rate==20) run(fixture,4000,w,speed,0,1,0,.6f,phase,false);
        }
  }
}
void performance() {
  using Clock=std::chrono::steady_clock;
  std::cout << "fixture,cap,warp,parts,mean_us,p95_us,pairs,contacts,aabb_m,bytes_metric\n";
  for (auto cap:caps) for (auto w:{warps.front(),warps.back()})
    for (int n:{16,64,128,256}) for (std::string mode:{"lone","departing","dense","rotating"}) {
      std::vector<double> costs;
      int pairs=0,contacts=0; double aabb=0; size_t bytes=0;
      for (int repeat=0;repeat<14;++repeat) {
        World s(cap);
        if (mode=="rotating") assemble(s,n,1.1f*n,500,1000,0,"spin");
        else for (int i=0;i<n;++i) {
          const float pitch=mode=="dense" ? 2.1f : 5.f;
          float x=(i%16)*pitch, y=(i/16)*pitch, speed=0;
          if (mode=="lone" && i==0) speed=2000;
          if (mode=="departing" && i%8==0) speed=-5000;
          if (mode=="dense") speed=(i%2==0 ? 1 : -1)*3500;
          s.body(x,y,speed,0);
        }
        for (int j=0;j<8;++j) {
          auto start=Clock::now();
          b2World_Step(s.id,w.dt(),4);
          auto end=Clock::now();
          if (repeat>=2) costs.push_back(std::chrono::duration<double,std::micro>(end-start).count());
          auto c=b2World_GetCounters(s.id);
          pairs=std::max(pairs,probe_pairs(s.id));
          contacts=std::max(contacts,c.contactCount);
          bytes=std::max(bytes,c.byteCount);
          for (auto shape:s.shapes) {
            auto bounds=probe_fat_bounds(s.id,shape);
            aabb=std::max(aabb,norm(b2Sub(bounds.upperBound,bounds.lowerBound)));
          }
        }
      }
      std::ranges::sort(costs);
      std::cout << mode << ',' << cap << ',' << w.rate << ',' << n << ','
                << std::accumulate(costs.begin(),costs.end(),0.)/costs.size() << ','
                << costs[std::ceil(.95*costs.size())-1] << ',' << pairs << ',' << contacts << ',' << aabb << ',' << bytes << '\n';
    }
}
int main(int argc, char** argv) {
  if (argc!=2) return 2;
  std::cout << std::setprecision(10);
  const std::string mode=argv[1];
  if (mode=="frame") frame();
  else if (mode=="assembly") assembly();
  else if (mode=="forces") forces();
  else if (mode=="collision") collision();
  else if (mode=="performance") performance();
  else return 2;
}
