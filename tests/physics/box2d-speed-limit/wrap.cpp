#include <box2d/box2d.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

extern "C" int probe_bodies(b2WorldId, b2BodyId*, int);
extern "C" int probe_capped(b2WorldId,b2BodyId);
extern "C" b2WorldId __real_b2CreateWorld(const b2WorldDef*);
extern "C" void __real_b2World_Step(b2WorldId,float,int);

extern "C" b2WorldId __wrap_b2CreateWorld(const b2WorldDef* def) {
  auto d=*def;
  if (auto cap=std::getenv("FLOP_PROBE_CAP"); cap && d.maximumLinearSpeed==400)
    d.maximumLinearSpeed=std::strtof(cap,nullptr);
  return __real_b2CreateWorld(&d);
}

struct Sample {
  float x,y,vx,vy,w,c,s,prex,prey,prew;
  int capped;
};
long trace_offset=0;
int trace_flags=0;
double trace_pre=0,trace_post=0;
extern "C" void __wrap_b2World_Step(b2WorldId id,float dt,int n) {
  static auto trace= [] {
    const auto* p=std::getenv("FLOP_PROBE_TRACE");
    return p ? std::fopen(p,"wb") : nullptr;
  }();
  if (!trace) {
    __real_b2World_Step(id,dt,n);
    return;
  }
  std::array<b2BodyId,4096> bodies;
  const int count=probe_bodies(id,bodies.data(),int(bodies.size()));
  std::array<Sample,4096> samples{};
  for (int i=0;i<count;++i) {
    const auto v=b2Body_GetLinearVelocity(bodies[i]);
    samples[i].prex=v.x;
    samples[i].prey=v.y;
    samples[i].prew=b2Body_GetAngularVelocity(bodies[i]);
    trace_pre=std::max(trace_pre,std::hypot(double(v.x),double(v.y)));
  }
  __real_b2World_Step(id,dt,n);
  std::fwrite(&count,sizeof(count),1,trace);
  std::fwrite(&dt,sizeof(dt),1,trace);
  for (int i=0;i<count;++i) {
    const auto b=bodies[i];
    const auto p=b2Body_GetPosition(b);
    const auto v=b2Body_GetLinearVelocity(b);
    const auto rotation=b2Body_GetRotation(b);
    auto& s=samples[i];
    s.x=p.x; s.y=p.y; s.vx=v.x; s.vy=v.y; s.w=b2Body_GetAngularVelocity(b);
    s.c=rotation.c; s.s=rotation.s; s.capped=probe_capped(id,b);
    trace_flags+=s.capped;
    trace_post=std::max(trace_post,std::hypot(double(v.x),double(v.y)));
  }
  std::fwrite(samples.data(),sizeof(Sample),count,trace);
  trace_offset=std::ftell(trace);
}
