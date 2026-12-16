// Uses the same fixtures, indexed cast, and world-step path as the dynamic-collision study.
enum SustainedPolicy { f0, f1, f2, f3, f4, uniform };
constexpr std::array sustained_names{"F0", "F1", "F2", "F3", "F4", "uniform"};
constexpr float quiet_speed = 0.05f;
constexpr float quiet_hold = 0.010f;
constexpr float max_fine_step = 1.0f / 240.0f;
constexpr float min_fine_step = 0.000001f;
constexpr int max_segment_steps = 32768;
constexpr float compression_horizon = 1.0f;

struct SustainedCase {
  const char *name;
  Scenario setup;
  bool compression{};
  bool free_weld{};
  float horizon{};
};

struct SolverTuning {
  float uniform_step = 0.0001f;
  float contact_hertz = 30;
  float push_speed = 3;
  float weld_linear = 8;
  float weld_angular = 6;
};

constexpr std::array sustained_cases{
    SustainedCase{"triple-100", {100, 20, 0.2f, head, striker, single, none, 100, 3}},
    SustainedCase{"triple-1000", {1000, 20, 0.2f, head, midpoint, single, none, 100, 3}},
    SustainedCase{"long-compound", {1000, 20, 0.5f, edge, target, compound, long_assembly, 1, 2}},
    SustainedCase{"long-weld", {500, 10, 0.8f, head, boosted, welded, long_assembly, 1, 2}},
    SustainedCase{"centered", {300, 1, 0.5f, head, target, single, none, 1, 2}},
    SustainedCase{"thin-graze", {300, 20, 0.5f, thin_grazing, target, single, none, 1, 2}},
    SustainedCase{"compression", {30, 20, 0.5f, head, target, single, none, 1, 3}, true},
    SustainedCase{"matched-compound", {500, 10, 0.8f, head, boosted, compound, long_assembly, 1, 2}},
    SustainedCase{"free-weld", {500, 10, 0.8f, head, boosted, welded, long_assembly, 1, 2}, false, true},
    SustainedCase{"long-weld-stretch", {1000, 1, 0.8f, edge, midpoint, welded, long_assembly, 1, 2}},
};

using ProbeClock = std::chrono::steady_clock;

double elapsed_us(ProbeClock::time_point start) {
  return std::chrono::duration<double, std::micro>(ProbeClock::now() - start).count();
}

struct ContactSample {
  float depth{}, manifold_depth{}, rate{}, impulse{};
  bool nearby{}, touching{};
  unsigned impulse_pairs{};
};

ContactSample contact_sample(const Scene &scene) {
  ContactSample sample;
  for (const auto &pair : scene.pairs) {
    const auto &a = scene.shapes[pair.a];
    const auto &b = scene.shapes[pair.b];
    const auto xa = b2Body_GetTransform(a.body);
    const auto xb = b2Body_GetTransform(b.body);
    const auto pa = b2Shape_GetPolygon(a.id);
    const auto pb = b2Shape_GetPolygon(b.id);
    const Rectangle ra{b2TransformPoint(xa, pa.centroid), xa.q, a.half};
    const Rectangle rb{b2TransformPoint(xb, pb.centroid), xb.q, b.half};
    const float gap = separation(ra, rb);
    sample.depth = std::max(sample.depth, -gap);
    if (gap > 0.020f) continue;
    const auto manifold = b2CollidePolygons(&pa, &pb, b2InvMulTransforms(xa, xb));
    for (int i = 0; i < manifold.pointCount; ++i) {
      const auto &point = manifold.points[i];
      if (point.separation > 0.020f) continue;
      sample.nearby = true;
      sample.touching |= point.separation <= 0.005f;
      const auto world_point = b2TransformPoint(xa, point.point);
      const auto va = b2Body_GetWorldPointVelocity(a.body, world_point);
      const auto vb = b2Body_GetWorldPointVelocity(b.body, world_point);
      sample.rate = std::max(sample.rate, b2Length(b2Sub(va, vb)));
    }
  }

  // A cached solver manifold can still contain the impulse once a current geometric contact has ended.
  for (const auto &shape : scene.shapes) {
    std::array<b2ContactData, 64> contacts;
    const int count = b2Shape_GetContactData(shape.id, contacts.data(), static_cast<int>(contacts.size()));
    for (int i = 0; i < count; ++i) {
      const auto &contact = contacts[i];
      if (!B2_ID_EQUALS(contact.shapeIdA, shape.id)) continue;
      const auto other = std::find_if(scene.shapes.begin(), scene.shapes.end(), [&](const Shape &entry) {
        return B2_ID_EQUALS(entry.id, contact.shapeIdB);
      });
      if (other == scene.shapes.end() || other->craft.index == shape.craft.index) continue;
      const int a = std::min(shape.craft.index, other->craft.index);
      const int b = std::max(shape.craft.index, other->craft.index);
      const unsigned bit = b == 1 ? 1u : a == 1 ? 2u : 4u;
      for (int p = 0; p < contact.manifold.pointCount; ++p) {
        const auto &point = contact.manifold.points[p];
        sample.manifold_depth = std::max(sample.manifold_depth, -point.separation);
        if (point.totalNormalImpulse <= impulse_floor) continue;
        sample.impulse += point.totalNormalImpulse;
        sample.impulse_pairs |= bit;
      }
    }
  }
  return sample;
}

struct Balance {
  std::array<b2Vec2, 3> craft{};
  b2Vec2 momentum{};
  float angular{}, energy{}, max_speed{};
  int speed_over_cap{}, capped{}, nonfinite{};
};

Balance balance(const Scene &scene, b2Vec2 reference, float cap) {
  Balance result;
  float system_mass = 0;
  b2Vec2 center{};
  for (const auto &part : scene.parts) {
    const auto id = part.id;
    const float mass = b2Body_GetMass(id);
    center = b2MulAdd(center, mass, b2Body_GetWorldCenter(id));
    system_mass += mass;
  }
  center = b2MulSV(1 / system_mass, center);
  for (const auto &part : scene.parts) {
    const auto id = part.id;
    const float mass = b2Body_GetMass(id);
    const float spin = b2Body_GetAngularVelocity(id);
    const auto position = b2Body_GetWorldCenter(id);
    const auto local = b2Body_GetLinearVelocity(id);
    const auto velocity = b2Sub(local, reference);
    const auto momentum = b2MulSV(mass, velocity);
    const float inertia = b2Body_GetRotationalInertia(id);
    const float speed = b2Length(local);
    result.max_speed = std::max(result.max_speed, speed);
    result.speed_over_cap += speed > cap + 0.001f;
    result.capped += (flopCollisionFlags(scene.world, id) & 2) != 0;
    result.nonfinite += !std::isfinite(position.x + position.y + local.x + local.y + spin);
    result.craft[part.craft] = b2Add(result.craft[part.craft], momentum);
    result.momentum = b2Add(result.momentum, momentum);
    result.angular += b2Cross(b2Sub(position, center), momentum) + inertia * spin;
    result.energy += 0.5f * (mass * b2LengthSquared(velocity) + inertia * spin * spin);
  }
  return result;
}

struct SustainedResult {
  CastStats casts;
  Balance incoming, outgoing;
  float max_depth{}, max_manifold{}, max_weld{}, end_weld{}, energy_gain{}, unexplained_rise{}, external_work{};
  float depth_at = absent, weld_at = absent, depth_step{}, simulated{};
  float first_impulse = absent, last_impulse = absent, quiet_since = absent, final_contact_rate{}, active_time{};
  float impulse_time{}, impulse_span{}, quiet_time{}, quiet_after_kick = absent, significant_threshold{}, max_sample_speed{};
  unsigned impulse_pairs{};
  int windows{}, world_steps{}, fine_steps{}, base_steps{}, floor_steps{}, cap_flags{}, over_cap_samples{}, nonfinite{};
  bool quiet_at_end{};
  double world_us{}, cast_us{}, elapsed{};
};

float weld_stretch(const Scene &scene) {
  float peak = 0;
  for (const auto joint : scene.welds) {
    const auto a = b2Body_GetWorldPoint(b2Joint_GetBodyA(joint), b2Joint_GetLocalFrameA(joint).p);
    const auto b = b2Body_GetWorldPoint(b2Joint_GetBodyB(joint), b2Joint_GetLocalFrameB(joint).p);
    peak = std::max(peak, b2Length(b2Sub(a, b)));
  }
  return peak;
}

SustainedResult sustained_run(Scene &scene, const SustainedCase &fixture, int policy, float allowance,
                              float uniform_step = 0.0001f) {
  const auto &s = fixture.setup;
  const float outer_dt = s.interval();
  constexpr float kick_at = 0.070f;
  constexpr float compression_force = 120;
  const float horizon = fixture.horizon > 0 ? fixture.horizon : fixture.compression ? compression_horizon : 6 * outer_dt;
  float total_mass = 0;
  for (const auto &part : scene.parts) total_mass += b2Body_GetMass(part.id);
  const auto reference = b2MulSV(1 / total_mass, balance(scene, {}, s.cap).momentum);
  SustainedResult result;
  result.incoming = balance(scene, reference, s.cap);
  result.outgoing = result.incoming;
  // Five times the centered pair impulse scale per second, with a 200 N floor.
  result.significant_threshold = std::max(200.0f, 5.0f * s.speed * s.ratio / (1 + s.ratio));
  double time = 0, last_dynamic = absent, last_quiet_start = absent;
  float previous_energy = result.incoming.energy;
  float first_rate = 0, previous_fine_dt = 0;
  bool kicked = false, compressing = false, was_significant = false, in_episode = false;
  ContactSample contact = contact_sample(scene);
  const auto whole_run = ProbeClock::now();

  const auto step_world = [&](float duration) {
    const auto begin = ProbeClock::now();
    b2Vec2 left{}, right{};
    if (compressing) {
      left = b2Body_GetWorldCenter(scene.parts.front().id);
      right = b2Body_GetWorldCenter(scene.parts.back().id);
      b2Body_ApplyForceToCenter(scene.parts.front().id, {compression_force, 0}, true);
      b2Body_ApplyForceToCenter(scene.parts.back().id, {-compression_force, 0}, true);
    }
    scene.step(duration);
    result.world_us += elapsed_us(begin);
    ++result.world_steps;
    if (compressing)
      result.external_work += compression_force *
          ((b2Body_GetWorldCenter(scene.parts.front().id).x - left.x) -
           (b2Body_GetWorldCenter(scene.parts.back().id).x - right.x));
  };

  float previous_work = 0;
  const auto observe = [&](float duration) {
    contact = contact_sample(scene);
    const double end = time + duration;
    if (contact.depth > result.max_depth) {
      result.max_depth = contact.depth;
      result.depth_at = end;
      result.depth_step = duration;
    }
    result.max_manifold = std::max(result.max_manifold, contact.manifold_depth);
    result.end_weld = weld_stretch(scene);
    if (result.end_weld > result.max_weld) {
      result.max_weld = result.end_weld;
      result.weld_at = end;
    }
    result.outgoing = balance(scene, reference, s.cap);
    result.max_sample_speed = std::max(result.max_sample_speed, result.outgoing.max_speed);
    result.cap_flags += result.outgoing.capped;
    result.over_cap_samples += result.outgoing.speed_over_cap;
    result.nonfinite += result.outgoing.nonfinite;
    const float energy_after_work = result.outgoing.energy - result.external_work;
    result.energy_gain = std::max(result.energy_gain, energy_after_work - result.incoming.energy);
    result.unexplained_rise = std::max(result.unexplained_rise,
                                       energy_after_work - (previous_energy - previous_work));
    previous_energy = result.outgoing.energy;
    previous_work = result.external_work;
    result.impulse_pairs |= contact.impulse_pairs;

    const float support_force = compressing ? 2 * compression_force : 0;
    const bool significant = contact.impulse > (result.significant_threshold + support_force) * duration;
    if (significant) {
      if (result.first_impulse < 0) result.first_impulse = time;
      result.last_impulse = end;
      result.impulse_time += duration;
      if (!was_significant) ++result.windows;
    }
    was_significant = significant;
    if ((contact.nearby && contact.rate > quiet_speed) || significant) last_dynamic = end;
    if (contact.touching && contact.rate <= quiet_speed && !significant) {
      if (last_quiet_start < 0) last_quiet_start = time;
      if (end - last_quiet_start >= quiet_hold) {
        if (result.quiet_since < 0) result.quiet_since = end;
        if (compressing && result.quiet_after_kick < 0) result.quiet_after_kick = end;
        result.quiet_time += duration;
      }
    } else {
      last_quiet_start = absent;
    }
    time = end;
  };

  for (int outer = 0; time + 1e-7f < horizon; ++outer) {
    const float outer_end = std::min(horizon, (outer + 1) * outer_dt);
    bool fine_remainder = false;
    if (policy == f1) {
      in_episode = false;
      first_rate = 0;
    }
    while (time + 1e-7f < outer_end) {
      if (fixture.compression && !kicked && time + 1e-7f >= kick_at) {
        const float before = result.outgoing.energy;
        b2Body_ApplyLinearImpulseToCenter(scene.parts.front().id, {-8, 0}, true);
        b2Body_ApplyLinearImpulseToCenter(scene.parts.back().id, {8, 0}, true);
        const auto after = balance(scene, reference, s.cap);
        result.external_work += after.energy - before;
        previous_energy = after.energy;
        previous_work = result.external_work;
        kicked = true;
        compressing = true;
      }
      const float segment_end = fixture.compression && !kicked ? std::min(outer_end, kick_at) : outer_end;
      const float segment = segment_end - time;
      ++result.base_steps;
      if (policy == f0) {
        advance(scene, cast, segment, result.casts, observe, true, step_world);
        time = segment_end;
        continue;
      }
      for (int i = 0; time + 1e-7f < segment_end; ++i) {
        const float remaining = segment_end - time;
        if (i == max_segment_steps) {
          // Truncate a diagnostic run on exhaustion. A coarse fallback could hide a policy failure.
          ++result.casts.exhausted;
          result.elapsed = elapsed_us(whole_run);
          result.simulated = time;
          return result;
        }
        if (policy != f1 && in_episode && time - last_dynamic >= quiet_hold) {
          in_episode = false;
          first_rate = 0;
        }
        const bool fine = policy == f1 ? fine_remainder : in_episode;
        float planned = remaining;
        if (policy == uniform) planned = uniform_step;
        else if (fine) {
          const float rate = policy <= f2 || !contact.nearby ? first_rate : contact.rate;
          planned = std::min(max_fine_step, allowance / std::max(rate, quiet_speed));
        }
        if (policy == f4 && previous_fine_dt > 0)
          planned = std::min(planned, 2 * previous_fine_dt);
        if (planned < min_fine_step) {
          ++result.floor_steps;
          planned = min_fine_step;
        }
        const float budget = std::min(planned, remaining);
        const auto start = ProbeClock::now();
        const auto split = policy == uniform ? Split{budget} : cast_split(scene, budget, result.casts, true);
        result.cast_us += elapsed_us(start);
        if (split.contact_step > 0) {
          const float impact_rate = 0.05f / split.contact_step;
          if (!fine) first_rate = impact_rate;
          else if (policy <= f2) first_rate = std::max(first_rate, impact_rate);
          last_dynamic = time + split.step;
          in_episode = true;
          fine_remainder = true;
        }
        if (fine || policy == uniform) {
          ++result.fine_steps;
          result.active_time += split.step;
        }
        if (policy == f4) {
          if (split.contact_step > 0)
            previous_fine_dt = std::min(max_fine_step, allowance * split.contact_step / 0.05f);
          else if (fine || (previous_fine_dt > 0 && planned < max_fine_step))
            previous_fine_dt = planned;
          else
            previous_fine_dt = 0;
        }
        step_world(split.step);
        observe(split.step);
        if (!in_episode && last_dynamic == time && policy != uniform) {
          // A discrete manifold can start contact even when a grazing cast had no positive fraction.
          first_rate = std::max(contact.rate, static_cast<float>(s.speed));
          in_episode = true;
          fine_remainder = true;
          if (policy == f4) previous_fine_dt = std::min(max_fine_step, allowance / first_rate);
        }
      }
      time = segment_end;
    }
  }
  if (result.first_impulse >= 0) result.impulse_span = result.last_impulse - result.first_impulse;
  result.final_contact_rate = contact.nearby ? contact.rate : 0;
  result.quiet_at_end = last_quiet_start >= 0 && time - last_quiet_start >= quiet_hold;
  result.elapsed = elapsed_us(whole_run);
  result.simulated = time;
  return result;
}

void sustained_header() {
  std::puts("fixture,backend,subset,policy,allowance_m,cap,warp,frame,repeat,depth_m,solver_depth_m,weld_m,"
            "final_weld_m,energy_gain_j,largest_energy_rise_j,external_work_j,in_energy_j,out_energy_j,"
            "incoming_px,incoming_py,outgoing_px,outgoing_py,incoming_l,outgoing_l,"
            "in0x,in0y,in1x,in1y,in2x,in2y,out0x,out0y,out1x,out1y,out2x,out2y,"
            "impulse_pairs,significant_force_n,significant_s,significant_span_s,significant_windows,first_impulse_s,"
            "last_impulse_s,quiet_since_s,quiet_after_kick_s,quiet_at_end,quiet_s,end_contact_rate_mps,fine_s,"
            "world_steps,extra_steps,fine_steps,floor_steps,budget_exhausted,cast_queries,cast_hits,"
            "initial_max_local_mps,peak_local_mps,initial_over_cap,body_steps_over_cap,cap_flags,nonfinite,"
            "world_us,cast_us,total_us,uniform_dt_s,contact_hertz,push_mps,weld_linear_hertz,weld_angular_hertz,"
            "simulated_s,depth_at_s,depth_step_s,weld_at_s");
}

void print_sustained(const SustainedCase &fixture, const char *backend, const char *subset,
                     int policy, float allowance, int repeat, const SustainedResult &r, SolverTuning tuning = {}) {
  const auto &s = fixture.setup;
  std::printf("%s,%s,%s,%s,%.4g,%.0f,%d,%s,%d,", fixture.name, backend, subset, sustained_names[policy],
              allowance, s.cap, s.warp, frames[s.frame], repeat);
  for (const float value : {r.max_depth, r.max_manifold, r.max_weld, r.end_weld, r.energy_gain,
                            r.unexplained_rise, r.external_work, r.incoming.energy, r.outgoing.energy,
                            r.incoming.momentum.x, r.incoming.momentum.y, r.outgoing.momentum.x,
                            r.outgoing.momentum.y, r.incoming.angular, r.outgoing.angular})
    std::printf("%.9g,", value);
  for (const auto *balance : {&r.incoming, &r.outgoing})
    for (const auto p : balance->craft) std::printf("%.9g,%.9g,", p.x, p.y);
  std::printf("%u,%.9g,%.9g,%.9g,%d,%.9g,%.9g,%.9g,%.9g,%d,%.9g,%.9g,%.9g,",
              r.impulse_pairs, r.significant_threshold, r.impulse_time, r.impulse_span, r.windows,
              r.first_impulse, r.last_impulse, r.quiet_since, r.quiet_after_kick, r.quiet_at_end, r.quiet_time,
              r.final_contact_rate, r.active_time);
  std::printf("%d,%d,%d,%d,%d,%d,%d,%.9g,%.9g,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.7g,%.7g,%.7g,%.7g,%.7g,%.9g,%.9g,%.9g,%.9g\n",
              r.world_steps, r.world_steps - r.base_steps, r.fine_steps, r.floor_steps, r.casts.exhausted,
              r.casts.queries, r.casts.hits, r.incoming.max_speed, r.max_sample_speed,
              r.incoming.speed_over_cap, r.over_cap_samples, r.cap_flags, r.nonfinite,
              r.world_us, r.cast_us, r.elapsed, policy == uniform ? tuning.uniform_step : 0.0f,
              tuning.contact_hertz, tuning.push_speed, tuning.weld_linear, tuning.weld_angular,
              r.simulated, r.depth_at, r.depth_step, r.weld_at);
}

void sustained_case(const SustainedCase &fixture, const char *subset, int policy, float allowance, int repeat,
                    SolverTuning tuning = {}) {
  Scene scene(fixture.setup.cap);
  add_encounter(scene, fixture.setup, cast, {}, 0);
  b2World_SetContactTuning(scene.world, tuning.contact_hertz, 10, tuning.push_speed);
  for (const auto joint : scene.welds) {
    b2WeldJoint_SetLinearHertz(joint, tuning.weld_linear);
    b2WeldJoint_SetAngularHertz(joint, tuning.weld_angular);
  }
  if (fixture.free_weld) {
    b2DestroyBody(scene.parts.back().id);
    scene.parts.pop_back();
    scene.shapes.pop_back();
    scene.pairs.clear();
  }
  print_sustained(fixture, "standalone", subset, policy, allowance, repeat,
                  sustained_run(scene, fixture, policy, allowance, tuning.uniform_step), tuning);
}

void sustained_matrix() {
  sustained_header();
  for (auto fixture : sustained_cases) {
    for (const float cap : {2000.0f, 4000.0f}) {
      fixture.setup.cap = cap;
      for (int repeat = 0; repeat < 3; ++repeat) {
        sustained_case(fixture, "priority", f0, 0.05f, repeat);
        for (int policy = f1; policy <= f4; ++policy)
          for (const float allowance : {0.01f, 0.025f, 0.05f, 0.1f})
            sustained_case(fixture, "priority", policy, allowance, repeat);
      }
      sustained_case(fixture, "reference", uniform, 0, 0);
    }
    if (fixture.free_weld) continue;
    fixture.setup.cap = 2000;
    fixture.horizon = fixture.compression ? compression_horizon : 0.25f;
    for (const int warp : {1, 5, 10, 20}) {
      fixture.setup.warp = warp;
      for (int frame = target; frame <= boosted; ++frame) {
        fixture.setup.frame = frame;
        sustained_case(fixture, "sensitivity", f0, 0.05f, 0);
        for (int policy = f1; policy <= f4; ++policy)
          sustained_case(fixture, "sensitivity", policy, 0.025f, 0);
      }
    }
  }
  for (const int index : {0, 1, 3, 6, 7, 8, 9}) {
    auto fixture = sustained_cases[index];
    fixture.setup.cap = 2000;
    sustained_case(fixture, "fine-reference", uniform, 0, 0, {.uniform_step = 0.000025f});
    if (index == 0 || index == 1) {
      sustained_case(fixture, "fine-reference", uniform, 0, 0, {.uniform_step = 0.0000125f});
      sustained_case(fixture, "contact-hertz", uniform, 0, 0, {.uniform_step = 0.000025f, .contact_hertz = 120});
      sustained_case(fixture, "contact-push", uniform, 0, 0, {.uniform_step = 0.000025f, .push_speed = 30});
      fixture.setup.ratio = 1;
      sustained_case(fixture, "equal-mass", uniform, 0, 0, {.uniform_step = 0.000025f});
    } else if (fixture.setup.representation == welded) {
      sustained_case(fixture, "stiff-weld", uniform, 0, 0,
                     {.uniform_step = 0.000025f, .weld_linear = 32, .weld_angular = 24});
    }
  }
  auto speed_stress = sustained_cases[1];
  speed_stress.setup.frame = high_boost;
  for (const float cap : {2000.0f, 4000.0f}) {
    speed_stress.setup.cap = cap;
    sustained_case(speed_stress, "speed-stress", f0, 0.05f, 0);
    for (const int policy : {f2, f4}) sustained_case(speed_stress, "speed-stress", policy, 0.025f, 0);
  }
}
