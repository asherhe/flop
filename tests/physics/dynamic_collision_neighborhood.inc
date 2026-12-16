// The linker hooks observe the actual neighborhood body handles. The probe
// schedules calls to PhysicsNeighborhood::step and leaves its solver logic intact.
struct CaptureScope {
  explicit CaptureScope(NeighborhoodCapture &capture) { neighborhood_capture = &capture; }
  ~CaptureScope() { neighborhood_capture = nullptr; }
};

void sustained_neighborhood_case(const SustainedCase &fixture, int policy, float allowance) {
  using namespace flop;
  const auto &scenario = fixture.setup;
  world::Universe universe{flop::test::orbital_system()};
  const auto &origins = universe.orbital_origins();
  const auto root = origins.origin_id("Sun");
  const orbit::StateVectors origin{{1.0e9, 0}, {0, 30000}};
  NeighborhoodCapture captured;
  CaptureScope scope(captured);
  physics::PhysicsNeighborhood neighborhood{origins, physics::coasting_frame(origins, {0, origin, root})};
  if (!b2World_IsValid(captured.world)) throw std::runtime_error("Neighborhood world capture failed");
  b2World_SetMaxLinearSpeed(captured.world, scenario.cap);
  Scene scene(captured.world, [&](float dt) { neighborhood.step(dt, solver_substeps); });
  const float half_x = scenario.geometry == thin || scenario.geometry == thin_grazing ? 0.075f : 1.0f;

  for (const auto &setup : crafts(scenario, {}, 0)) {
    const int count = scenario.representation == welded && setup.index != 1 ? 10 : 1;
    const auto first_body = captured.bodies.size();
    const auto name = "block-" + std::to_string(setup.index);
    const orbit::StateVectors placement{
        origin.position + Vec2d{setup.center.x, setup.center.y},
        origin.velocity + Vec2d{setup.velocity.x, setup.velocity.y},
    };
    craft::CraftConfig config{
        .name = name,
        .orbit = craft::CraftOrbitState{"Sun", placement, 0},
        .initial_attitude = {setup.angle, 0.0},
    };
    for (int i = 0; i < count; ++i) {
      craft::PartConfig part{
          .type_id = "block",
          .id = name + "-" + std::to_string(i),
          .name = name,
          .position_meters = {0.0, (i - (count - 1) / 2.0) * 2.2},
      };
      if (i > 0) part.attachments.push_back({"bottom", name + "-" + std::to_string(i - 1), "top"});
      if (i + 1 < count) part.attachments.push_back({"top", name + "-" + std::to_string(i + 1), "bottom"});
      config.parts.push_back(std::move(part));
    }
    craft::PartTypeConfig type{
        .type_id = "block",
        .name = name,
        .mass_kg = setup.mass / count,
        .attachment_nodes = {{"top", {0, 1.1}}, {"bottom", {0, -1.1}}},
        .colliders = {.polygons = {{{-half_x, -1}, {half_x, -1}, {half_x, 1}, {-half_x, 1}}}},
    };
    craft::Craft craft(std::move(config), universe, {std::move(type)}, setup.index + 1);
    craft.newtonian().set_solved_attitude(setup.angle, setup.spin,
                                         setup.spin * craft.mass_properties().moment_of_inertia_kg_m2);
    neighborhood.add_craft(craft, {0, placement, root}, craft.part_colliders(), {8, 6, 1, 1});
    if (captured.bodies.size() - first_body != static_cast<std::size_t>(count))
      throw std::runtime_error("Unexpected neighborhood part count");

    for (std::size_t i = first_body; i < captured.bodies.size(); ++i) {
      const auto body = captured.bodies[i];
      b2ShapeId shape;
      if (b2Body_GetShapes(body, &shape, 1) != 1 || b2Body_GetShapeCount(body) != 1)
        throw std::runtime_error("Expected one rectangular collider per neighborhood part");
      const auto polygon = b2Shape_GetPolygon(shape);
      scene.parts.push_back({body, setup.index});
      scene.shapes.push_back({body, shape, setup, {}, {half_x, 1},
                              b2MakeProxy(polygon.vertices, polygon.count, polygon.radius), b2Length({half_x, 1})});
    }
  }
  scene.welds = captured.welds;
  neighborhood_capture = nullptr;
  for (std::size_t i = 0; i < scene.shapes.size(); ++i) {
    for (std::size_t j = i + 1; j < scene.shapes.size(); ++j) {
      const auto a = scene.shapes[i].craft.index;
      const auto b = scene.shapes[j].craft.index;
      if (a != b) scene.pairs.push_back({i, j, b == 1 ? 0 : a == 1 ? 1 : 2});
    }
  }
  const auto result = sustained_run(scene, fixture, policy, allowance);
  const double horizon = fixture.compression ? compression_horizon : 6 * scenario.interval();
  if (std::abs(neighborhood.snapshot().origin.epoch - horizon) > 0.00001 || result.nonfinite) {
    std::fprintf(stderr, "%s %s %.0f %s advanced %.9g of %.9g s, %d nonfinite samples, %d exhausted\n",
                 fixture.name, sustained_names[policy], scenario.cap, frames[scenario.frame],
                 neighborhood.snapshot().origin.epoch, horizon, result.nonfinite, result.casts.exhausted);
    throw std::runtime_error("Live solver did not complete the expected finite encounter");
  }
  const auto target_id = static_cast<world::CraftId>(2);
  const auto published = neighborhood.part_state(target_id, 0);
  const auto target = std::find_if(scene.parts.begin(), scene.parts.end(), [](const Part &part) {
    return part.craft == 1;
  })->id;
  const auto velocity = b2Body_GetLinearVelocity(target);
  if (std::hypot(published.velocity_m_per_s.x - velocity.x, published.velocity_m_per_s.y - velocity.y) > 0.0001)
    throw std::runtime_error("Published neighborhood part velocity disagrees with its solver body");
  print_sustained(fixture, "neighborhood", "live", policy, allowance, 0, result);
}

void sustained_live() {
  sustained_header();
  for (const int index : {0, 1, 3, 4, 5, 6}) {
    auto fixture = sustained_cases[index];
    const auto original_frame = fixture.setup.frame;
    for (const float cap : {2000.0f, 4000.0f}) {
      fixture.setup.cap = cap;
      for (const int frame : {original_frame, (original_frame + 1) % 4}) {
        fixture.setup.frame = frame;
        sustained_neighborhood_case(fixture, f0, 0.05f);
        for (int policy = f1; policy <= f4; ++policy)
          sustained_neighborhood_case(fixture, policy, 0.025f);
      }
    }
  }
}
