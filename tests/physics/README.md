# Physics warp benchmark

Build an optimized headless executable and run the bundled scenario from the repository root.

```powershell
cmake --preset tests
cmake --build --preset tests --target flop_physics_benchmark
.\build\tests\tests\flop_physics_benchmark.exe
```

Pass a YAML file as the only argument to customize the run. Omitted keys use the defaults shown below. The default asset root is the repository's `assets` directory. Set `assets` to use a different asset catalog. The save address uses the normal `assets/` prefix, and `craft_index` selects a craft in save order starting at zero.

```yaml
save: assets/saves/orbital_test.yaml
craft_index: 0
thrust_scale: 1
burn_sec: 4
pulse_sec: 0.4
coast_sec: 4
substeps: 4
tick_hz: 60
warps: [1, 2, 5, 10, 20, 50, 100]
welds:
  baseline: [5, 4, 0.6, 0.6]
  stiffer: [8, 6, 1, 1]
```

The game's local physics preview uses the stiffer profile. The four values of a weld profile are linear frequency in hertz, angular frequency in hertz, linear damping ratio, and angular damping ratio. Thrust scaling applies to every engine on the selected craft and changes its fuel draw through the usual engine model. Fuel loads and the initial orbit come from the save. Set `initial_angular_momentum_kg_m2_per_s: 0` to start without spin, and `pulse_sec: 0` to skip the steering pulse.

For other craft, supply one or more convex polygons per installed part type. Vertices are `[x, y]` in metres relative to the authored part origin. For example, a rectangular tank entry looks like this.

```yaml
colliders:
  TestingTank:
    - [[-1, -1], [1, -1], [1, 1], [-1, 1]]
```

When a collider map is supplied, include every part type in the selected craft. The bundled craft can use the preview's colliders by omitting the map.

Each run starts fresh and applies full throttle, a steering pulse with throttle closed, then coast. Both strategies reproduce those phase boundaries in simulation time. `fixed` repeats 1/60-second universe ticks within each simulated app frame. Set `tick_hz: 50` to compare against the previous 20 ms cadence. `scaled` uses one longer universe tick per frame, with the same number of Box2D substeps per tick. The benchmark measures simulation work inside `Universe::tick`. It excludes scene loading, measurement, rendering, and particles.

CSV goes to stdout and includes the base tick rate. The 95th-percentile frame cost groups the ticks needed to advance one nominal app frame at the requested warp. Weld peaks are sampled at each universe tick, so a coarse tick can miss a transient peak. Settling time runs from the end of the steering pulse to the first sample after which every weld stays within 1 mm and 0.001 rad. A blank value means the craft was still outside those bounds at the end. The spin column reports the craft heading rate at steering cutoff. Final orbital COM velocity error is measured against a fixed 1× run for the same scenario and weld profile.
