# flop

An ongoing C++ port of [asherhe/unity-orbit](https://github.com/asherhe/unity-orbit).

## Dependencies

- CMake 3.31.8 or newer
- GCC (`g++`)
- Ninja
- Catch2 3.16.1 (fetched by CMake for tests)

## Build and test

Part definitions list plugins with a local `id` and a required `type`. An
engine may list local particle IDs in `particle_emitters`; omitting the field
leaves it unbound. `EnginePlugin.nozzle.position` and `nozzle.angle` specify the
nozzle mount in part coordinates (angle in degrees, local +y points out of the bell).
A bound `ParticlePlugin` samples `line_pos` and `line_angle` relative to that
nozzle. The nozzle fields default to zero when omitted. Craft designs and saves list plugin instances by generated
`id` and part-definition `definition`, followed by any overrides. Generated
part and plugin IDs use a readable definition name plus a UUID. Placing a craft
design creates new IDs and remaps its internal references; loading a save
preserves its IDs. Runtime part and plugin handles are numeric.

Configure the test build with the `tests` preset. This selects Ninja and enables tests:

```sh
cmake --preset tests
```

On Windows, once CMake knows the MinGW compiler paths, it finds their runtime DLLs
for configuration, compilation and linking even when the MinGW bin directory is
absent from PATH. For a fresh build from a shell that cannot find MinGW, supply the
full paths with `-DCMAKE_C_COMPILER=...` and `-DCMAKE_CXX_COMPILER=...` when configuring.

Build the library and both test executables:

```sh
cmake --build --preset tests
```

Run the tests:

```sh
ctest --preset tests
```

Alternatively, configure, build, and run the tests in one step with the workflow preset:

```sh
cmake --workflow --preset tests
```

The tests preset builds the core, application and content suites headlessly.
Only flop_content_tests reads shipped assets. Set FLOP_CONTENT_ROOT to an
absolute replacement assets directory for validation. The other suites use
test-owned inputs under tests/fixtures.

Configure with `cmake --preset tests -DFLOP_TEST_SHADERS=ON` to add the linked
shader package and reflection jobs with pinned tools. Build the tests preset
before running `ctest --preset tests -L shader`.

For a narrower run, use the matching build and test presets.

```sh
cmake --build --preset test-core
ctest --preset test-core
cmake --build --preset test-app
ctest --preset test-app
```

Build presets select targets; CTest presets select registered tests by label. Build
the matching target before running a filtered test preset. The labels are `core`,
`app` and `content`. The `tests` preset runs all enabled groups.

## Part colliders

Define `colliders` on the part type. Each entry is a convex polygon with
3 to 8 distinct `[x, y]` vertices in metres relative to the part origin.
Use multiple polygons for a concave outline. For example, a tank with a
two-metre square profile uses

```yaml
colliders:
  - [[-1, -1], [1, -1], [1, 1], [-1, 1]]
```

The game uses this fixed geometry for contact, inertia and interaction bounds.
Each part in local physics needs geometry. Saves inherit it from the type.

## Switching spacecraft

The map and inset show other craft's predicted paths as thin gray lines behind
the piloted craft's blue trajectory. The sweep, event markers, and maneuver
editing follow the piloted craft. Focusing the camera leaves that choice alone.

With more than one craft in the save, press `[` or `]` to cycle backward or
forward in save order. Cycling wraps at either end. In the tonemap preview
these keys still adjust exposure.

On the map, right-click another craft and choose **Pilot**, or press `P`
while hovering its symbol or name. With no object under the pointer, the
shortcut uses the most recently pinned object. **Focus** (`F`) and **Target**
(`T`) leave the pilot assignment alone.

The current craft receives the whole frame's flight input before the switch.
Held keys and manual steering are released on transfer. Throttle settings and
maneuver plans stay with each craft. Cameras following the previous craft
follow the new one. A camera inspecting another object stays there. Switching
clears the maneuver editor and clears the target if it is now the piloted craft.

A nearby switch keeps the assemblies needed around the new craft in the
shared solver. If any departing craft cannot coast on rails, the switch is
refused and the message names that craft. During rails warp the new craft
becomes the subject of collision warnings immediately. Switching alone leaves
warp unchanged. The solver is restored around the new craft on warp exit.
