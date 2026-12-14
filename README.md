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

The test preset builds and runs both core and application tests without opening a
window. The current tests do not require SDL, a GPU, or shader tools; some
application tests load source assets. A headless test may still use SDL without
opening a window.
To build and run just one group after configuring, use its matching presets:

```sh
cmake --build --preset test-core
ctest --preset test-core
cmake --build --preset test-app
ctest --preset test-app
```

Build presets select targets; CTest presets select registered tests by label. Build
the matching target before running a filtered test preset. The labels are `core`
and `app`; the `tests` test preset runs both groups.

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
