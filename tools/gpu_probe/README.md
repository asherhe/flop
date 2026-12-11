# Renderer path probe

Build with `cmake --build build/windows-debug --target flop_renderer_probe` and
run `build/windows-debug/tools/gpu_probe/flop_renderer_probe.exe`. It creates
temporary recipe and PNG fixtures, exercises the renderer's recipe loading,
texture cache, pipeline and sprite draw, and reads back one sRGB pixel for
opaque, half-transparent and transparent inputs. It checks local-light center,
falloff, outside-radius, additive overlap above one, sprite alpha, unaffected
unlit sprites and particles, clearing, and target resize. Color comparisons
use a tolerance of up to three byte values. It also checks the source context
in an invalid-PNG error. The offscreen capture uses the selected swapchain
format and normal renderer draw code. It also reads a floating-point scene pixel
and verifies a red value of 2 survives before the identity display pass. It does
also verifies that the sanitize pass preserves finite HDR channels and replaces
NaN and positive infinity with zero. It does not test presentation or
multi-pixel UV orientation. The shaders must be packaged for the selected
backend.

The probe checks that a dim patch produces no visible halo at a nearby control
pixel and that an HDR patch does. It uses an odd-sized target and also exercises
resize through the existing renderer checks; it does not establish Unity parity.
It also checks that SMAA preserves a flat color and changes a diagonal edge.

On Windows, set `$env:SDL_GPU_DRIVER = 'direct3d12'` or `'vulkan'` before
running the executable. On Linux, build with
`cmake --build --preset linux-debug --target flop_renderer_probe` and run
`SDL_GPU_DRIVER=vulkan build/linux-debug/tools/gpu_probe/flop_renderer_probe`.

The renderer probe passed on Windows 10.0.26300 with an NVIDIA GeForce RTX 4050
Laptop GPU, using Direct3D 12 (driver 32.0.15.7703) and Vulkan (SDL-reported
driver 577.3.0.0). The readback checks allow up to three byte values of error.
Linux and live-scene appearance have not been verified by this probe.
The normal-aware extension also reads back the floating-point normal texture,
checking flat and rotated normals, alpha blending, both orders of overlapping
sprites, clearing and resize. Its lighting checks include aligned and opposed
normals and different light heights. Both Windows backends above passed.

# Shipped scene lighting probe

Build with `cmake --build --preset windows-debug --target flop_scene_lighting_probe`
and run `build/windows-debug/tools/gpu_probe/flop_scene_lighting_probe.exe assets`
from the repository root. The probe loads the shipped scene and assets, drives
the engine through actual world ticks, and reads back an engine sprite pixel at
idle, under thrust, and after closing throttle. It isolates local lighting by
zeroing sunlight and planet shine in its draw data; this is not a visual scene
comparison. Use `SDL_GPU_DRIVER` as described above to select the backend.

On Windows 10.0.26300, both Direct3D 12 and Vulkan passed on an NVIDIA GeForce
RTX 4050 Laptop GPU (drivers 32.0.15.7703 and 577.3.0.0 respectively). Both
returned RGB `(0, 0, 0)` idle, `(128, 87, 29)` under thrust and `(0, 0, 0)`
after throttle closed. The comparison allows three byte values of tolerance.
The Windows game executable also remained running for four seconds in a hidden
startup smoke test on Direct3D 12; this did not inspect the displayed scene.

For Linux, from the repository root:

```sh
cmake -S . -B build/linux-tests -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON -DFLOP_BUILD_GAME=OFF
cmake --build build/linux-tests
ctest --test-dir build/linux-tests --output-on-failure
cmake --preset linux-debug
cmake --build --preset linux-debug --target flop_scene_lighting_probe flop_renderer_probe
SDL_GPU_DRIVER=vulkan build/linux-debug/tools/gpu_probe/flop_renderer_probe
SDL_GPU_DRIVER=vulkan build/linux-debug/tools/gpu_probe/flop_scene_lighting_probe "$PWD/assets"
build/linux-debug/dist/flop
```

The final command opens the interactive scene for visual inspection; hold left
Shift to raise throttle and left Ctrl to lower it. Linux and interactive visual
appearance remain unverified in the Windows probe results above.


# Solar-distance flight screenshots

From the repository root:

```powershell
cmake --build --preset windows-debug --target flop flop_orbit_lighting_capture
$env:Path = (Resolve-Path build/windows-debug/dist).Path + [IO.Path]::PathSeparator + $env:Path
build/windows-debug/tools/gpu_probe/flop_orbit_lighting_capture.exe build/windows-debug/dist/assets build/windows-debug/orbit-captures
```

The capture loads the first craft from the bundled orbital test save. At UT zero it
places a copy in a circular, sunlit orbit at 1.1 body radii around Pyrov, Hamswell,
Gus, and Discus. The camera framing and Sun angle relative to the craft are fixed.
The tool saves the full 1280 × 720 flight renderer output as one PNG per body.
