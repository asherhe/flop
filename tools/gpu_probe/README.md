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

# Flight atmosphere coverage measurement

Build `flop_orbit_lighting_capture` and run `--coverage` with a copied asset
root whose `shared/images/space.png` is a solid mid-gray PNG. The check uses
a 3840 x 720 viewport, propagates the default save orbit while retaining the
initial lighting epoch, and reads HDR scene color and alpha before post-processing.
It reports grid coverage and samples each atmospheric body separately. It checks
that a shell-intersecting ray is attenuated and lit, while an away-facing ray
remains clear.

For example, on Windows with Python and Pillow installed:

```powershell
Copy-Item -Recurse assets build/windows-debug/coverage-assets
python -c "from PIL import Image; Image.new('RGBA',(64,64),(128,128,128,255)).save('build/windows-debug/coverage-assets/shared/images/space.png')"
build/windows-debug/tools/gpu_probe/flop_orbit_lighting_capture.exe build/windows-debug/coverage-assets build/windows-debug/coverage --coverage
```

At the initial negative-x orbit position and a 135-degree camera rotation, the
old screen-plane square culls the entire atmosphere grid despite wide-angle rays
intersecting the shell. The background ray at pixel (960, 360) now continues
to the shell exit and has red transmission below 0.01, with 0.088 linear red
of scattering; the away-facing ray at (2880, 360) transmits 1.000. Scene alpha
is 1 throughout and no other atmosphere grid overlaps the sampled scene.
The prior `--blackout` mode captures the same orbit at 1280 x 720 for comparison.


# Flight atmosphere depth measurement

Run the same capture with `--depth` and the gray background asset root. It
checks that a sea-level body with haze disabled leaves the background unchanged,
then removes the surface material and compares HDR red transmission on either
side of sea level. It also compares a terrain strip, opaque and half-transparent unlit sprites, a single-pixel sprite,
an additive particle, and the background at a zoomed-out tangent. The finite
surfaces are on the flight image plane; depth 1 is the background sentinel.
Depth values below 1 encode axial distance as `distance / (distance + focal)`.
The atmospheric integration samples the scene depth at full pixel resolution.

At 128 x 72, the ground transmissions one metre below and above sea level were
both 0.93457. The ground and opaque craft transmitted 0.85547, the transparent
sprite 0.85568, the single-pixel sprite 0.85547, the particle 0.85572, and
the background 0.74451. With sunlight enabled the craft gained 0.02783 red
from scattering. A separate 200000-step midpoint integration using Hamswell's red extinction coefficients gives 0.85603 to the
image plane and 0.74531 to the atmosphere exit. Direct3D 12 and Vulkan produced
the same values on the NVIDIA GeForce RTX 4050 Laptop GPU.
