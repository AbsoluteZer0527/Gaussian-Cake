# Animated splats: authoring and Godot example

Gaussian Cake owns the CPU baker, editable projects, and `.gcsplat` export
contract. The Godot files here are a small integration example. A reusable Godot
addon and the slime game can live in separate repositories, versioning their
compatibility against this format. No addon installation or native extension is
needed for this example.

## Hybrid mesh attachments

Open [the Direct and Fog example](../examples/hybrid-flights.gcproject) from **Project & Export → Load** and click
**Bake**. Or choose **Hybrid** and select a triangle mesh for each key in **Animation**.
Each step has its own controls, which you can change during playback or while paused.
Drag the **Source / Free / Target** strip to scrub just that step.

| Control | Effect |
|---|---|
| Detach | Ends attachment to the moving source. The default is 25% of the step. |
| Reattach | Ends free flight and attaches every splat to the moving target. The default is 75%. |
| Mesh motion | Sets how much the two meshes deform during their attached phases. Set it to zero to hold the exact endpoint shapes outside flight. |
| Direct | Moves each splat straight to its match. The three radii blend in log space, so each stays between its takeoff and landing sizes. This is the default for new steps. |
| Fog | Follows the same paths. **Fog strength** widens, thickens and fades each splat most at the midpoint of its travel. Zero matches Direct. The haze comes from overlapping translucent splats. |
| Scatter | Adds repeatable drift in normalized mesh units and rounds airborne disks into grains. The Scatter slider sets the drift distance. |

On a four-second step the default handoffs are at one and three seconds. Changing
the duration preserves the percentages. Switching presets keeps the handoffs and flight choice.
Spread, brush delays and easing run **inside** the free interval. Direct and Fog clamp
overshooting curves to the two poses. Only Scatter uses Clump, Puff and extra surface
stretch in flight. Earlier Hybrid projects open in Scatter to preserve their original motion.
The slider range allows departure at 0% and arrival at 100%. Keep Detach earlier than Reattach.

The baker keeps the sampled triangle, barycentric weights and albedo on each mesh.
The same one-to-one match that pairs endpoint splats also pairs their attachments.
Forward and reverse mixture transport guide the source and target vertices partway
toward one another. Each splat follows its own triangle, including normal changes
and, with **Area-preserving splats** enabled, an area-based disk size adjustment.
Flight connects the two deformed poses. The meshes can have different connectivity
and genus. This is a partial deformation and does not enforce collision-free motion.

Hybrid evaluates motion on the CPU and uses the OpenGL splat renderer. **Rigid mesh motion**
uses the Topology solver on connected meshes with up to 40,000 triangles. Other meshes
and failed factorizations use linear vertex motion. Re-bake after changing that setting
or the splat count. Face-free PLY captures need **Splats** mode. Topology pins, bounce,
droop, volume and tangent flow apply only to Topology. Hybrid exports a sampled clip
for the selected step. Editable attachment timing lives in the project.

The CLI and scripted editor accept `--flight direct`, `--flight fog` or `--flight scatter`.
Without an explicit flight, `--fog-strength` selects Fog and a lone `--scatter` selects Scatter.
The timing and strength values use fractions in `[0,1]`. Run these commands from the repository root.

```powershell
./build/Release/gc_cli.exe new --mode hybrid --a meshes/bunny.obj --b meshes/Duck.glb --duration 4 --detach 0.25 --reattach 0.75 --surface-motion 0.6 --flight fog --fog-strength 0.6 --output out/fog.gcproject
./build/Release/gc_cli.exe export out/fog.gcproject --fps 30 --output out/fog.gcsplat
```

## Try the export now

From the repository root, after building:

```powershell
./build/Release/gc_cli.exe new --mode splats `
  --a meshes/bunny.obj --b meshes/MaleHead.obj `
  --output out/splat-demo.gcproject --count 5000 --duration 2 --style ripple

./build/Release/gc_cli.exe export out/splat-demo.gcproject `
  --output examples/godot/morph.gcsplat --fps 30
```

Open `examples/godot/project.godot`, open **splats.tscn**, and press **F6** to
run that scene. F5 still opens the existing topology/GLB example, which requires
its separate `morph.glb` export. Alternatively:

```powershell
godot --path examples/godot res://splats.tscn
```

Space pauses/resumes, the slider scrubs, Left/Right orbit, and O switches between
perspective and orthographic cameras. The Scene tree contains the Splats node,
camera, floor, foreground/background depth markers, light, environment, and UI.
Select **Splats** to change its cache path, speed, autoplay, and ping-pong mode.
The runtime creates the GPU buffers and material; scene composition remains
editable in the editor. Playback preview inside the editor is not implemented.

The generated file is ignored by Git. The commands above reproduce the sample
using the repository's existing models; they do not generate new slime assets.

## Desktop workflow

1. Choose **Splats**, select two or more source files, set **Advanced → Splats**
   to **5,000** for this example, and bake/tune the timeline. Editing that count
   turns off automatic quality so it stays fixed. The example accepts up to
   50,000 splats; the desktop's automatic quality can choose much larger counts.
2. Save with **Project & Export → Save...**. Loading restores Splats mode,
   resolved quality settings, capture cleaning/orientation, area preservation,
   color detail, timing curves, painted delays, and spread origin.
3. Select a transition. Choose FPS and scale. **Export splats...** writes that
   transition as `.gcsplat`. Export snapshots the settings and runs on a worker.
4. Save directly as `examples/godot/morph.gcsplat`, or change **Splats → Cache Path**
   in the example scene. Restart the scene after replacing a cache.

Projects are JSON version 2; version 1 mesh projects still load. Both formats
reference the source assets rather than embedding them. Saves/exports replace
their destinations only after a complete successful write.

For captures with higher-order spherical harmonics, export stops unless you
check **Base color only (discard SH)** or pass `--dc-only 1`. This is a
deliberate loss of view-dependent color. Setting preview color detail to zero
does not implicitly authorize discarding it. Mesh-generated splats already have
view-independent, prelit color.

Useful CLI options on `new`: `--count`, `--samples`, `--mixtures`, `--size`,
`--color-match`, `--crop`, and `--up`. Up-axis values are 0=unchanged, 1=flip Y
(default for COLMAP captures), 2=rotate X +90°, 3=rotate X −90°. For a Y-up
SyntaxSplat PLY, use `--up 0`. On `export`, `--segment` is zero-based and defaults
to the saved selection. FPS defaults to 30; scale defaults to 1.

## What is preserved

- Stable splat identity within one transition, position, quaternion rotation,
  anisotropic size, prelit RGB, opacity, and exact sampled endpoints.
- Wave/painted timing, early/late easing, cohesion, midpoint growth, and optional
  area stretch, using the same CPU evaluator as desktop splat playback.
- Camera independence: projection and depth sorting happen at runtime in Godot.
- Meshes are independently centered and normalized to maximum extent 2; captures
  use the existing crop/orientation/normalization loader. Export scale multiplies
  both positions and standard deviations. Coordinates remain right-handed, Y-up;
  there is no additional Godot axis flip.

The export contains the fixed baked subset at both endpoints. The desktop's
full-resolution capture display at rest is not included. Pins, sag, and spring
jiggle currently do not affect Splats mode; the exporter does not add them.
There is no spring settling tail, glTF morph target, collision mesh, animated
lighting, shadow casting, or full-timeline stitching in this cache.

## GCSPLAT v1 contract

All integers are unsigned 32-bit little-endian; all floats are IEEE-754 float32
little-endian. No native C++ structs, padding, compression, or external references.
Unknown versions, flags, or record sizes must be rejected.

| Byte offset | Type | Meaning |
|---:|---|---|
| 0 | 8 bytes | `GCSPLAT` followed by a zero byte |
| 8 | u32 | Version = 1 |
| 12 | u32 | Header size = 64 |
| 16 | u32 | Splats per frame, N |
| 20 | u32 | Frame count, F (at least 2) |
| 24 | u32 | Nominal sample FPS, 1–120 |
| 28 | u32 | Flags = 1: linear RGB, camera-independent DC color |
| 32 | f32 | Duration in seconds |
| 36 | u32 | Record stride = 56 bytes |
| 40 | 3 × f32 | Animation AABB minimum |
| 52 | 3 × f32 | Animation AABB maximum |
| 64 | F × f32 | Strictly increasing timestamps; first 0, last duration |
| 64 + 4F | F × N records | Frame-major attributes, fixed index = splat identity |

Each 56-byte record:

| Relative offset | Type | Meaning |
|---:|---|---|
| 0 | 3 × f32 | Position XYZ |
| 12 | 4 × f32 | Unit quaternion **XYZW** (not GLM's constructor order) |
| 28 | 3 × f32 | Natural logarithm of the positive local-axis standard deviations |
| 40 | 3 × f32 | Linear RGB in [0,1] |
| 52 | f32 | Straight opacity in [0,1] |

The baker emits frames at `i / fps` and an exact final duration sample, shortening
the last interval when necessary. Hybrid adds samples at both handoffs and the
midpoint of free flight when these fall between frames. Readers must use timestamps. Between samples,
linearly interpolate positions, log scales, linear RGB, and opacity; use shortest
path quaternion SLERP, then exponentiate the interpolated scales. Curve details
between samples are approximated; raise FPS for fast motion.

Desktop display RGB is clamped and decoded with the standard sRGB transfer
function when exported. The example is unshaded to avoid lighting prelit colors
twice. Its Compatibility shader converts back to sRGB for that output buffer.
Godot's blending/color pipeline can still differ slightly from the desktop.

Bounds include a three-standard-deviation sphere around every sampled center.
This conservatively encloses intermediate rotations and log-scale interpolation.
The shader adds a 0.3-pixel covariance floor; the example adds a small culling
margin for that screen-space footprint. Near-plane-crossing splats are culled by
center; full analytic clipping is not implemented.

Expected file length is exactly `64 + 4F + 56NF`. The exporter limits files to
512 MiB and streams one frame at a time. A 5,000-splat, two-second, 30 FPS clip
has 61 frames and occupies 17,080,308 bytes (16.29 MiB).

## Example renderer and limits

`splat_cache.gd` validates the format before GPU allocation. `splat_player.gd`
uploads two adjacent frames as float textures, sorts interpolated centers back
to front on the CPU, and draws a MultiMesh. `splat.gdshader` interpolates the
attributes and projects the 3D covariance into a screen-space Gaussian ellipse.
Opaque geometry occludes splats; splats alpha-blend without writing depth.

This example targets Godot 4 desktop Compatibility and has been tested with
Godot 4.7.2. Start at 5,000 splats. It refuses more than 50,000 because the CPU
sort and GDScript updates are intended for a small integration scene. File
validation temporarily holds a float copy of the payload; the file budget is
not a total runtime-memory budget. Large captures need a different renderer.

One active camera and one splat cloud are the supported scene arrangement.
Several overlapping clouds or other transparent objects are not globally sorted.
Web/mobile, VR, large-scene streaming, GPU sorting, and production performance
are unverified. Multiple instances may work when spatially separated but are
not the performance target of this example.

For a packaged game, add `*.gcsplat` to Godot's **Resources → Filters to export
non-resource files/folders**; the reader uses FileAccess, not a resource importer.
See the official [runtime file-loading documentation](https://docs.godotengine.org/en/stable/tutorials/io/runtime_file_loading_and_saving.html).
MultiMesh custom values use lower precision in Compatibility, so the example
splits splat IDs into two small integers; see the official
[MultiMesh documentation](https://docs.godotengine.org/en/stable/classes/class_multimesh.html).

## Verification and future repository boundary

```powershell
ctest --test-dir build -C Release --output-on-failure
godot --headless --path examples/godot --script res://verify_splats.gd
godot --headless --path examples/godot --script res://verify_splat_scene.gd
```

Optionally configure CMake with `-DGC_GODOT_EXECUTABLE=/path/to/godot` to run the
Godot reader against the C++ test fixture as part of CTest. The tests exercise
save/load, legacy projects, extracted baking, sample parity, endpoints, size
limits, atomic failure, SH opt-in, and malformed-cache rejection. Build with
`GC_BUILD_APP=OFF` to verify that no OpenGL/GLFW/ImGui dependency is needed.

The future addon repository should consume this contract and independent fixture
files. It can add an import plugin, a custom player node, editor previews, and
GPU sorting without depending on `Window.cpp`. The slime-game repository can
then depend on an addon release and its own authored/exported assets. Keep the
small reader and example here as the exporter's compatibility test.
