# Complex splat scene transitions

The showcase transitions between a captured cactus, a complete lighthouse island,
and a coral reef. The procedural scenes are generated from the user's SyntaxSplat
reference using its own SDF sampler, baked lighting and PLY exporter. Source
generation and correspondence preparation happen in Gaussian Cake; Godot plays
the prepared endpoint forms and optional pair maps.

| Source | Full-resolution splats | Prepared endpoint |
|---|---:|---:|
| Cactus capture | 139,410 | 48,000 |
| Lighthouse island: 17 parts, 50 primitives | 202,356 | 48,000 |
| Coral reef: 89 parts, 817 primitives | 344,405 | 48,000 |

The scene exports are surface Gaussians generated procedurally. The cactus is an
existing trained Gaussian capture. This comparison exercises both sources without
claiming that procedural splats reconstruct photographic geometry.

## Build the assets

Build the current `gc_cli` target, install Node.js 20+ and Python 3, and prepare a
local three.js **0.160.0** module plus its MIT license as described in
[source preparation](../tools/COMPLEX_SPLAT_SOURCES.md). The build script does not
download dependencies or modify the supplied sources.

```powershell
./tools/build_complex_showcase.ps1 `
  -Reference 'C:/Users/zhulu/Downloads/SyntaxSplat-main/SyntaxSplat-main' `
  -Cactus 'meshes/cactus_splat3_30kSteps_142k_splats.ply' `
  -Three 'out/syntax-complex-work/three.js' `
  -ThreeLicense 'out/syntax-complex-work/THREE-LICENSE' `
  -Cli 'build/Release/gc_cli.exe' `
  -Output 'out/complex-forms' `
  -AuthoringDirectory 'out/authoring'
```

Omit `-AuthoringDirectory` when only the runtime bundle is needed. When supplied,
it receives the prepared PLYs, project, provenance JSON, part IDs and licenses;
the project uses relative paths and can be opened from that directory. It does
not copy the original large cactus capture.

Use `-Plan` to print the intended stages without writing or running the cooker.
Use `-ReuseSources` to skip generation and cook the already prepared PLYs in
`-Sources` (default `out/complex-sources`). These options are useful when changing
correspondence settings while keeping the source geometry fixed.

The default project uses 48,000 splats, 2,400 fitting samples, 16 mixtures,
`color_match=0.35`, `size=1`, `up=0`, `crop=100` and a four-second runtime duration.
The cactus preparation rotates 180 degrees around X once, so all three inputs
are already +Y up and the cooker must not flip them again. The generous crop
radius retains the island water and reef atmosphere. The normal source loader
still filters invalid or negligible records and normalizes each source into
object-local coordinates; this is an object/scene transition showcase, not a
common survey coordinate system.

The 48,000-splat common count is a deliberate downsample from the source files.
Thin features, fish, foliage and transparent shafts can lose detail. Increasing
`-Count` increases endpoint storage and rendering cost, and requires every cleaned
source to supply that many splats. `-Samples` and `-Mixtures` control the initial
correspondence fit; they are not the output splat count.
The current Godot splat player supports at most 50,000 splats; higher core
authoring counts need a player that supports them.

## Cook and refine separately

The helper writes `complex.gcformproject` beside the source PLYs. The equivalent
core commands are:

```powershell
./build/Release/gc_cli.exe forms out/complex-sources/complex.gcformproject --output out/complex-forms
./build/Release/gc_cli.exe refine-forms out/complex-forms/library.json `
  --pairs cactus:island,island:reef,reef:cactus `
  --color-weight 0.35 --passes 8 --neighbors 24
./build/Release/gc_cli.exe inspect-forms out/complex-forms/forms.gcforms
```

The first command cooks each form against a common reference identity set. This
already permits arbitrary destination changes without returning to the cactus.
The second command adds better correspondences for the selected pairs and their
exact inverse maps. It changes the manifest and writes `.gcmap` files; it leaves
the `forms.gcforms` endpoint payload unchanged. Running `forms` again rebuilds
the endpoint library, so run `refine-forms` again afterward. Keep `library.json`,
`forms.gcforms` and all referenced `.gcmap` files together when moving a bundle.

A directed map contains one uint32 destination index per splat plus a 32-byte
header: **192,032 bytes** at 48,000 splats. Three selected undirected pairs
produce six directed maps, about 1.15 MB total. These are correspondence maps,
not animation frames. Duration and playback frame rate do not change their size.
The library stores each endpoint once; unrefined pairs can use the common-ID
correspondence. Refining every possible pair is optional and would add quadratic
map storage as the number of forms grows, so select important transitions.

## Preview and export in the desktop tool

Open **Project & Export → Real-time form library...** and load
`out/complex-sources/complex.gcformproject`. Choose a **Start form**, click
**Set start**, enable **Refine splat transport**, and choose a **Morph to**
destination. The refinement control is available for splats-only libraries;
the topology/splats comparison workflow continues to use its shared identities.

The tool snapshots the displayed pose and solves the new correspondence on a
worker thread. The pose holds while preparation runs, then playback begins
from that same pose. This also permits a fresh solve when redirected partway
through a morph. The panel reports measured cost, RMS travel and preparation
time; solving happens once per requested transition, not every animation frame.

With refinement enabled, **Export form library** exports the full canonical
endpoint library plus a map from the selected **Start form** to the selected
destination and its inverse. It does not export a temporary mid-morph snapshot
as a new canonical form. Use the CLI's `--pairs` option when exporting several
specific edges at once.

Scripted captures can enable the same refinement path:

```powershell
./build/Release/menv.exe --form-project out/complex-sources/complex.gcformproject `
  --mode splats --form-target reef --form-refine 1 `
  --shot out/complex-preview/reef --times 0,0.5,1 --nogui 1
```

Run from a working directory containing `shaders/`. The capture path waits for
the selected transport solve before seeking the requested progress samples.

## What the refinement optimizes

The deterministic solver uses hierarchical assignment followed by bounded
neighbor-swap refinement. Each splat has equal mass. Its cost is:

```text
mean squared object-local position travel
  + color_weight² × mean squared linear RGB distance
```

The selected result cannot exceed the common-ID baseline for that objective.
It is an approximate one-to-one match, not a certified global optimal-transport
solution. Gaussian scale, orientation, opacity and semantic part identity do not
enter the cost. Reducing this objective does not guarantee that every feature
stays coherent or that position travel alone improves when color matching is
weighted. Inspect intermediate frames as well as endpoints.

The CLI reports objective, RMS travel, 95th-percentile travel, swaps and solve
time. `library.json` records `before`/`after` objective, `rms_distance`,
`p95_distance`, `rms_color`, settings, swap count and elapsed milliseconds.
The recorded settings include color weight, passes and neighbor count.
These measurements support comparisons of the actual prepared assets; they
are not playback FPS measurements.

The delivered 48,000-splat endpoints produced the following measurements with
color weight 0.35, eight passes and 24 neighbors. Values come from the staged
`examples/transitions/assets/library.json`; the six directed map entries record
`neighbors: 24`. Reverse maps have the same statistics.

| Pair | Objective before → after | Objective reduction | RMS travel before → after | p95 travel before → after |
|---|---:|---:|---:|---:|
| Cactus → island | 0.366100 → 0.360745 | 1.46% | 0.587018 → 0.583523 | 0.930086 → 0.929074 |
| Island → reef | 0.135402 → 0.114197 | 15.66% | 0.295056 → 0.263447 | 0.493751 → 0.393813 |
| Reef → cactus | 0.449391 → 0.427187 | 4.94% | 0.648540 → 0.633311 | 1.087605 → 1.021176 |

Distances use the cooked object-local coordinate system. These results show a
small gain for cactus → island and a larger gain for island → reef; they do not
imply uniform visual improvement across all pairs. One local authoring run took
approximately 2.5–3.2 seconds per undirected pair. Solve time varies with hardware
and is separate from playback speed. Valid refinement ranges are 0–32 passes
and 1–128 neighbors; zero passes skips the neighbor-swap passes but still
evaluates the hierarchical assignment candidate against the baseline.

At playback, endpoint positions, colors, opacity and Gaussian scales interpolate
and rotations use quaternion interpolation. Redirecting an unfinished morph
starts from the displayed pose. It needs no baked intermediate frames and does
not promise continuous velocity or collision behavior for complex scenery.
See [form libraries](FORM_LIBRARIES.md) for the runtime interpolation contract.

The Godot player consumes precomputed maps when a transition starts at a named
endpoint. If the destination changes mid-transition, or a pair has no stored
map, it snapshots the current pose and follows the stable-ID correspondence to
the new destination. This preserves the displayed pose without running a new
transport solver inside Godot. Once a named endpoint is reached, its outgoing
pair maps can be used again. This is intentionally different from the desktop
authoring preview, which can solve a fresh refined mapping from any snapshot.

## Appearance and provenance

This showcase uses a **DC-only** appearance profile. The original cactus has 45
higher-order spherical-harmonic coefficients per splat; preparation explicitly
discards them and records that loss in `cactus.json`. View-dependent appearance
is therefore absent. The SyntaxSplat exports already contain DC color with
rest-pose lighting. The renderer supplies the low-resolution pixel/palette pass;
pixelation is not part of the PLY format and adding more splats alone does not
reproduce that effect.

The two procedural scenes use the supplied SyntaxSplat MIT license, copyright
(c) 2026 iamvillain. three.js is MIT, copyright 2010–2023 three.js authors. Their
licenses are copied beside the runtime bundle and optional authoring sources.
The cactus is the user's existing local capture; no source URL or redistribution
license was supplied for it. Its provenance remains separate from the MIT
procedural scenes. Source/output SHA256 hashes and exact reproduction details
are in each source JSON and [the source notes](../tools/COMPLEX_SPLAT_SOURCES.md).
