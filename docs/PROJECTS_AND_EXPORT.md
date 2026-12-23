# Projects and Godot export

Save an editable morph as a `.gcproject` file. Export a Topology animation as
`.glb`, or a Splats animation as `.gcsplat`, to play it in Godot. For the splat
workflow and editable example scene, see [Animated splats](ANIMATED_SPLATS.md).

## Save your work

1. Choose **Topology** or **Splats** mode and add your sources to the **Animation** timeline.
2. In **Project & Export**, click **Save...** and choose a folder and filename.
3. Use **Load...** to browse for a saved `.gcproject` file.

The picker remembers your last location and adds the file extension for you.
Cancel closes the picker without changing your project or path.

The project keeps your timeline, styles, easing, pins, timing paint, spread
origin, bake settings, and export options. It references the source meshes;
it does not copy them into the project. Keep those files with your project
when moving it to another folder or computer.

## Press a shape down

1. In **Topology**, choose the tall pose as the first key and a shorter pose as the second. Start with **Classic** easing.
2. Under **Settings**, enable **Keep base planted**. Leave **Auto-detect vertex matches** on.
3. Click **Bake** and scrub the timeline. For a straight path between sculpted poses, turn off **Rigid motion**. To start the motion at the tip, try **Spread from → Top** with a small spread.

Both settings apply to shared-topology steps in preview and GLB export.
Each input still scales independently to fit the preview. **Keep base planted** aligns
the lowest Y of each pose to the first key, then shifts each frame vertically to
keep contact after easing, bounce and geometry effects. The point touching the
floor can change. The base can spread or move sideways. A stray low vertex can
set the floor, and uniform vertical droop is canceled by grounding.

**Auto-detect vertex matches** checks each pair independently when you bake.

- **Direct** means both meshes have the same vertex count after welding and the same ordered triangle indices. This works even if UV seams split different numbers of vertices in the two files. Direct matches skip OT and preserve the original corner UVs when the source faces are intact.
- **OT fit** means the order differs, you added pins, you enabled spectral matching or you turned off automatic detection. The tool aligns the shapes with optimal transport and fits a shared surface. Hover over the step's badge for details.

The check relies on the ordering supplied by the models. It cannot verify that
symmetrical parts have the same artistic meaning. To force fitting, turn off
**Auto-detect vertex matches** and bake again. Steps that change topology still
use the existing Piecewise path in Auto mode.

```powershell
./build/Release/gc_cli.exe new --a tall.glb --b short.glb --ground-base 1 --rigid 0 --output out/press.gcproject
./build/Release/gc_cli.exe export out/press.gcproject --output out/press.glb
```

The project stores these switches in `bake.ground_base` and `bake.match_order`.
Grounding defaults to off. Automatic matching defaults to on, including when a
project omits `match_order`. Explicit saved values are respected. Use
`--match-order 0` with `gc_cli new` or scripted `menv` runs to force fitting.

## Export a morph

Export controls sit directly below Save and Load in the same window.

1. Select the step you want to export in **Animation**.
2. Start with **FPS = 30** and **Scale = 1**.
3. Click **Export GLB...**, choose the destination, and save.

The button shows **Exporting...** while it works. Hover over the final status
for the saved path or error details. The selected paths are shown in the window;
you do not need to type them. Existing files ask for confirmation before replacement.

Export requires **shared topology**: one connected mesh must be able to reshape
into the other without changing its holes or connectivity. Use the Auto or
Shared Topology method. SDF, Piecewise, splats, and particles cannot export to
GLB in this version.

## Try the Godot example

After [building the app](../README.md#how-to-run), run these commands from the
repository root on Windows:

```powershell
./build/Release/gc_cli.exe new --a meshes/bunny.obj --b meshes/MaleHead.obj `
  --output out/godot-demo.gcproject --duration 3 --style ripple

./build/Release/gc_cli.exe export out/godot-demo.gcproject `
  --output examples/godot/morph.glb
```

Then open [examples/godot/project.godot](../examples/godot/project.godot) in
Godot 4, wait for the import, and press **F5**.

**Space** pauses or resumes. **Left/Right** orbit the camera. Drag the slider
to scrub. The demo plays the morph back and forth.

Generate the GLB before opening the example on a fresh checkout. The scene
references it directly, and generated GLBs are not stored in Git.

To edit the demo, open `main.tscn`. Its camera, light, environment, morph, and
controls are visible in the Scene tree. Expand **Morph** to inspect the imported
mesh and animation. Adjust the camera under **CameraRig**; the playback script
preserves its local position and rotation while orbiting.

For your own game, copy the GLB into your Godot project, add it to a scene,
and play its **Morph** animation with the imported **AnimationPlayer**.
The example has been tested in Godot 4.7.2 with the Compatibility renderer.

## What the export includes

| Part | Exported result |
|---|---|
| Motion | Easing, spread, painted timing, droop, bounce, and rigid motion are baked into the animation. |
| Shape | One mesh is used throughout, with direct correspondence when mesh order matches and the option is enabled. |
| Appearance | Starting vertex colors and available base-color textures stay fixed. |
| Duration | Bounce can add time at the end so the motion settles. |
| Size | Each input is centered and scaled to a maximum dimension of 2 before optional floor alignment. **Scale** adjusts the result. |

The export contains one selected step, not the whole timeline. Endpoint shapes
may differ slightly from the editor's original meshes. Changing textures,
animated colors, full PBR materials, and original source units are not preserved.

## If export fails

Hover over **Export failed** to read the reason.

| Problem | Try this |
|---|---|
| Incompatible topology | Choose a compatible pair of meshes and use Auto or Shared Topology. |
| Missing source file | Restore the mesh at its saved path, or update the project reference. |
| Too many targets or too much sample data | Lower FPS, shorten the step, or increase the CLI reduction tolerance. |
| Bounce does not settle | Reduce Bounce, or raise `settle_seconds` in the project file. |
| Godot cannot open the example scene | Generate `examples/godot/morph.glb` first, then let Godot import it. |

## Developer reference

<details>
<summary>Command line, core libraries, and technical limits</summary>

### Build without a window or GPU

```bash
cmake -B build/core-only -DGC_BUILD_APP=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core-only --config Release --parallel
ctest --test-dir build/core-only -C Release --output-on-failure
```

This builds the core, file tools, CLI, and tests without GLFW, OpenGL, or ImGui.
Visual Studio puts the CLI in `build/core-only/Release/gc_cli.exe`.
Single-configuration generators put it directly in `build/core-only`
as `gc_cli` or `gc_cli.exe`.

Desktop file pickers use the Windows Common Item Dialog, AppleScript on macOS,
or an installed Zenity-compatible helper or KDialog on Linux. These are not
needed for the headless build or CLI.

### Useful CLI options

```powershell
./build/Release/gc_cli.exe inspect out/godot-demo.gcproject
./build/Release/gc_cli.exe export out/godot-demo.gcproject --output out/morph.glb `
  --segment 0 --fps 30 --tolerance 0.001 --scale 1
```

`--segment` counts from zero and defaults to the saved selection.
`--tolerance` controls how much sampled motion can be simplified to reduce file
size; `0` keeps every sample.

### Reuse the C++ core

| Target | Purpose | Main functions |
|---|---|---|
| `gc_core` | Source loading, mesh/splat baking, CPU playback | `RunTrueMorphBake`, `RunSplatBake`, `EvaluateSharedMorph`, `EvaluateSplatMorph` |
| `gc_io` | Project files, GLB and animated splat export | `SaveProject`, `LoadProject`, `ExportProjectGLB`, `ExportProjectSplats` |
| `gc_gl` | OpenGL rendering | Used by the desktop app, `menv` |

The editor and exporter share the same CPU morphing code. Bake progress callbacks
run on the calling thread. Godot currently plays the exported animation;
runtime baking through a GDExtension is not included.

### Format and limits

- **Project files:** version 2 JSON (version 1 still loads), with stable asset IDs and relative paths where
  possible. They also preserve loop/selection state and the random seed. Loading
  keeps the saved quality settings. Failed loads leave the current project intact;
  saves and exports replace the destination only after a complete write.
- **GLB animation:** position, normal, and tangent morph targets with animated
  weights. Y-up orientation and a positive uniform node scale.
- **Sampling:** 30 FPS by default. Springs advance sequentially in steps no larger
  than 1/120 second, with up to 5 seconds allowed for settling.
- **Reduction:** default position tolerance is 0.001 of the initial mesh diagonal;
  normal tolerance is 0.01. Error is checked at sampled frames, not continuously.
- **Limits:** 256 retained morph targets, 512 MiB of sample arrays, and a GLB smaller
  than 4 GiB. Textured meshes can grow larger because UV seams duplicate vertices.

To check a Godot import from the terminal, replace `godot` with your executable:

```bash
godot --headless --path examples/godot --editor --import
godot --headless --path examples/godot --script res://verify_import.gd
```

</details>
