# Geometry controls

All additions are opt-in. Existing projects and `GCFORMS`/`GCSPLAT` v1 files keep their original defaults.

## Desktop controls

- **Form state machine → Preview → Preserve position velocity:** cubic Hermite positions preserve velocity when changing destinations. Rotations, scales and appearance still use endpoint-v1 interpolation. Enable at a settled endpoint. This initial preview uses CPU evaluation; refined correspondence preparation can still pause it.
- **Topology → Animation → Follow mesh surface:** the timing brush and departure wave use triangle connectivity. Distances are shortest *edge paths*, an intrinsic approximation, not the full heat-method geodesic solve. Unreachable components receive the last wave delay and are not affected by a brush on another component.
- **Topology → Animation → Tangent flow / Flow direction:** an endpoint-preserving curved offset. Select the Flow brush and click the starting surface to prescribe local directions. The field relaxes neighboring directions after parallel transport between vertex normals. Without painted constraints, it projects the global direction into each tangent plane. Zero field values/singularities are allowed. Paint on the starting pose; this is a local flow guide, not obstacle avoidance or fluid simulation.
- **Topology → Animation → Maintain volume:** correct each closed, consistently wound component toward the interpolated endpoint volume. The initial implementation scales each component around its centroid. It rejects collapsed/flipped volumes and extreme correction scales; it is not a collision or local incompressibility solver. Unsupported geometry is reported in the console and cannot be exported with this option.
- **Settings → Topology fitting → Spectral matching:** heat-kernel signatures augment forward correspondence candidates in the regularized fitter. Uses area-normalized cotangent spectra, ignores eigenvector signs, and bypasses spherical matching. Experimental for related shapes; symmetries remain ambiguous. The dense reference solve is bounded to 2048 vertices per mesh; simplify larger inputs first. This does not change arbitrary splat pair-map refinement.
- **Settings → Splats → Curvature sampling:** allocate mesh-derived splats using integrated mean-curvature magnitude and compensate local footprint size for sampling density. Captures retain their existing samples. Count and deterministic identity preparation remain unchanged. Footprints remain circular in their tangent plane; principal-direction anisotropic fitting is not included.

Flow, surface timing and volume correction are evaluated in the shared-topology preview and sampled GLB exporter. They are not live form-library deformation options or topology-changing SDF effects.

## Godot

On `GaussianCakeFormPlayer3D`, enable **Preserve Momentum** for velocity-preserving positional redirection. The shader, sorting positions, snapshots, and culling bounds account for the Hermite tangent. Mesh blend weights use the same curve, while color weights remain normalized and nonnegative. The option may overshoot; endpoint orientation uses the existing shortest quaternion interpolation, without angular-velocity continuity.

Momentum mode takes one synchronous snapshot/reorder per request to avoid freezing the pose while an asynchronous snapshot completes. Large libraries can hitch on that request; ordinary frame playback stays on the existing shader path. Default mode retains the asynchronous snapshot workflow.

The preparation dock includes **Curvature sampling** under preparation settings, using the updated `gc_cli`. The other authoring geometry effects reach Godot through baked GLB clips. No native runtime solver is required.

## Command line and project settings

```powershell
./build/Release/gc_cli.exe new --a source.obj --b target.obj --output shot.gcproject --mode topology --surface-aware 1 --volume 0.8 --flow 0.2 --spectral 0.5
./build/Release/gc_cli.exe export shot.gcproject --output morph.glb
./build/Release/gc_cli.exe new --a source.glb --b target.glb --output splats.gcproject --mode splats --curvature 2
```

Timeline JSON adds `bake.spectral_weight`, `splats.curvature_sampling`, and per-segment style fields `surface_aware`, `volume`, `flow`, `flow_direction`. Each segment's `flow_pins` is a list of `[position, direction]` pairs, each containing two XYZ triples. Missing fields use the old behavior. Source form projects accept `splats.curvature_sampling`, which the Godot preparation dock also writes.

## Verification

`gc_geometry_tests` checks disconnected brush behavior, volume correction/failure atomicity, spectral rigid/scale invariance, tangent-field transport, repeated-interruption velocity, deterministic sampling and project persistence. Existing core, export, splat-export, form-library and form-transport suites remain enabled. Godot's `tests/momentum_test.gd` covers repeated redirects, exact endpoints, clearing velocity and agreement with depth sorting.
