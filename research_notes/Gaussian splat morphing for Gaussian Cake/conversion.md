# Textured mesh conversion, target fidelity and Blender exchange

## Which conversion changes will improve the existing pipeline?

### Takeaway

Fix ellipse orientation at the target first. Then add a deterministic texture-aware variant to the existing CPU generator, preserving face and barycentric coordinates for mesh-driven motion. Profile before adding a GPU converter.

### Cited Findings

- [EA SEED Mesh2Splat](https://github.com/electronicarts/mesh2splat#method) is a 2025 software release based on Scolari's thesis. It goes from GLB triangles to splats without a camera dataset or training. Its [geometry shader](https://github.com/electronicarts/mesh2splat/blob/main/src/shaders/conversion/converterGS.glsl#L305-L414) chooses a dominant projection plane from the face normal, derives scale from lengths of the projection-to-3D Jacobian columns and constructs orientation from an edge and the face normal. It rasterizes *projected geometry* while separately interpolating material UVs. Its [fragment shader](https://github.com/electronicarts/mesh2splat/blob/main/src/shaders/conversion/converterFS.glsl#L40-L92) samples albedo, normal and metallic/roughness maps, appending records with a bounded atomic counter. The shaders declare GLSL 4.60. The [README performance claim](https://github.com/electronicarts/mesh2splat#performance) of under 0.5 ms average is for their converter, without an equivalent Gaussian Cake workload in that section. [EA's license](https://github.com/electronicarts/mesh2splat/blob/main/LICENSE.txt) has three BSD-style conditions including preservation of notices and a restriction on endorsements.
- The working tree already handles OBJ, GLB/glTF, and face-based PLY in [SplatBake.cpp:34–46](../../src/splats/SplatBake.cpp#L34). [MeshSampler::Sample:27–81](../../src/mesh/MeshSampler.cpp#L27) uses a seeded area × positive density CDF and returns triangle and barycentric values. [SplatGenerator::FromMesh:59–94](../../src/splats/SplatGenerator.cpp#L59) optionally weights by curvature, compensates footprint size, uses the triangle frame, equal in-plane scales, thickness 0.05 times radius, opacity 0.9 and prelit color. Triangle ID and barycentrics are temporary. [MeshData::Albedo](../../src/io/MeshData.cpp#L5) uses per-corner UVs, vertex RGB and material factor/texture. [Texture.cpp:36–65](../../src/io/Texture.cpp#L36) discards alpha and samples RGB bilinearly with repeat wrap. [GltfLoader.cpp:136–154](../../src/io/GltfLoader.cpp#L136) imports base color from the PBR material. [MeshData.h](../../src/io/MeshData.h#L6) stores display-space color. The existing material lacks normal and metallic/roughness maps.
- [CMakeLists.txt:24–73](../../CMakeLists.txt#L24) keeps gc_cli and gc_core outside optional OpenGL app dependencies. The [README](../../README.md) describes the 4.1 macOS fallback. [SplatBake.cpp:329–380](../../src/splats/SplatBake.cpp#L329) seeds sampling per filename and caps common count by cleaned captures. [Window.cpp:1031–1081](../../src/app/Window.cpp#L1031) caches settings and chooses a timeline count. [FormLibraryIO.cpp:79–86](../../src/io/FormLibraryIO.cpp#L79) compares the ordered reference records for form prep. [Form library guide](../../docs/FORM_LIBRARIES.md#L85) explains why equal counts alone do not ensure identity.
- [P-MGS, November 2026 preprint, §§3.2–3.3](https://arxiv.org/html/2611.07979v1) allocates initial splats using visibility and image-gradient evidence from multiple views. It optimizes freely with densification, then binds centers to a face with barycentrics and signed normal offset. Equations 7–10 use a frame of two edges and a unit normal, transferring covariance as J Σ Jᵀ on unchanged topology. Fixed per-face counts and texture-only metrics are not their method.
- [Mip-Splatting §5.2, Eq. 10](https://arxiv.org/html/2311.16493) uses an amplitude correction sqrt(det(C) / det(C + sI)) together with screen-space Gaussian filtering. It separately uses training-view information for 3D smoothing. Gaussian Cake adds 0.3 to both diagonals of the projected covariance without this amplitude correction in [splat.vert:57–67](../../shaders/splat.vert#L57), [splat_prep.comp:205–221](../../shaders/splat_prep.comp#L205) and [the Godot sample shader:46–66](../../examples/godot/splat.gdshader#L46).

### Inferences

- Preserve the existing default. At fixed N, test strata over face subregions with weight area × (1 + capped curvature + capped local albedo variation). Use deterministic samples within each material/UV chart. A large flat face with a printed label needs *within-face* allocation. Retain positive area coverage on plain surfaces, calibrate radii to local area per splat, and retain a stable (face, barycentrics) side array. Allocate once per shape or shared template, independent of the neighboring key. Carry settings through CLI, project serialization, form preparation and cache keys. Invalidate dependencies on external texture edits. A CPU texture proxy is our proposed adaptation of P-MGS and needs no training views.
- For a projected lattice, separately test full tangential covariance J Ccell Jᵀ plus small positive normal thickness. Use the actual sample cell spacing in projected coordinates, eigendecompose to recover orthonormal axes, clamp extreme anisotropy and fall back at degenerate triangles. This generalization accounts for shear and goes beyond EA's column lengths. Projected lattice sampling is separate from material UV lookup. For ordinary random area samples, derive the footprint from the sampling pattern or keep circular disks. Blindly mapping UV texel aspect onto random samples can create holes. Add alpha-mask handling only after retaining alpha/material cutoffs and deterministic redistribution of rejected samples. Full PBR needs separate material channels, lighting and export decisions.
- If conversion dominates the profile, GPU candidates can be keyed by face and projected cell, then stably selected/resampled to N with deterministic fallback for small faces. A fragment atomic append index cannot guarantee persistent identity. Keep the CPU path for CLI and older GL. Measure conversion, readback, matching and playback separately. Compare current vs adaptive using [Duck.glb](../../meshes/Duck.glb) and a labeled checkerboard plane with a seam at 5k and 50k splats. Compare equal illumination and camera against a textured mesh for uncovered pixels, linear RGB error around seams, silhouette error, repeatable IDs, key continuity and bake time. Evaluate Mip-Splatting's 2D correction separately on zoom sequences against a supersampled reference. Check both shrinkage and holes from reduced alpha before changing defaults.

### Gaps

- No EA, Blender, or image-quality benchmark run here. Hardware/platform timings and the impact of the proposed density, alpha, anisotropy and filtering changes remain unmeasured.

## Do the current bakes preserve target covariance?

### Takeaway

A synthetic CPU test reproduced a wrong major axis for **64 of 64** records in both the final frame of a .gcsplat clip and the second form of a source-generated .gcforms library. This isolates a preexisting endpoint issue for anisotropic captures and would affect future unequal-axis mesh splats.

### Cited Findings

- [FrameFacing:49–63](../../src/splats/SplatBake.cpp#L49) takes the target normal and the *source* frame. It projects source X onto that plane, losing the target's tangent angle. [RunSplatBake:468–475](../../src/splats/SplatBake.cpp#L468) unconditionally assigns that orientation to every matched target without swapping its scales. Both meshes and captures go through this loop. [SubsampleSplats:139–168](../../src/splats/SplatBake.cpp#L139) retains existing orientation during selection. [PlyLoader::MakeZThinnest](../../src/io/PlyLoader.cpp#L187) jointly permutes scales and frame columns and therefore preserves covariance.
- [Window.cpp:1092–1118](../../src/app/Window.cpp#L1092) uploads the baked endpoints. [CPU playback](../../src/splats/SplatPlayback.cpp#L5) and [GPU preparation](../../shaders/splat_prep.comp#L133) interpolate to those endpoints. The [bump term](../../src/splats/SplatHeat.cpp#L224) is zero at exact endpoints. No restored orientation within that evaluator. There is a *display* exception. When a capture was subsampled, [SplatBake.cpp:384–395](../../src/splats/SplatBake.cpp#L384) prepares a separate larger set (capped), and the [desktop GPU at rest](../../src/app/Window.cpp#L183) can show it for the outer first/last keys. This can mask the issue. A static source preview is separate. [SplatExporter.cpp:59–83](../../src/io/SplatExporter.cpp#L59) explicitly exports the moving subset through the final frame. [FormLibraryIO.cpp:214–228](../../src/io/FormLibraryIO.cpp#L214) takes bake.start for the reference, bake.end for other source forms. Clip migration reads existing frames. This is not a claim that every imported prebuilt form is altered.
- [Existing export tests:70–83](../../tests/splat_export_tests.cpp#L70) compare rotation to playback of the already baked data. The sandbox check below instead knows the pre-bake target. I used the [existing Release CLI](../../build/Release/gc_cli.exe) without rebuilding and temporary files, removed automatically. Identical 4×4×4 grids span [-1,1] in all axes. No crop, up-axis change, size change or downsampling affects this fixture. All target ellipses have scales (0.20, 0.05, 0.01), rotated 90° about Z. At t=1 the expected covariance is diag(0.0025, 0.04, 0.0001), but the exported clip retains identity rotation, hence diag(0.04, 0.0025, 0.0001). The Cxx check failed for 64/64 records in each output. This is a constructed counterexample, not an estimate of how often real scenes fail. [GCSPLAT layout](../../docs/ANIMATED_SPLATS.md#L99) and [GCFORMS layout](../../src/io/FormLibraryIO.cpp#L174) explain the offsets.
- Reproducer tested with Python 3 standard library from the repository root using the existing Windows build. PLY quaternions are wxyz, both output formats store xyzw and log scales. Expected after a fix is zero mismatches in both.

```python
from pathlib import Path
from itertools import product
import json, math, struct, subprocess, tempfile
exe = Path('build/Release/gc_cli.exe').resolve()
with tempfile.TemporaryDirectory() as d:
    root = Path(d)
    def run(*args):
        subprocess.run([str(exe), *args], cwd=root, check=True, stdout=subprocess.DEVNULL)
    names = 'x y z f_dc_0 f_dc_1 f_dc_2 opacity scale_0 scale_1 scale_2 rot_0 rot_1 rot_2 rot_3'.split()
    header = ('ply\nformat binary_little_endian 1.0\nelement vertex 64\n' +
              ''.join('property float '+x+'\n' for x in names) + 'end_header\n')
    for i, angle in enumerate([0, math.pi/2]):
        rows = (struct.pack('<14f', *p, 0, 0, 0, 2, *map(math.log, [.2,.05,.01]),
                            math.cos(angle/2), 0, 0, math.sin(angle/2))
                for p in product([-1,-1/3,1/3,1], repeat=3))
        (root/('ab'[i]+'.ply')).write_bytes(header.encode()+b''.join(rows))
    run('new','--a','a.ply','--b','b.ply','--mode','splats','--count','64',
        '--samples','200','--mixtures','1','--up','0','--crop','100','--duration','1',
        '--output','t.gcproject')
    run('export','t.gcproject','--fps','2','--output','t.gcsplat')
    forms = [{'name':k,'source':k+'.ply'} for k in 'ab']
    spec = dict(format='GaussianCakeFormProject',version=1,
                splats=dict(reference='a',forms=forms,count=64,samples=200,
                            mixtures=1,up=0,crop=100,color_match=0))
    (root/'t.gcformproject').write_text(json.dumps(spec))
    run('forms','t.gcformproject','--output','prepared')
    for file in ['t.gcsplat','prepared/forms.gcforms']:
        data = (root/file).read_bytes()
        n, chunks, at24 = struct.unpack_from('<3I',data,16)
        start = 64 + (4*chunks if file.endswith('gcsplat') else at24) + (chunks-1)*56*n
        records = [struct.unpack_from('<14f', data, start+56*i) for i in range(n)]
        def covxx(row):
            x,y,z,w = row[3:7]
            first = [1-2*y*y-2*z*z, 2*x*y-2*w*z, 2*x*z+2*w*y]
            return sum(entry**2 * math.exp(2*s) for entry,s in zip(first,row[7:10]))
        print(file, n, 'target records, wrong Cxx', sum(abs(covxx(r)-.0025)>1e-6 for r in records),
              'first Cxx', round(covxx(records[0]),6))
```

### Inferences

- First add a regression comparing the full R diag(scale²) Rᵀ to the pre-reorientation matched target, including a circular control, 45° and 90° rotations, both transition directions, and the junction of A→B and B→C. For an ellipse, keep the true target frame or choose the closest covariance-equivalent proper frame by paired sign flips. If permuting axes also permute scales and retain thin Z. Only a circular disk tolerates arbitrary tangent spin. Check intermediate SH highlights too. [Window.cpp:759–772](../../src/app/Window.cpp#L759) and [the compute shader](../../shaders/splat_prep.comp#L169) use relative frames to rotate the view direction for SH. Endpoint SH can still evaluate correctly because that relative rotation cancels, independent of the footprint error.
- For the mesh-driven path, do not force transported ellipses through the normal-only reconstruction. The existing center, quaternion and three scales in each frame can represent anisotropic results without changing the clip layout.

### Gaps

- The desktop GPU was inspected in source only. The binary test used an existing build. Its exact source revision was not independently established. Test again on a fresh build before merging any fix.

## Which Blender and reverse-conversion workflows are worth supporting?

### Takeaway

Use KIRI as an external editor and test interchange with one static 3DGS PLY first. Keep motion, identity and controller data in the project and its native animation formats.

### Cited Findings

- [KIRI's official guide](https://www.kiriengine.app/3d-tools/3dgs-render) describes import/edit/export of 3DGS PLY, 3DGS-specific transform application including SH, experimental proxy rig baking, and PLY sequences. It warns against vertex count changes after binding and distinguishes shader-only edits from exportable changes. [KIRI v4's guide](https://www.kiriengine.app/blog/kiri-engine-3DGS%20Render-Blender-v4.0) documents experimental triangulated OBJ + MTL + image to PLY. The [repository license](https://github.com/Kiri-Innovation/3dgs-render-blender-addon/blob/main/LICENSE) is GPL v2. File exchange avoids embedding Blender Python in the native app.
- [PlyLoader.cpp:61–181](../../src/io/PlyLoader.cpp#L61) accepts uncompressed binary little-endian float vertex properties xyz, f_dc_0..2, opacity logit, scale_0..2 in log space, rot_0..3 wxyz, optional channel-major f_rest up to degree 3. It clamps decoded DC. [Cleanup:211–273](../../src/io/PlyLoader.cpp#L211) drops invisible/broken records, rotates geometry and SH for up-axis conversion, crops and normalizes. CLI new [defaults](../../src/cli/main.cpp) use up=1 and crop=1.5. [Source forms](../../src/io/FormLibraryIO.cpp#L218) default to up=0 and crop=100. [Splat export](../../src/io/SplatExporter.cpp#L46) and [form prep](../../src/io/FormLibraryIO.cpp#L113) require explicit discard of nonzero higher SH, storing linear RGB. [The existing synthetic capture generator](../../tools/make_capture.py#L98) and [SH tests](../../tests/tests.cpp#L59) provide fixtures.
- [MeshSplats by Tobiasz et al.](https://arxiv.org/html/2502.07754v1) is the distinct paper named on the first image label. After training, it maps flat Gaussian elements to individual mesh faces for ray tracing, with optional refinement. This is an inverse-direction rendering representation, with no guarantee of a connected, watertight deformation cage. [MILo](https://arxiv.org/abs/2506.24096) instead builds explicit connectivity inside a differentiable training loop. Neither is a one-click general topology solver for an arbitrary imported PLY.

### Inferences

- Test a small asymmetric synthetic degree-3 PLY with KIRI, export unchanged then rotated 90° using KIRI's transform tool, and check headers before import. Explicitly set equivalent up/crop, account for normalization (retain/invert the original transform for true world-space exchange), compare counts, means, covariance, baseline color and SH values for correspondingly rotated viewpoints. Test the loader before OT or DC-only export. Add a native static snapshot writer later if needed. Invert the loader's DC and activation encodings, handle extreme opacity with an explicit epsilon, and distinguish display RGB from linear export RGB. Avoid double gamma and double rotation. A standard static capture carries neither Gaussian Cake IDs/contracts nor timeline, easing, pins, proxies or pair maps. PLY sequences also need explicit timing and identity treatment. For a first demo, edit an endpoint in Blender, export its PLY and prepare the morph inside Cake.

### Gaps

- KIRI's actual exported property types, transform conventions and SH fidelity for the installed version were not tested. No verified native .gcforms or .gcsplat round trip through KIRI.
