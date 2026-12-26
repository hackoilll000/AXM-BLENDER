# AXM-BLENDER Studio & Native CAD Engine v3.0

![AXM-BLENDER Banner](https://img.shields.io/badge/AXM--BLENDER-v3.0-orange?style=for-the-badge&logo=blender)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![TypeScript](https://img.shields.io/badge/TypeScript-5.0%2B-blue?logo=typescript)](https://www.typescriptlang.org/)
[![Vite](https://img.shields.io/badge/Vite-8.3-purple?logo=vite)](https://vitejs.dev/)

**AXM-BLENDER v3.0** is a zero-GPU native 3D CAD, multi-object scene graph, procedural PBR path-tracing, keyframe animation, topology/collision validator, 2D+3D thumbnail renderer, and Model Context Protocol (MCP) engine packaged with a Blender-inspired React + Three.js web studio.

---

## Verified Real Measurements (Zero-GPU CPU Container)

Measured directly on this machine (`2` vCPU, OpenMP, `g++ 12.2.0 -O3 -march=native -fopenmp -pthread -std=c++20 -s`, no GPU):

| Metric / Workload | Measured Result |
| :--- | :--- |
| **Stripped Native Binary (`./axm-blender-cli`)** | **439.1 KiB** (449,680 bytes) |
| **Cold Start (`--build box --topology`)** | **3.89 ms** min / **4.72 ms** median |
| **Peak Memory (RSS, `--benchmark`)** | **15.45 – 16.90 MB** |
| **Peak Memory (RSS, 48-frame 15-object scene MP4)** | **20.02 MB** |
| **1,000 UV Spheres (480,000 triangles)** | **13.94 – 18.57 ms** |
| **4-Op Pipe DSL (`box \|> bevel \|> shell \|> cut`)** | **1.25 – 1.48 ms** (`V=301`, `F=598`, watertight) |
| **v3.0 CAD Ops (`extrude + revolve + sweep + subdivide + hollow + mirror`)** | **0.12 – 0.13 ms** (all watertight manifold) |
| **Half-Edge Manifold & Watertight Validator** | **0.25 – 0.28 ms** (`open=0`, `non_manifold=0`, `euler=2`) |
| **SAH BVH Build (385 nodes)** | **0.45 ms** |
| **500,000 BVH Rays (500,000 hits)** | **74.21 ms** (**6.74 MRays/s** peak) |
| **15-Object Scene Build (`turbine_studio.axmscene`, 6,172 tris)** | **9.36 – 11.78 ms** |
| **48-Frame Scene Collision Check (AABB + tri-tri narrow phase)** | **40.40 ms** (`0` interpenetrations) |
| **Multi-Object Scene PNG (`1280x720`, 16 SPP, 4 bounces, A-Trous denoised)** | **23,698 ms** (862,754 bytes) |
| **Multi-Object 2x2 Preview Sheet (`1280x720`, 4 SPP)** | **3,813 ms** (1,080,601 bytes) |
| **48-Frame Animated Scene H.264 MP4 (`640x360`, 24 fps, 4 SPP)** | **91,239 ms** (626,736 bytes, `yuv420p`) |
| **Multi-Object Animated GLB Export (15 nodes, PBR exts, anim tracks)** | **536,352 bytes** (`KHR_materials_transmission`/`ior`/`clearcoat`) |

Reproduce `--benchmark` anytime via `./axm-blender-cli --benchmark` or rebuild with `npm run build:native`.

---

## v3.0 Capabilities

1. **Multi-Object Hierarchical Scene Graph & TLAS/BLAS Path Tracer (`--scene <file.axmscene|json>`)**:
   - Parent-child transforms (`parent`, `pos`, `rot`, `scale`) with world-matrix and inverse-transpose normal propagation.
   - Full PBR Materials: `albedo`, `metallic`, `roughness`, `ior` (Fresnel glass/refraction), `transmission`, `emission`, `emission_strength`, `clearcoat`, plus procedural 3D PBR textures & FBM bump mapping (`wood`, `brushed_metal`, `carbon_fiber`, `marble`, `concrete`, `checker`, `noise_bump`).
   - Scene Lights & Environment: `area_rect`, `point`, `spot`, `sun`, `studio_hdri`, plus depth/exponential `fog`.
   - Two-level BVH (per-object BLAS + scene-level TLAS) + edge-preserving A-Trous wavelet spatial denoiser (bypassable with `--no-denoise`).
2. **Forma-Style Pipe DSL & Watertight Mechanical CAD Ops (`native/dsl.hpp`, `native/cad_ops.hpp`)**:
   - Primitives: `box`/`cube`, `cylinder`, `sphere`, `cone`, `torus`, `extrude(points_2d, height)`, `revolve(profile_2d, segs, angle)`, `sweep(radius, spline_points, segs)`.
   - Modifiers & Booleans (`|>`): `bevel`, `chamfer`, `shell`, `hollow`, `subdivide`, `mirror(x|y|z)`, `cut`, `union`, `intersect`, `move`, `rotate`, `scale`, `array_linear`, `array_radial`, `ground`, `material`.
3. **Keyframe Animation & Automated Collision Check (`native/anim.hpp`, `--check-collisions`, `--time`)**:
   - Object tracks (`pos`, `rot`, `scale`, `emission`) and Camera tracks (`eye`, `target`, `fov`) with `linear`, `ease_in_out`, `cubic_bezier`, and `spring` easing.
   - `--check-collisions` samples animation frames and runs AABB + triangle-triangle intersection checks before export/render.
4. **Real Verified Export Formats (`native/exporters.hpp`)**:
   - **Scene & Single-Mesh GLB (glTF 2.0)**: hierarchical `children` nodes, per-object PBR materials + extensions, and baked `animations` channels (`translation`/`rotation`/`scale`).
   - **STL** (binary 80-byte + triangle records), **OBJ + MTL**, and **KINETA v1.0 JSON**.
5. **Real 9-Tool MCP Server (`mcp/axm_mcp.ts`)**:
   - Uses `child_process.execFile` (`shell: false`), strict input/size limits, and `outputs/` path confinement.
   - Endpoints: `GET /api/mcp/tools`, `POST /api/mcp/tool`, `GET /api/outputs/:filename`.
   - Tools: `axm_build_model`, `axm_pipe_model`, `axm_check_topology`, `axm_render_preview`, `axm_render_thumbnail`, `axm_export_model`, `axm_render_video`, `axm_render_scene`, `axm_render_animated_scene`.

---

## Quickstart

```bash
# Build the native C++20 engine binary
npm run build:native

# Run real measured benchmarks on your machine
./axm-blender-cli --benchmark

# Render showcase multi-object animated scene (GLB + HD still + collision audit)
./axm-blender-cli \
  --scene scenes/turbine_studio.axmscene \
  --check-collisions \
  --export-glb outputs/turbine_v3.glb \
  --render outputs/turbine_hd.png \
  --width 1280 --height 720 --samples 16 --bounces 4

# Render 48-frame 24fps H.264 MP4 animation of the scene
./axm-blender-cli \
  --scene scenes/turbine_studio.axmscene \
  --check-collisions \
  --render-video outputs/turbine_anim.mp4 \
  --width 640 --height 360 --frames 48 --fps 24 --samples 4 --bounces 3

# Single-object Pipe DSL build, topology check, 4-format export & 2x2 preview
./axm-blender-cli \
  --pipe "box(40,20,30) |> bevel(2,3,edges(all)) |> shell(2,faces(top)) |> cut(cylinder(5,25,32) |> move(0,10,0))" \
  --ground --topology \
  --export-glb outputs/model.glb \
  --preview-grid outputs/review_2x2.png \
  --samples 8 --width 320 --height 240

# Start the web studio & MCP server
npm install
npm run dev
```

## License
Distributed under the Apache 2.0 License. See `LICENSE` for more information.
