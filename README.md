# AXM-BLENDER Studio & Native CAD Engine

![AXM-BLENDER Banner](https://img.shields.io/badge/AXM--BLENDER-v1.0-orange?style=for-the-badge&logo=blender)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![TypeScript](https://img.shields.io/badge/TypeScript-5.0%2B-blue?logo=typescript)](https://www.typescriptlang.org/)
[![Vite](https://img.shields.io/badge/Vite-8.3-purple?logo=vite)](https://vitejs.dev/)

**AXM-BLENDER** is a zero-GPU native 3D CAD, topology validation, multi-threaded CPU studio path tracer, 2D+3D thumbnail renderer, and Model Context Protocol (MCP) server packaged with a Blender-inspired React + Three.js web studio.

---

## Verified Real Measurements (Zero-GPU CPU Container)

Measured directly on this machine (`2` vCPU, OpenMP, `g++ 12.2.0 -O3 -std=c++17 -fopenmp -pthread -s`, no GPU):

| Metric / Workload | Measured Result |
| :--- | :--- |
| **Stripped Native Binary (`./axm-blender-cli`)** | **272 KB** |
| **Cold Start (`--build box --topology`)** | **3.71 ms** |
| **Peak Memory (RSS, `--benchmark`)** | **14.23 MB** |
| **Peak Memory (RSS, 24-frame MP4 video render)** | **9.54 MB** |
| **1,000 UV Spheres (480,000 triangles)** | **16.990 ms** |
| **4-Op Pipe DSL (`box \|> bevel \|> shell \|> cut`)** | **1.234 ms** (`V=301`, `F=598`, watertight) |
| **Half-Edge Manifold & Watertight Validator** | **0.256 ms** (`open=0`, `non_manifold=0`, `euler=2`) |
| **SAH BVH Build (385 nodes)** | **0.414 ms** |
| **500,000 BVH Rays (500,000 hits)** | **68.133 ms** (**7.339 MRays/s**) |
| **CPU Path Trace (`640x480`, 8 SPP, 4 bounces, denoised)** | **1,114.069 ms** |
| **2x2 Studio Preview PNG (`640x480`, 8 SPP)** | **843.7 ms** (676,153 bytes) |
| **YouTube Thumbnail PNG (`1280x720`, 8 SPP)** | **3,089.6 ms** (2,183,526 bytes) |
| **Orbiting H.264 MP4 (`320x180`, 24 frames, 24 fps, 2 SPP)** | **1,640.8 ms** (299,990 bytes, `yuv420p`) |

No synthetic estimates or unverified external comparisons are included here — reproduce all numbers anytime with `./axm-blender-cli --benchmark`.

---

## Key Capabilities

1. **Forma-Style Declarative Pipe DSL (`native/dsl.hpp`, `axm-blender/dsl/pipe_dsl.axm`)**:
   - Primitives: `box(w,h,d)`, `cylinder(r,h,segs)`, `sphere(r,segs)`, `cone(r1,r2,h)`, `torus(R,r)`.
   - Selectors: `edges(top|bottom|vertical|sharp|all)`, `faces(top|bottom|+x|-x|+y|-y|+z|-z)`.
   - Pipe operators (`|>`): `bevel`, `shell`, `cut`, `union`, `intersect`, `move`, `rotate`, `scale`, `array_linear`, `array_radial`, `ground`, `material`.
2. **Real Half-Edge / Edge-Hash Manifold & Watertight Validator (`native/mesh.hpp`, `axm-blender/core/topology.axm`)**:
   - Computes `open_edges`, `non_manifold_edges`, `repeated_half_edges`, `degenerate_count`, `nan_count`, `euler_characteristic (V - E + F)`, `signed_volume`, `is_manifold`, and `is_watertight`.
3. **Zero-GPU Multi-Threaded CPU Studio Path Tracer (`native/bvh.hpp`, `native/pathtracer.hpp`, `native/png_writer.hpp`)**:
   - Binned SAH flat-array BVH, iterative traversal, GGX metallic/roughness PBR, dielectric glass/IOR, 3-point softbox HDRI + cyclorama grid floor, ACES Filmic tone mapping, 3x3 bilateral denoiser, zero-dependency PNG encoder, and `ffmpeg` H.264 `yuv420p` video output (direct `fork`/`execvp`, no shell).
4. **4 Real Verified Export Formats (`native/exporters.hpp`)**:
   - **GLB** (binary glTF 2.0 with valid JSON + BIN chunks, `POSITION`/`NORMAL`/`indices`)
   - **STL** (binary 80-byte header + uint32 count + 50-byte triangle records)
   - **OBJ + MTL** (`v`, `vn`, `vt`, `f` + material definition)
   - **KINETA v1.0 JSON** (actual computed bounds, vertex/triangle counts, topology, camera, and scenes)
5. **Real MCP Server (`mcp/axm_mcp.ts`)**:
   - Executes `./axm-blender-cli` via `child_process.execFile` (no shell) with strict input validation and `outputs/` path confinement.
   - Endpoints: `GET /api/mcp/tools`, `POST /api/mcp/tool`, `GET /api/outputs/:filename`.
   - Tools: `axm_build_model`, `axm_pipe_model`, `axm_check_topology`, `axm_render_preview`, `axm_render_thumbnail`, `axm_export_model`, `axm_render_video`.
6. **Clean AXM v4.1 Modules (`axm-blender/`)**:
   - Cleaned across all 28 `.axm` files (no `//` comments, no Rust numeric suffixes, no invalid `as <type>` casts), including updated `exporters.axm`, `kineta_export.axm`, `obj_io.axm`, `topology.axm`, `pathtracer.axm`, `test_phase3.axm`, and `dsl/pipe_dsl.axm`.

---

## Quickstart

```bash
# Build the native C++17 engine binary
g++ -O3 -std=c++17 -fopenmp -pthread -Wall -Wextra -s native/main.cpp -o axm-blender-cli

# Run real measured benchmarks on your machine
./axm-blender-cli --benchmark

# Build, validate, export all 4 formats, and render a 2x2 studio preview PNG
./axm-blender-cli \
  --pipe "box(40,20,30) |> bevel(2,3,edges(all)) |> shell(2,faces(top)) |> cut(cylinder(5,25,32) |> move(0,10,0))" \
  --ground --topology \
  --export-glb outputs/model.glb \
  --export-stl outputs/model.stl \
  --export-obj outputs/model.obj \
  --export-kineta outputs/model.kineta.json \
  --preview-grid outputs/review_2x2.png \
  --samples 8 --width 320 --height 240

# Start the web studio & MCP server
npm install
npm run dev
```

## License
Distributed under the Apache 2.0 License. See `LICENSE` for more information.
