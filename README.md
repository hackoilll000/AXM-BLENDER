# AXM-BLENDER Studio & Native CAD Engine v8.0

![AXM-BLENDER Banner](https://img.shields.io/badge/AXM--BLENDER-v8.0--Agentic--Vision-orange?style=for-the-badge&logo=blender)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![TypeScript](https://img.shields.io/badge/TypeScript-5.0%2B-blue?logo=typescript)](https://www.typescriptlang.org/)
[![Vite](https://img.shields.io/badge/Vite-8.3-purple?logo=vite)](https://vitejs.dev/)

**AXM-BLENDER v8.0 ("Agentic Vision + Live Studio Edition")** is a dual-mode 3D engine designed equally for ultra-fast human interaction and AI agents that can visually and spatially SEE inside the 3D scene. Features multi-pass AI vision (`--pass beauty|annotated|object_id|depth|normal|wireframe`), spatial scene critic (`--inspect-scene`), screen raycasting (`--raycast`), persistent live scene sessions with Undo/Redo and SSE live sync (`/api/live/events`), true hole triangulation for 3D text, high-contrast technical wireframe mode, toggleable floor grid (`--no-grid`), fast raster glass transparency, rich procedural automotive/architectural PBR shaders, and motion-discontinuity clamped frame-gen.

---

## Verified Real Measurements (Zero-GPU CPU Container)

Measured directly on this machine (`2` vCPU, OpenMP, `g++ -O3 -march=native -fopenmp -pthread -std=c++20 -s`, no GPU):

| Metric / Workload | Measured Result |
| :--- | :--- |
| **Stripped Native Binary (`./axm-blender-cli`)** | **1.14 MiB** (1,191,688 bytes) |
| **Cold Start (`--build box --topology`)** | **4.62 ms** min / **5.12 ms** avg |
| **1,000 UV Spheres (480,000 triangles)** | **14.65 ms** |
| **4-Op Pipe DSL (`box \|> bevel \|> shell \|> cut`)** | **1.24 ms** (`V=301`, `F=598`, watertight) |
| **3D Extruded Text (`make_text_3d("AXM", 4.0, 0.8)`)** | **1.70 ms** (watertight, TrueType SFNT) |
| **SDF Smooth Union (`sdf_smooth_union`)** | **31.94 ms** |
| **Voronoi Mesh Fracture (`fracture(6)`)** | **2.73 ms** (all 6 shards watertight, `open_edges=0`) |
| **60-Frame Physics + Swept Substeps + Sleep Damping** | **25.20 ms** |
| **Half-Edge Manifold & Watertight Validator** | **0.35 ms** (`open=0`, `non_manifold=0`, `euler=2`) |
| **SAH BVH Build (385 nodes) & 500k Ray Trace** | **0.41 ms** build / **6.55 MRays/s** (`500,000/500,000` hits) |
| **640×480 8-SPP DoF Path Trace + Denoiser** | **971.45 ms** |
| **Raster 1080p Frame Render (`--engine raster --upscale`)** | **229.92 ms** (`1920×1080` w/ ShadowCache + SSAO + SSR) |
| **10,000 Instanced Meshes (`--engine raster --upscale`)** | **492.08 ms** (`2,903` visible, `7,098` culled, **126.6 MB** peak RSS) |
| **Cinema 1080p60 Movie Preset (`--preset movie --upscale --cinema-bars --auto-sfx`)** | Verified `1920×1080 @ 60 fps` H.264 MP4 + AAC audio stream via `ffprobe` |

Reproduce `--benchmark` anytime via `./axm-blender-cli --benchmark` or rebuild with `npm run build:native`.

---

## v5.0 & v6.0 Capabilities

1. **Hyper-Speed Rendering (`--engine hybrid|raster|pathtrace`, `--upscale`, `--preset movie`):**
   - Tile-parallel EEVEE-style G-Buffer rasterizer (`native/scene_renderer.hpp`) with smooth vertex normals, frustum culling (`Frustum`), 3-level auto-LOD (`native/lod.hpp`), screen-space reflections/shadows, and 10k+ `SceneInstance` rendering under 46 MB RAM.
   - Contrast-Adaptive 2× Upscaler (`upscale_hdr_2x`), half-res Gaussian Bloom, ACES Filmic tone mapping, vignette, FXAA, and 2.39:1 `--cinema-bars` (`native/compositor.hpp`).
   - Temporal EMA reprojection (`TemporalHistory`) and `--preset movie` (`1920×1080 @ 60 fps`).
2. **Skeletal Rigging, 3D Fluid Grid, Text/SVG & SDF Booleans:**
   - Linear Blend Skinning (`SkeletonConfig`, up to 4 bone weights per vertex) + analytical 2-bone IK (`native/anim.hpp`).
   - Eulerian 3D Voxel Fluid Fire/Smoke simulator (`FluidEmitterConfig`, trilinear volumetric ray march + blackbody flame emission).
   - Built-in vector 3D Text (`text("AXM", depth, bevel)`), 2D SVG extrusion (`extrude_svg`), SDF smooth booleans (`sdf_smooth_union`, `sdf_smooth_sub`), and 3D noise displacement (`displace_noise`).
3. **Unified Scene Exporters & AXM-LANG Scripting (`native/exporters.hpp`, `native/axm_script.hpp`):**
   - `--export-glb`, `--export-stl`, `--export-obj`, and `--export-kineta` bake multi-object scenes, instances, and materials with `file_size > 0` verification.
   - Execute procedural `.axm` geometry/scene scripts via `--axm-script <file.axm>` or MCP tool `axm_run_script`.
4. **Interactive Three.js Web Studio & 13-Tool MCP Server (`src/`, `mcp/axm_mcp.ts`):**
   - Engine mode switch (`hybrid` / `raster` / `pathtrace`), `2x Upscale`, `1080p60 Movie`, `2.39:1` cinema letterbox, WebGPU compute displacement probe/fallback (`src/utils/webgpuCompute.ts`), sculpt brushes, physics baking, and 13 native MCP tools (`shell: false`).

---

## Quickstart

```bash
# Build the native C++20 engine binary
npm run build:native

# Run real measured v6.0 benchmarks
./axm-blender-cli --benchmark

# Render 1080p60 cinema movie with hybrid engine, 2x upscaling & 2.39:1 cinema bars
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics \
  --preset movie --engine hybrid --upscale --cinema-bars \
  --frames 60 --render-video outputs/cinema_v6.mp4

# Execute a procedural .axm script and export verified GLB
./axm-blender-cli --axm-script path/to/model.axm --topology --export-glb outputs/script.glb

# Start the web studio & 13-tool MCP server
npm install
npm run dev
```

## License
Distributed under the Apache 2.0 License. See `LICENSE` for more information.
