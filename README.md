# AXM-BLENDER Studio & Native CAD Engine v9.0.0

![AXM-BLENDER Banner](https://img.shields.io/badge/AXM--BLENDER-v9.0.0--Agentic--Vision-orange?style=for-the-badge&logo=blender)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![TypeScript](https://img.shields.io/badge/TypeScript-5.0%2B-blue?logo=typescript)](https://www.typescriptlang.org/)
[![Vite](https://img.shields.io/badge/Vite-8.3-purple?logo=vite)](https://vitejs.dev/)

**AXM-BLENDER v9.0.0** combines a zero-GPU **C++20 + OpenMP** production rendering & CAD core (`native/`), a **23-tool** Express MCP server with persistent live sessions and SSE sync (`mcp/axm_mcp.ts`), an interactive **React + Three.js** Web Studio (`src/`), and **AXM-LANG** scripting bindings/prototypes (`axm-bindings/`).

> **Architecture note:** The production rendering, BVH, physics, compositor, AI vision, and CAD geometry engine is implemented in **C++20 + OpenMP** (`native/`). `axm-bindings/` holds 29 AXM-LANG module prototypes and bindings (including `axm-bindings/io/kineta_export.axm`), while `native/axm_script.hpp` provides the lightweight built-in script runner.

---

## Verified Real Measurements (Zero-GPU CPU Container)

Measured directly on this machine (`2` vCPU, `4 GB` RAM, OpenMP, `g++ 12.2.0 -O3 -std=c++20 -fopenmp -pthread -Wall -Wextra -s`, no GPU) via `./axm-blender-cli --benchmark`:

| Metric / Workload | Measured Result |
| :--- | :--- |
| **Stripped Native Binary (`./axm-blender-cli`)** | **1,310,536 bytes** (**1.25 MiB**) |
| **Cold Start (`--build box --topology`, 5 runs)** | **7.28 ms** min / **16.25 ms** avg |
| **1,000 UV Spheres (480,000 triangles)** | **16.187 ms** |
| **4-Op Pipe DSL (`V=301`, `F=598`, watertight)** | **1.435 ms** |
| **CAD v3 Ops (all watertight)** | **0.126 ms** |
| **3D Extruded Text (`text_watertight=true`)** | **1.937 ms** |
| **SDF Smooth Union (`sdf_smooth_union`)** | **36.775 ms** |
| **Voronoi Mesh Fracture (`fracture(6)`, all watertight)** | **3.885 ms** |
| **60-Frame Physics (`physics_impacts_detected=1`)** | **29.789 ms** |
| **Half-Edge Manifold & Watertight Validator** | **0.761 ms** (`manifold=true`, `watertight=true`) |
| **SAH BVH Build (385 nodes)** | **1.697 ms** |
| **BVH Ray Trace (500,000 / 500,000 hits)** | **169.274 ms** (**2.954 MRays/s**) |
| **640×480 8-SPP Path Trace** | **1154.594 ms** |
| **Raster 1080p Frame Render** | **275.252 ms** |
| **Hybrid 1080p Frame Render** | **1277.324 ms** |
| **10,000 Instanced Meshes (720p raster)** | **662.227 ms** (`2,903` visible, `7,098` culled) |
| **Peak RSS (full benchmark suite)** | **129.660 MB** |
| **Total Benchmark Elapsed** | **3634.847 ms** |

Reproduce anytime with `./axm-blender-cli --benchmark` or inspect the engine version with `./axm-blender-cli --version`.

---

## Core Capabilities (v9.0.0)

1. **Multi-Pass AI Vision & Spatial Perception (`native/ai_vision.hpp`, `native/scene_renderer.hpp`):**
   - `--pass <beauty|annotated|object_id|depth|normal|wireframe>`, `--aov <csv>`, `--inspect-scene`, `--raycast X,Y`, `--look-at <object_name>`, `--orbit-angles <csv>`, and `--no-grid`.
2. **Hyper-Speed Rendering & Compositing (`native/scene_renderer.hpp`, `native/compositor.hpp`, `native/gpu_backend.hpp`):**
   - Tile-parallel EEVEE-style G-Buffer rasterizer (`--engine raster|hybrid|pathtrace`), static shadow caching, frustum culling, 3-level auto-LOD (`native/lod.hpp`), 10k+ `SceneInstance` rendering, A-Trous edge-aware denoiser (`--denoise`), Contrast-Adaptive 2× upscaling (`--upscale`), Dual-Kawase bloom, ACES Filmic tone mapping, FXAA, 2.39:1 `--cinema-bars`, motion-discontinuity clamped `--frame-gen`, and runtime Vulkan probe with honest CPU fallback reporting.
3. **CAD, Text/SVG, SDF, Modifiers, Physics & Rigging (`native/`):**
   - Half-edge manifold & watertight validator, Pipe DSL (`|>`), TrueType SFNT 3D hole-triangulated text, SVG extrusion, SDF smooth booleans, v9 modifier stack (`native/modifiers_v9.hpp`), rigid-body physics (swept substeps >= 10), Voronoi shatter, PBD cloth, 3D voxel fluid fire/smoke, skeletal LBS + 2-bone IK (`native/anim.hpp`), and procedural 44.1 kHz WAV `--auto-sfx` synthesis.
4. **Unified Exporters & Interop (`native/exporters.hpp`, `axm-bindings/io/kineta_export.axm`):**
   - `--export-glb`, `--export-stl`, `--export-obj`, and `--export-kineta` bake single meshes or multi-object scenes with `file_size > 0` verification and KINETA v1.0 `3d_mesh` JSON layers.
5. **Interactive Web Studio & 23-Tool MCP Server (`src/`, `mcp/axm_mcp.ts`):**
   - Live SSE session sync (`/api/live/events` + `/api/live/sync`) with Undo/Redo, Outliner, Modifier Stack, Shader Graph, Playtest Walkthrough, Sculpt brushes, WebGPU probe/fallback (`src/utils/webgpuCompute.ts`), and 23 native MCP tools invoked safely via `execFile` (`shell: false`).

---

## Repository Layout

- `native/` — Production C++20 + OpenMP rendering, CAD, physics, AI vision, and exporter headers (`main.cpp`).
- `mcp/axm_mcp.ts` — 23-tool Express MCP server with live session Undo/Redo and SSE sync.
- `src/` — React + TypeScript + Three.js interactive Studio workbench.
- `scenes/` — Built-in `.axmscene` sample scenes (`cinema_vfx_v4.axmscene`, `turbine_studio.axmscene`).
- `axm-bindings/` — 29 AXM-LANG module prototypes/bindings (including `io/kineta_export.axm`).
- `docs/` — Technical specifications (`docs/AXM_BLENDER_AI_SPEC.md`).
- `scripts/build.sh` & `Makefile` — Reproducible zero-warning build into `build/axm-blender-cli`.

---

## Quickstart

```bash
# Build native C++20 engine into build/axm-blender-cli (0 warnings under -Wall -Wextra)
bash scripts/build.sh
# or: make
# or build directly to ./axm-blender-cli in project root:
npm run build:native

# Verify version and run measured benchmarks
./axm-blender-cli --version
./axm-blender-cli --benchmark

# Render AI vision passes (beauty | annotated | object_id | depth | normal | wireframe)
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --engine raster --pass annotated \
  --width 960 --height 540 --samples 1 \
  --render outputs/annotated.png

# Inspect scene framing & raycast screen center
./axm-blender-cli --scene scenes/cinema_vfx_v4.axmscene --inspect-scene
./axm-blender-cli --scene scenes/cinema_vfx_v4.axmscene --raycast 0.5,0.5

# Build beveled 3D text, validate topology & export KINETA v1.0 JSON
./axm-blender-cli \
  --pipe 'text("AXM 9", 4.0, 0.8) |> bevel(0.15, 2, edges(all))' \
  --ground --topology \
  --export-kineta outputs/axm_text.kineta.json

# Start the Web Studio & 23-tool MCP server
npm install
npm run dev
```

## License

Distributed under the Apache License 2.0. See [`LICENSE`](LICENSE) for the full text.
Copyright 2026 Ayush Mondal.
