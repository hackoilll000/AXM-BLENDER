# AXM-BLENDER Studio & Native CAD Engine v4.0

![AXM-BLENDER Banner](https://img.shields.io/badge/AXM--BLENDER-v4.0-orange?style=for-the-badge&logo=blender)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![TypeScript](https://img.shields.io/badge/TypeScript-5.0%2B-blue?logo=typescript)](https://www.typescriptlang.org/)
[![Vite](https://img.shields.io/badge/Vite-8.3-purple?logo=vite)](https://vitejs.dev/)

**AXM-BLENDER v4.0 ("Hollywood VFX, Physics & Full 3D Studio Engine")** is a zero-GPU native 3D CAD, deterministic rigid-body/cloth/particle physics, Voronoi fracture, 2-bone IK animation, volumetric/DoF/SSS path-tracing, 3D model importing, 2D+3D thumbnail rendering, and 12-tool MCP engine paired with an interactive Three.js sculpting & physics React studio.

---

## Verified Real Measurements (Zero-GPU CPU Container)

Measured directly on this machine (`2` vCPU, OpenMP, `g++ -O3 -march=native -fopenmp -pthread -std=c++20 -s`, no GPU):

| Metric / Workload | Measured Result |
| :--- | :--- |
| **Stripped Native Binary (`./axm-blender-cli`)** | **787.4 KiB** (806,328 bytes, `< 1 MB`) |
| **Cold Start (`--build box --topology`)** | **3.27 ms** min / **3.38 ms** avg (`< 5 ms`) |
| **Peak Memory (RSS, `--benchmark`)** | **16.19 – 16.50 MB** |
| **Peak Memory (RSS, 60-frame Cinema MP4 + AAC Audio)** | **20.88 MB** |
| **1,000 UV Spheres (480,000 triangles)** | **14.01 – 14.14 ms** |
| **4-Op Pipe DSL (`box \|> bevel \|> shell \|> cut`)** | **1.30 ms** (`V=301`, `F=598`, watertight) |
| **Voronoi Mesh Fracture (`fracture(6)`)** | **2.56 – 2.59 ms** (all 6 shards watertight, `open_edges=0`) |
| **60-Frame Physics + PBD Cloth + Particle VFX Sim** | **24.74 – 25.73 ms** |
| **Half-Edge Manifold & Watertight Validator** | **0.44 ms** (`open=0`, `non_manifold=0`, `euler=2`) |
| **SAH BVH Build (385 nodes) & 500k Ray Trace** | **0.43 ms** build / **5.18 – 7.99 MRays/s** (`500,000/500,000` hits) |
| **640×480 8-SPP DoF Path Trace + A-Trous Denoiser** | **1,144.6 – 1,222.8 ms** |
| **Cinema VFX v4 HD Still (`1280×720`, DoF + Volumetrics + SSS + Cloth + IK)** | **29.2 s** (`57.3 MB` peak RSS) |
| **Cinema 60-Frame H.264 MP4 + AAC Audio (`640×360`, 30 fps, CRF 17)** | **96.1 s** (**399,674 bytes**, `yuv420p` + `aac`) |

Reproduce `--benchmark` anytime via `./axm-blender-cli --benchmark` or rebuild with `npm run build:native`.

---

## v4.0 Capabilities

1. **Deterministic CPU Physics, Voronoi Shatter, Cloth & VFX (`native/physics.hpp`)**:
   - **Rigid-Body Dynamics:** Gravity, linear/angular inertia, restitution, friction, static (`mass = 0`) vs dynamic (`mass > 0`) sphere/OBB/ground-plane impulse resolution with zero sinking or jitter, automatically baking trajectories into keyframes and emitting `--events-json` impact timestamps.
   - **Watertight Voronoi Fracture (`fracture(pieces, seed)` & `shatter_on_impact`):** Clips meshes cleanly with ear-clipped cap faces so every shard stays manifold and watertight.
   - **PBD Cloth & Particle VFX:** Spring-grid cloth solver (`pin_mode`, turbulence wind) and deterministic emissive particle emitters (`SparkFountain`, exhaust, fire, dust).
2. **Hollywood Cinematography Path Tracer (`native/pathtracer.hpp`, `native/scene_renderer.hpp`, `native/textures.hpp`)**:
   - Thin-lens Depth of Field (`aperture`, `focus_distance`), lock-free OpenMP motion-blur shutter slicing (`shutter_open`..`shutter_close`), ray-marched volumetric fog & Henyey-Greenstein god-rays (`anisotropy`), subsurface scattering (`subsurface`, `subsurface_color`), and real PNG/JPG/BMP/TGA/HDR textures via `stb_image.h` (`albedo_map`, `normal_map`, `roughness_map`, `hdri_env_map`) with `auto_uv`.
3. **Zero-Dependency 3D Importers & 2-Bone IK (`native/importers.hpp`, `native/anim.hpp`)**:
   - Native `.obj`, binary/ASCII `.stl`, and `.glb` importers usable directly in CLI or via `import("path")` in Pipe DSL and `.axmscene` JSON.
   - Analytical 2-bone IK solver (`ik_chains` with pole vector) plus `ffmpeg` (`libx264 -crf 17 -pix_fmt yuv420p`) MP4 export with optional `--audio <wav|mp3>` (`-c:a aac`) muxing.
4. **Interactive Three.js Web Studio & 12-Tool MCP Server (`src/`, `mcp/axm_mcp.ts`)**:
   - Interactive raycast sculpting brushes (`Clay`, `Smooth`, `Grab`, `Inflate`, `Flatten`) with seam-safe adjacency, Undo/Redo stack (`Ctrl+Z`/`Ctrl+Y`), SSS/DoF/Volumetric Fog inspector, 1-click native CPU path trace (`F12`), physics bake + clickable impact timeline, and live `GLTFLoader` animation playback.
   - 12 verified MCP tools backed by `./axm-blender-cli` (`shell: false`, workspace path confinement inside `outputs/`, `scenes/`, and `assets/`).

---

## Quickstart

```bash
# Build the native C++20 engine binary
npm run build:native

# Run real measured v4.0 benchmarks
./axm-blender-cli --benchmark

# Simulate physics, shatter, PBD cloth & 2-bone IK + render 1280x720 cinema PNG & impact events
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics \
  --events-json outputs/cinema_events.json \
  --time 1.28 \
  --render outputs/cinema_v4.png \
  --width 1280 --height 720 --samples 12 --bounces 4

# Render 60-frame 30fps H.264 CRF-17 MP4 with optional AAC audio muxing
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics \
  --render-video outputs/cinema_v4.mp4 \
  --width 640 --height 360 --frames 60 --fps 30 --samples 4 --bounces 3

# Import any external GLB/OBJ/STL into Pipe DSL, fracture/cut, validate & export
./axm-blender-cli \
  --pipe "import(\"outputs/part.glb\") |> fracture(6, 42)" \
  --topology --export-glb outputs/shattered.glb

# Start the web studio & 12-tool MCP server
npm install
npm run dev
```

## License
Distributed under the Apache 2.0 License. See `LICENSE` for more information.
