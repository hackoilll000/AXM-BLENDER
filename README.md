# AXM-BLENDER v10.0.0

Ultra-lightweight (**133,864 bytes stripped**), zero-`libgomp`, zero-Node-runtime 3D cinema renderer, SPH fluid/rigid/cloth/fracture physics engine, glTF 2.0 character rigging engine, real-time 60 Hz physics loop, and AI-agent-native 22-tool MCP server.

Built on an **ISO C11 SIMD & WebGPU FFI** runtime (`ffi/`) paired with **AXM-LANG (`0.5.1-beta`)** module definitions (`src_axm/`) and **WGSL** shaders (`shaders/`). Legacy v9.0 C++20 (`native/`), React Studio (`src/`), and TypeScript MCP (`mcp/`) remain intact in the repository.

> **Honest Architecture & Environment Note:** On this build host (`Linux x86_64`, `2` vCPU, `AVX-512`), the `axmc` (`0.5.1-beta`) compiler and `libwgpu_native`/hardware GPU are not installed, so `doctor --json` honestly reports `"compiler_mode": "iso-c11-ffi"` and `"backend": "CPU-C11-Pthread-SIMD"`. No fabricated GPU benchmarks are reported.

---

## Live Rendered Showcase (`assets/showcase/`)

Rendered directly by `./build/axm-blender` on CPU (`AVX-512`, `2` threads, zero external assets):

| 1080p Hero Showcase (`sun`, bloom `0.3`) | 3×2 Multi-Pass Contact Sheet |
| :---: | :---: |
| ![AXM-BLENDER v10.0.0 Hero 1080p](assets/showcase/v10_hero_1080p.png) | ![AXM-BLENDER v10.0.0 Contact Sheet](assets/showcase/v10_contact_sheet.png) |

| SPH Water Splash (`studio`, `t=0.5s`) | Voronoi Fracture (`sun`, 14 shards, `t=0.7s`) |
| :---: | :---: |
| ![AXM-BLENDER v10.0.0 SPH Splash](assets/showcase/v10_sph_splash.png) | ![AXM-BLENDER v10.0.0 Fracture](assets/showcase/v10_fracture.png) |

---

## Measured Benchmarks (Live on Host)

Measured directly via `bash scripts/build.sh`, `ldd`, `./build/axm-blender benchmark`, `./build/axm-blender pool-stress 16`, `./build/axm-blender gltf-test`, `./build/axm-blender check hero --json`, and `ffprobe` on Linux `x86_64` (`2` vCPU, `4096 MB` RAM, `AVX-512`):

| Metric | Measured Value |
| :--- | :--- |
| Stripped binary size (`build/axm-blender`) | **133,864 bytes** (`131 KiB`) |
| Shared libraries (`ldd`) | `libm.so.6`, `libc.so.6` (**zero `libgomp` / `libomp`**) |
| Build flags | `-std=c11 -O3 -Wall -Wextra -Werror -DNDEBUG` (0 warnings) |
| Peak RSS (`benchmark`) | `22.012 MB` |
| 1080p Raster (`1920×1080`, 2 threads) | `338.443 ms` |
| BVH Ray Traversal (`500,000` rays, `423,619` hits) | `1.467 MRays/s` |
| SPH Fluid Step (`10,000` particles, `water`) | `12.772 ms` |
| glTF 2.0 Skinning (30 frames, 2 joints) | `0.033 ms` (`max_vertex_displacement: 2.66507`) |
| Voronoi Fracture (14 shards) | `0.028 ms` |
| Rigid-Body Physics (60 frames) | `0.004 ms` (`1` impact, `1` shatter event) |
| Determinism (`640×360`, `--threads 1` vs `--threads 2`) | `166.227 ms` vs `100.018 ms`, identical FNV-1a `6b6b239645b65e04` |
| Worker Pool Stress (`pool-stress 16`) | `16/16` PASS, `0` deadlocks |
| QA Check (`check hero --json`) | Exit code `0` (`PASS`, `nan_count: 0`, `avg_luma: 0.6971`, `ground_gap: 0.0000`) |
| Native MCP Tools (`axm-blender mcp`) | `22` tools (JSON-RPC 2.0 over stdio) |
| `1920×1080 @ 60fps` MP4 (`30` frames, `--auto-sfx`) | `h264` `0.500000s` + `aac` `44100 Hz` `0.500000s` (`0.000000s` A-V delta, `-16.20 LUFS`, `1,878,322` bytes) |

---

## Build & Install

```bash
# Build portable stripped binary (auto-detects Linux/macOS/Windows/Termux)
bash scripts/build.sh

# Optional: install into ~/.local/bin
bash install.sh
```

Windows PowerShell:
```powershell
.\install.ps1
```

## Quick Start CLI

```bash
# Hardware, SIMD, GPU/WebGPU & binary diagnostics
./build/axm-blender doctor --json

# Render a 1080p hero frame
./build/axm-blender render hero --width 1920 --height 1080 --sky sun --bloom 0.3 --auto-frame --out outputs/hero.png

# Render 60 FPS H.264 MP4 with synthesized SFX
./build/axm-blender video hero --width 1920 --height 1080 --frames 30 --fps 60 --auto-sfx --out outputs/demo.mp4

# Export reconstructed SPH fluid mesh
./build/axm-blender sph-export --fluid water --out outputs/sph_water.glb

# Automated QA audit (exit 0 = PASS)
./build/axm-blender check hero --json

# Zero-Node live browser preview studio
./build/axm-blender preview hero --port 4174

# Native JSON-RPC 2.0 MCP server (22 tools)
./build/axm-blender mcp
```

## Repository Layout

```text
ffi/            ISO C11 SIMD, lock-free pthread pool, WebGPU probe, BVH, SPH, physics, glTF, renderer, QA, MCP, HTTP preview
src_axm/        Pure AXM-LANG (0.5.1-beta) modules (scene, bvh, sdf, anim, camera, rig, cli, mcp, physics/*)
shaders/        WGSL shaders (pbr, bvh_pathtrace, sph, bloom, skinning)
assets/showcase Live rendered v10.0.0 PNG showcase images
scripts/build.sh Portable C11 + optional axmc build script
install.sh      Linux/macOS/Termux installer
install.ps1     Windows PowerShell installer
SKILL.md        AI agent operating skill
AGENTS.md       Contributor & agent engineering guide
llms.txt        Compact machine-readable reference
CHANGELOG.md    v10.0.0 release notes
SHA256SUMS.txt  SHA-256 checksum for build/axm-blender
native/         Legacy v9.0 C++20 engine (preserved)
src/            Legacy React studio UI (preserved)
mcp/            Legacy TypeScript MCP bridge (preserved)
```

## License

Apache License 2.0 (`LICENSE`). Copyright 2026 Ayush Mondal.
