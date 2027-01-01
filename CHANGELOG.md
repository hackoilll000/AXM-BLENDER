# Changelog

## v10.0.0 — Pure AXM-LANG + ISO C11 SIMD & WebGPU FFI Edition
- **Zero `libgomp` / zero Node runtime**: Replaced OpenMP with a lock-free persistent C11 `pthread` worker pool (`sleeping_count` + `memory_order_seq_cst`), verified `16/16` stress passes with `0` deadlocks.
- **Ultra-lightweight binary**: `build/axm-blender` compiles under `-std=c11 -O3 -Wall -Wextra -Werror -DNDEBUG` to **133,864 bytes (~131 KiB)** stripped on Linux `x86_64`, linking only `libm.so.6` and `libc.so.6`.
- **4-tier runtime SIMD dispatch**: `AVX-512` → `AVX2+FMA+F16C` → `ARM64-NEON` → `C11-Scalar` (detected `AVX-512` on build host).
- **WebGPU/WGSL backend layer**: Added `ffi/wgpu_backend.{h,c}` (`dlopen` probe + clean software-Vulkan skip) and 5 WGSL shaders (`pbr.wgsl`, `bvh_pathtrace.wgsl`, `sph.wgsl`, `bloom.wgsl`, `skinning.wgsl`).
- **Physics suite**: Added spatial-hash SPH fluid solver (`water`, `lava`, `honey`, `mercury`) with `.glb`/`.obj` surface export, Voronoi shard fracture (14 shards in `0.028 ms`), rigid-body impulse solver with shatter events, and Verlet cloth simulation.
- **glTF 2.0 character rigging**: Zero-dependency `.glb` parser with skeletal skinning, `STEP`/`LINEAR`/`CUBICSPLINE` interpolation, morph targets, and 30-frame self-test (`max_vertex_displacement: 2.66507`, `0.033 ms`).
- **AI-Agent Director Plane**: Added `SKILL.md`, `AGENTS.md`, `axm-blender check <scene> --json` (exit codes `0/1/2/4`), and native stdio JSON-RPC 2.0 MCP server (`axm-blender mcp`, **22 tools**).
- **Real-time & Preview**: Added `axm-blender play` (fixed 60 Hz physics loop) and `axm-blender preview` (zero-Node HTTP/1.1 preview studio).
- **Post-processing & CLI**: Wired `--bloom`, `--chromatic`, `--temp`, `--preset` alias, and `pool-stress` iteration arg.
- **Portable build & CI**: Upgraded `scripts/build.sh`, added `install.sh`, `install.ps1`, and `.github/workflows/ci-release.yml`.
- **Showcase assets**: Rendered live PNGs in `assets/showcase/` (`v10_hero_1080p.png`, `v10_sph_splash.png`, `v10_fracture.png`, `v10_contact_sheet.png`) and verified `1920×1080 @ 60fps` MP4 with `--auto-sfx` (`ffprobe` exact `0.500000s` video & audio, `0.000000s` A-V delta).
- **Note**: Legacy `native/` C++20 engine, `src/` web studio, and `mcp/axm_mcp.ts` remain preserved intact.
