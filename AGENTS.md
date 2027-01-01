# AGENTS.md — AXM-BLENDER v10.0.0 Operating Guide

## Architecture
- `ffi/`: Minimal ISO C11 SIMD & WebGPU FFI core (14 `.c` translation units, zero OpenMP/`libgomp`, zero Node runtime).
- `src_axm/`: Pure AXM-LANG (`0.5.1-beta`) module layer (scene, bvh, sdf, anim, camera, rig, cli, mcp, physics/{sph,rigid,cloth,fracture}).
- `shaders/`: WGSL shader targets (`pbr`, `bvh_pathtrace`, `sph`, `bloom`, `skinning`) targeting Vulkan/Metal/D3D12/GLES3.1/WebGPU.
- `native/`, `src/`, `mcp/`: Legacy v9.0 C++20 engine, web studio, and TypeScript MCP bridge preserved intact.

## Build & Verify
```bash
bash scripts/build.sh
./build/axm-blender doctor --json
./build/axm-blender pool-stress 16
./build/axm-blender gltf-test
./build/axm-blender check hero --json
./build/axm-blender benchmark
```

## Rules for Agents
1. Never introduce `-fopenmp` / `libgomp` into `build/axm-blender`.
2. Keep `build/axm-blender` compiled cleanly under `-std=c11 -O3 -Wall -Wextra -Werror -DNDEBUG` and `<= 1.5 MiB` stripped (currently `133,864` bytes).
3. Only report live-measured metrics from the compiled binary; never invent GPU benchmarks when `gpu_available` is `false`.
4. Use `check <scene> --json` before delivering rendered outputs and verify `nan_count == 0` and `exit_code == 0`.
