---
name: axm-blender
description: Drive AXM-BLENDER v10.0.0 — ultra-lightweight (133 KB stripped) ISO C11 + AXM-LANG 3D cinema renderer, SPH fluid/rigid/cloth/fracture physics engine, glTF 2.0 character rigger, and native 22-tool MCP server.
---

# AXM-BLENDER v10.0.0 Agent Skill

## Quick CLI Commands
- Diagnostics: `./build/axm-blender doctor --json`
- Benchmark: `./build/axm-blender benchmark`
- QA Audit (exit codes `0`=PASS, `1`/`2`/`4`=fail/warn): `./build/axm-blender check <hero|sph|fracture|cloth> --json`
- Render PNG: `./build/axm-blender render hero --width 1920 --height 1080 --sky sun --bloom 0.3 --auto-frame --out out.png`
- Render MP4 (60 FPS + auto SFX): `./build/axm-blender video hero --width 1920 --height 1080 --frames 30 --fps 60 --auto-sfx --out out.mp4`
- Contact sheet (3×2): `./build/axm-blender contact-sheet --out sheet.png`
- SPH surface export: `./build/axm-blender sph-export --fluid water|lava|honey|mercury --out fluid.glb`
- glTF 2.0 skinning self-test: `./build/axm-blender gltf-test`
- Worker pool stress test: `./build/axm-blender pool-stress 16`
- Fixed 60 Hz physics loop: `./build/axm-blender play --frames 60`
- Zero-Node browser preview: `./build/axm-blender preview hero --port 4174`
- Native MCP server (stdio JSON-RPC 2.0, 22 tools): `./build/axm-blender mcp`

## Render Flags
`--engine raster|hybrid|pathtrace`, `--pass beauty|wireframe|depth|albedo|normal|object_id|annotated`, `--sky sun|studio|night`, `--upscale`, `--frame-gen 1|2|3`, `--bloom F`, `--chromatic F`, `--temp F`, `--auto-frame`, `--auto-sfx`, `--threads N`, `--time S`, `--fluid water|lava|honey|mercury`.

## Determinism Guarantee
Row-parallel rendering via the lock-free persistent C11 `pthread` pool (`sleeping_count` + `memory_order_seq_cst`) produces bit-identical FNV-1a frame hashes across thread counts (`--threads 1` vs `--threads 2`: `6b6b239645b65e04` at `640×360`).
