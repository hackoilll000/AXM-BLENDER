# AXM-BLENDER v9.0.0 Agentic Vision & MCP Specification (`docs/AXM_BLENDER_AI_SPEC.md`)

AXM-BLENDER v9.0.0 provides a headless zero-GPU C++20 + OpenMP native CLI (`./axm-blender-cli` or `build/axm-blender-cli`) and a 23-tool persistent live session Express MCP API (`mcp/axm_mcp.ts`) featuring AI "Eyes" (`--pass beauty|annotated|object_id|depth|normal|wireframe`), spatial scene critic (`--inspect-scene`), screen raycasting (`--raycast`), SSE live sync (`/api/live/events`), Undo/Redo history stack, TrueType SFNT 3D hole triangulation, high-contrast wireframe mode, toggleable floor grid (`--no-grid`), raster glass transparency, and procedural PBR materials.

## Headless CLI Commands

```bash
# Check version
./axm-blender-cli --version

# Single-object Pipe DSL (TrueType 3D text with bevel) + topology + GLB/KINETA export
./axm-blender-cli \
  --pipe 'text("AXM 9", 4.0, 0.8) |> bevel(0.15, 2, edges(all))' \
  --ground --topology \
  --export-glb outputs/axm_text.glb \
  --export-kineta outputs/axm_text.kineta.json

# Multi-pass AI vision render (beauty | annotated | object_id | depth | normal | wireframe)
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --engine raster --pass annotated \
  --width 960 --height 540 --samples 1 \
  --render outputs/annotated.png

# Spatial inspection & raycast
./axm-blender-cli --scene scenes/cinema_vfx_v4.axmscene --inspect-scene
./axm-blender-cli --scene scenes/cinema_vfx_v4.axmscene --raycast 0.5,0.5

# Unified scene export (GLB, STL, OBJ+MTL, KINETA) + hybrid 2x upscaled render with Nishita sun sky
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics \
  --engine hybrid --upscale --sky sun --sun-dir 0.5,-1.0,0.3 --cinema-bars \
  --export-glb outputs/scene.glb \
  --export-stl outputs/scene.stl \
  --export-obj outputs/scene.obj \
  --export-kineta outputs/scene.kineta.json \
  --render outputs/cinema_hd.png

# Render 2D+3D studio thumbnail (youtube | shorts | square | hd | movie)
./axm-blender-cli --pipe "box(20,12,20) |> bevel(1.5,2)" --thumbnail outputs/thumb.png --preset youtube --title "AXM V9"
```

## Pipe DSL Quick Reference (`--pipe`)
- **Primitives, Text & Importers:** `box(w,h,d)`, `cube(w,h,d)`, `cylinder(r,h,segs)`, `sphere(r,segs,rings)`, `cone(r1,r2,h,segs)`, `torus(R,r,maj,min)`, `extrude([[x,z],...], height)`, `revolve([[r,y],...], segs, angle_deg)`, `sweep(radius, [[x,y,z],...], segs)`, `text("str", depth, bevel)` (TrueType SFNT), `extrude_svg(path, depth)`, `import("relative/path.glb|obj|stl")`
- **Operators (`|>`):** `bevel(r,segs,edges)`, `chamfer(r,segs,edges)`, `shell(thickness,face)`, `hollow(thickness,face)`, `subdivide(levels)`, `mirror(x|y|z)`, `fracture(pieces, seed)`, `cut(...)`, `union(...)`, `intersect(...)`, `sdf_smooth_union(mesh, k, res)`, `sdf_smooth_sub(mesh, k, res)`, `displace_noise(amp, freq, seed)`, `move(x,y,z)`, `rotate(rx,ry,rz)`, `scale(sx,sy,sz)`, `array_linear(n,dx,dy,dz)`, `array_radial(n,axis)`, `ground()`, `auto_uv("box"|"cylindrical")`, `subsurface(amount, r, g, b)`, `material(r,g,b,metal,rough,coat,trans,ior,triplanar)`

## `.axmscene` JSON Schema
- Top-level: `name`, `fps`, `duration`, `floor_y`, `show_floor`, `show_grid`, `floor_color`, `hdri_env_map`, `sky_mode` (`"studio"|"sun"|"night"`), `sun_dir`, `turbidity`, `physics` (`enabled`, `gravity`, `substeps`), `fog`, `fluid_emitter`, `camera`, `lights`, `objects`, `instances`, `particle_emitters`, `ik_chains`.
- Objects: `name`, `parent`, `dsl` or `import`, `pos`, `rot`, `scale`, `instance_of`, `transforms`, `grid`, `skeleton`, `material` (with `"triplanar": true`), `fracture`, `rigid_body`, `cloth_sim`, `anim`.

## MCP HTTP Endpoints (`mcp/axm_mcp.ts`)
- `GET /api/mcp/tools` — lists all 23 v9.0.0 tools (`axm_build_model`, `axm_pipe_model`, `axm_check_topology`, `axm_import_model`, `axm_export_model`, `axm_render_preview`, `axm_render_scene`, `axm_render_thumbnail`, `axm_render_video`, `axm_render_cinema_video`, `axm_simulate_physics`, `axm_run_script`, `axm_session_get_state`, `axm_look`, `axm_raycast`, `axm_upsert_object`, `axm_delete_object`, `axm_transform_object`, `axm_set_material`, `axm_set_camera`, `axm_set_lighting`, `axm_undo`, `axm_redo`).
- `POST /api/mcp/tool` — JSON body `{ "tool": "<name>", "arguments": { ... } }`.
- `GET /api/live/events` & `POST /api/live/sync` — Server-Sent Events live sync between Studio UI and AI agents.
- `GET /api/outputs/:filename` — serves generated outputs safely confined to `outputs/`.
- `GET /api/scenes` & `GET /api/scenes/:filename` — lists/reads built-in `.axmscene` files safely confined to `scenes/`.
