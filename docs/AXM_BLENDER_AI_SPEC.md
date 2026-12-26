# AXM-BLENDER v4.0 AI Agent & MCP Specification (`docs/AXM_BLENDER_AI_SPEC.md`)

AXM-BLENDER v4.0 provides a headless zero-GPU native CLI (`./axm-blender-cli`) and 12-tool Express MCP API (`mcp/axm_mcp.ts`) for parametric CAD modeling, deterministic rigid-body/cloth/particle physics, watertight Voronoi fracture, 2-bone IK rigging, cinema PBR/DoF/volumetric path tracing, 3D importing, and verified GLB/STL/OBJ/KINETA/MP4 export.

## Headless CLI Commands

```bash
# Single-object Pipe DSL + Voronoi fracture + topology check + GLB export
./axm-blender-cli \
  --pipe "box(16,12,16) |> bevel(1.0,2,edges(all)) |> fracture(6,42)" \
  --ground --topology \
  --export-glb outputs/shattered.glb

# Import OBJ/STL/GLB, apply CSG or transform, validate watertight topology
./axm-blender-cli \
  --pipe "import(\"outputs/shattered.glb\") |> scale(1.2,1.2,1.2)" \
  --topology --export-stl outputs/scaled.stl

# Full v4.0 physics + shatter + cloth + IK + cinema render + impact events JSON
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics \
  --events-json outputs/events.json \
  --time 1.28 \
  --aperture 0.55 --focus-dist 92.0 --shutter 0.02 \
  --render outputs/cinema_hd.png \
  --width 1280 --height 720 --samples 12 --bounces 4

# Cinema MP4 with CRF-17 H.264 & optional AAC audio track
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics \
  --render-video outputs/cinema.mp4 \
  --audio assets/score.wav \
  --width 640 --height 360 --frames 60 --fps 30 --samples 4

# Render 2D+3D studio thumbnail (youtube | shorts | square | hd)
./axm-blender-cli --pipe "box(20,12,20) |> bevel(1.5,2)" --thumbnail outputs/thumb.png --preset youtube --title "AXM V4"
```

## Pipe DSL Quick Reference (`--pipe`)
- **Primitives & Importers:** `box(w,h,d)`, `cube(w,h,d)`, `cylinder(r,h,segs)`, `sphere(r,segs,rings)`, `cone(r1,r2,h,segs)`, `torus(R,r,maj,min)`, `extrude([[x,z],...], height)`, `revolve([[r,y],...], segs, angle_deg)`, `sweep(radius, [[x,y,z],...], segs)`, `import("relative/path.glb|obj|stl")`
- **Operators (`|>`):** `bevel(r,segs,edges)`, `chamfer(r,segs,edges)`, `shell(thickness,face)`, `hollow(thickness,face)`, `subdivide(levels)`, `mirror(x|y|z)`, `fracture(pieces, seed)`, `cut(...)`, `union(...)`, `intersect(...)`, `move(x,y,z)`, `rotate(rx,ry,rz)`, `scale(sx,sy,sz)`, `array_linear(n,dx,dy,dz)`, `array_radial(n,axis)`, `ground()`, `auto_uv("box"|"cylindrical")`, `subsurface(amount, r, g, b)`, `material(r,g,b,metal,rough,coat,trans,ior)`

## `.axmscene` v4.0 JSON Schema
- Top-level: `name`, `fps`, `duration`, `floor_y`, `show_floor`, `floor_color`, `hdri_env_map`, `physics` (`enabled`, `gravity`, `substeps`), `fog` (`enabled`, `density`, `color`, `anisotropy`, `height_falloff`, `scatter_albedo`, `volumetric_steps`), `camera` (`eye`, `target`, `up`, `fov`, `aperture`, `focus_distance`, `shutter_open`, `shutter_close`, `anim`), `lights`, `objects`, `particle_emitters`, `ik_chains`.
- Objects: `name`, `parent`, `dsl` or `import`, `pos`, `rot`, `scale`, `material` (`albedo`, `metallic`, `roughness`, `ior`, `transmission`, `emission`, `emission_strength`, `clearcoat`, `subsurface`, `subsurface_color`, `albedo_map`, `normal_map`, `roughness_map`, `texture`), `fracture` (`pieces`, `seed`), `rigid_body` (`enabled`, `mass`, `restitution`, `friction`, `collider`, `velocity`, `shatter_on_impact`, `impact_shatter_speed`), `cloth_sim` (`enabled`, `cols`, `rows`, `width`, `height`, `pin_mode`, `wind`, `wind_turbulence`), `anim`.

## MCP HTTP Endpoints (`mcp/axm_mcp.ts`)
- `GET /api/mcp/tools` — lists all 12 v4.0 tools (`axm_build_model`, `axm_pipe_model`, `axm_check_topology`, `axm_render_preview`, `axm_render_thumbnail`, `axm_export_model`, `axm_render_video`, `axm_render_scene`, `axm_render_animated_scene`, `axm_simulate_physics`, `axm_import_model`, `axm_render_cinema_video`).
- `POST /api/mcp/tool` — JSON body `{ "tool": "<name>", "arguments": { ... } }`.
- `GET /api/outputs/:filename` — serves generated outputs safely confined to `outputs/`.
- `GET /api/scenes` & `GET /api/scenes/:filename` — lists/reads built-in `.axmscene` files safely confined to `scenes/`.
