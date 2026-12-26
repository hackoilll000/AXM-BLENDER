# AXM-BLENDER v3.0 AI Agent & MCP Specification (`docs/AXM_BLENDER_AI_SPEC.md`)

AXM-BLENDER v3.0 provides a headless zero-GPU native CLI (`./axm-blender-cli`) and 9-tool Express MCP API (`mcp/axm_mcp.ts`) for parametric CAD modeling, multi-object `.axmscene` composition, procedural PBR path tracing, keyframe animation, collision checking, and verified GLB/STL/OBJ/KINETA export.

## Headless CLI Commands

```bash
# Single-object Pipe DSL + topology check + 2x2 preview sheet
./axm-blender-cli \
  --pipe "revolve([[0,0],[6,0],[4,4],[5,9],[0,10]], 32, 360)" \
  --ground --topology \
  --preview-grid outputs/preview.png \
  --export-glb outputs/lathe.glb

# Multi-object hierarchical PBR scene render + collision audit + animated GLB
./axm-blender-cli \
  --scene scenes/turbine_studio.axmscene \
  --check-collisions \
  --export-glb outputs/scene.glb \
  --render outputs/scene_hd.png \
  --width 1280 --height 720 --samples 16 --bounces 4

# Render specific timestamp or full H.264 yuv420p MP4 sequence
./axm-blender-cli --scene scenes/turbine_studio.axmscene --time 1.0 --render outputs/mid.png
./axm-blender-cli --scene scenes/turbine_studio.axmscene --render-video outputs/anim.mp4 --frames 48 --fps 24 --samples 4

# Render 2D+3D studio thumbnail (youtube | shorts | square | hd)
./axm-blender-cli --pipe "box(20,12,20) |> bevel(1.5,2)" --thumbnail outputs/thumb.png --preset youtube --title "TURBINE V3"
```

## Pipe DSL Quick Reference (`--pipe`)
- **Primitives:** `box(w,h,d)`, `cube(w,h,d)`, `cylinder(r,h,segs)`, `sphere(r,segs,rings)`, `cone(r1,r2,h,segs)`, `torus(R,r,maj,min)`, `extrude([[x,z],...], height)`, `revolve([[r,y],...], segs, angle_deg)`, `sweep(radius, [[x,y,z],...], segs)`
- **Operators (`|>`):** `bevel(r,segs,edges)`, `chamfer(r,segs,edges)`, `shell(thickness,face)`, `hollow(thickness,face)`, `subdivide(levels)`, `mirror(x|y|z)`, `cut(...)`, `union(...)`, `intersect(...)`, `move(x,y,z)`, `rotate(rx,ry,rz)`, `scale(sx,sy,sz)`, `array_linear(n,dx,dy,dz)`, `array_radial(n,axis)`, `ground()`, `material(r,g,b,metal,rough,coat,trans,ior)`

## `.axmscene` JSON Schema
- Top-level: `name`, `fps`, `duration`, `floor_y`, `show_floor`, `floor_color`, `fog` (`enabled`, `density`, `color`), `camera` (`eye`, `target`, `up`, `fov`, `anim`), `lights`, `objects`.
- Lights: `type` in `area_rect | point | spot | sun | studio_hdri`, `pos`, `dir`, `color`, `intensity`, `width`, `height`, `radius`, `spot_angle`.
- Objects: `name`, optional `parent`, `dsl` (Pipe DSL), `pos`, `rot`, `scale`, `material` (`albedo`, `metallic`, `roughness`, `ior`, `transmission`, `emission`, `emission_strength`, `clearcoat`, `texture`: `wood | brushed_metal | carbon_fiber | marble | concrete | checker | noise_bump`, `texture_scale`, `bump_strength`), optional `anim` (`pos`, `rot`, `scale`, `emission` tracks with `t`, `v`, `ease` in `linear | ease_in_out | cubic_bezier | spring`).

## MCP HTTP Endpoints (`mcp/axm_mcp.ts`)
- `GET /api/mcp/tools` — lists all 9 tools (`axm_build_model`, `axm_pipe_model`, `axm_check_topology`, `axm_render_preview`, `axm_render_thumbnail`, `axm_export_model`, `axm_render_video`, `axm_render_scene`, `axm_render_animated_scene`).
- `POST /api/mcp/tool` — JSON body `{ "tool": "<name>", "arguments": { ... } }`.
- `GET /api/outputs/:filename` — serves generated files safely confined to `outputs/`.
