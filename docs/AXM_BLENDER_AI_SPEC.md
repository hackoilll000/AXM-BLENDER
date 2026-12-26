# AXM-BLENDER v6.0 AI Agent & MCP Specification (`docs/AXM_BLENDER_AI_SPEC.md`)

AXM-BLENDER v6.0 provides a headless zero-GPU native CLI (`./axm-blender-cli`) and 13-tool Express MCP API (`mcp/axm_mcp.ts`) for parametric CAD modeling, 3D text/SVG extrusion, SDF smooth booleans, skeletal LBS & 2-bone IK rigging, deterministic rigid-body/cloth/3D-voxel-fluid physics, `hybrid`/`raster`/`pathtrace` rendering, 2× CAS upscaling, ACES compositing, AXM-LANG `.axm` scripting (`--axm-script`), and verified GLB/STL/OBJ/KINETA/MP4 export.

## Headless CLI Commands

```bash
# Single-object Pipe DSL (text / SDF smooth union / Voronoi fracture) + GLB export
./axm-blender-cli \
  --pipe "text(\"AXM 6.0\", 2.5, 0.25)" \
  --ground --topology \
  --export-glb outputs/axm_text.glb

# Execute procedural AXM-LANG (.axm) script + topology + GLB/render
./axm-blender-cli \
  --axm-script axm-blender/modeling/sample.axm \
  --topology --export-glb outputs/script.glb

# Unified scene export (GLB, STL, OBJ+MTL, KINETA) + hybrid 2x upscaled render
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics \
  --engine hybrid --upscale --cinema-bars \
  --export-glb outputs/scene.glb \
  --export-stl outputs/scene.stl \
  --export-obj outputs/scene.obj \
  --export-kineta outputs/scene.kineta.json \
  --render outputs/cinema_hd.png

# 1080p60 Movie Preset MP4 (--preset movie sets 1920x1080 @ 60fps Hybrid by default)
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics \
  --preset movie --engine hybrid --upscale --cinema-bars \
  --frames 60 --render-video outputs/cinema.mp4

# Render 2D+3D studio thumbnail (youtube | shorts | square | hd | movie)
./axm-blender-cli --pipe "box(20,12,20) |> bevel(1.5,2)" --thumbnail outputs/thumb.png --preset youtube --title "AXM V6"
```

## Pipe DSL Quick Reference (`--pipe`)
- **Primitives, Text & Importers:** `box(w,h,d)`, `cube(w,h,d)`, `cylinder(r,h,segs)`, `sphere(r,segs,rings)`, `cone(r1,r2,h,segs)`, `torus(R,r,maj,min)`, `extrude([[x,z],...], height)`, `revolve([[r,y],...], segs, angle_deg)`, `sweep(radius, [[x,y,z],...], segs)`, `text("str", depth, bevel)`, `extrude_svg(path, depth)`, `import("relative/path.glb|obj|stl")`
- **Operators (`|>`):** `bevel(r,segs,edges)`, `chamfer(r,segs,edges)`, `shell(thickness,face)`, `hollow(thickness,face)`, `subdivide(levels)`, `mirror(x|y|z)`, `fracture(pieces, seed)`, `cut(...)`, `union(...)`, `intersect(...)`, `sdf_smooth_union(mesh, k, res)`, `sdf_smooth_sub(mesh, k, res)`, `displace_noise(amp, freq, seed)`, `move(x,y,z)`, `rotate(rx,ry,rz)`, `scale(sx,sy,sz)`, `array_linear(n,dx,dy,dz)`, `array_radial(n,axis)`, `ground()`, `auto_uv("box"|"cylindrical")`, `subsurface(amount, r, g, b)`, `material(r,g,b,metal,rough,coat,trans,ior)`

## `.axmscene` v6.0 JSON Schema
- Top-level: `name`, `fps`, `duration`, `floor_y`, `show_floor`, `floor_color`, `hdri_env_map`, `physics` (`enabled`, `gravity`, `substeps`), `fog` (`enabled`, `density`, `color`, `anisotropy`, `height_falloff`, `scatter_albedo`, `volumetric_steps`), `fluid_emitter` (`enabled`, `nx`, `ny`, `nz`, `origin`, `bounds_min`, `bounds_max`, `emit_temp`, `density_scale`, `buoyancy`, `vorticity`), `camera`, `lights`, `objects`, `instances` (`name`, `instance_of`, `pos`, `rot`, `scale`, `transforms`, `grid`), `particle_emitters`, `ik_chains`.
- Objects: `name`, `parent`, `dsl` or `import`, `pos`, `rot`, `scale`, `instance_of`, `transforms`, `grid`, `skeleton` (`bones`: `{ name, parent_idx, bind_pos, rot_anim }`, `skin_axis`), `material`, `fracture`, `rigid_body`, `cloth_sim`, `anim`.

## MCP HTTP Endpoints (`mcp/axm_mcp.ts`)
- `GET /api/mcp/tools` — lists all 13 v6.0 tools (`axm_build_model`, `axm_pipe_model`, `axm_check_topology`, `axm_render_preview`, `axm_render_thumbnail`, `axm_export_model`, `axm_render_video`, `axm_render_scene`, `axm_render_animated_scene`, `axm_simulate_physics`, `axm_import_model`, `axm_render_cinema_video`, `axm_run_script`).
- `POST /api/mcp/tool` — JSON body `{ "tool": "<name>", "arguments": { ... } }` supporting `engine` (`hybrid|raster|pathtrace`), `preset` (`youtube|shorts|square|hd|movie`), `upscale`, `cinema_bars`, `bloom`, and scene exports (`stl_output`, `obj_output`, `kineta_output`).
- `GET /api/outputs/:filename` — serves generated outputs safely confined to `outputs/`.
- `GET /api/scenes` & `GET /api/scenes/:filename` — lists/reads built-in `.axmscene` files safely confined to `scenes/`.
