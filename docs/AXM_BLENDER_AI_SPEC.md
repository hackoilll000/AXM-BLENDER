# AXM-BLENDER v7.0 AI Agent & MCP Specification (`docs/AXM_BLENDER_AI_SPEC.md`)

AXM-BLENDER v7.0 provides a headless zero-GPU native CLI (`./axm-blender-cli`) and 13-tool Express MCP API (`mcp/axm_mcp.ts`) for parametric CAD modeling, TrueType SFNT 3D text/SVG extrusion, SDF smooth booleans, skeletal LBS & 2-bone IK rigging, deterministic rigid-body/cloth/3D-voxel-fluid physics, Nishita physical sky (`--sky studio|sun|night`), triplanar PBR mapping, `hybrid`/`raster`/`pathtrace` rendering, 2× CAS upscaling, ACES + Dual-Kawase bloom compositing, procedural 44.1 kHz WAV `--auto-sfx`, motion-vector `--frame-gen`, and verified GLB/STL/OBJ/KINETA/MP4 export.

## Headless CLI Commands

```bash
# Single-object Pipe DSL (TrueType 3D text with bevel) + GLB export
./axm-blender-cli \
  --pipe "text(\"AXM 7.0\", 4.0, 0.8) |> bevel(0.15, 2, edges(all))" \
  --ground --topology \
  --export-glb outputs/axm_text.glb

# Execute procedural AXM-LANG (.axm) script + topology + GLB/render
./axm-blender-cli \
  --axm-script axm-blender/modeling/sample.axm \
  --topology --export-glb outputs/script.glb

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

# 1080p60 Movie Preset MP4 with auto-sfx audio, frame-gen 2 interpolation & shadow cache
./axm-blender-cli \
  --scene scenes/cinema_vfx_v4.axmscene \
  --simulate-physics --auto-sfx \
  --preset movie --engine raster --upscale --frame-gen 2 --cinema-bars \
  --frames 180 --fps 60 --render-video outputs/cinema.mp4

# Render 2D+3D studio thumbnail (youtube | shorts | square | hd | movie)
./axm-blender-cli --pipe "box(20,12,20) |> bevel(1.5,2)" --thumbnail outputs/thumb.png --preset youtube --title "AXM V7"
```

## Pipe DSL Quick Reference (`--pipe`)
- **Primitives, Text & Importers:** `box(w,h,d)`, `cube(w,h,d)`, `cylinder(r,h,segs)`, `sphere(r,segs,rings)`, `cone(r1,r2,h,segs)`, `torus(R,r,maj,min)`, `extrude([[x,z],...], height)`, `revolve([[r,y],...], segs, angle_deg)`, `sweep(radius, [[x,y,z],...], segs)`, `text("str", depth, bevel)` (TrueType SFNT), `extrude_svg(path, depth)`, `import("relative/path.glb|obj|stl")`
- **Operators (`|>`):** `bevel(r,segs,edges)`, `chamfer(r,segs,edges)`, `shell(thickness,face)`, `hollow(thickness,face)`, `subdivide(levels)`, `mirror(x|y|z)`, `fracture(pieces, seed)`, `cut(...)`, `union(...)`, `intersect(...)`, `sdf_smooth_union(mesh, k, res)`, `sdf_smooth_sub(mesh, k, res)`, `displace_noise(amp, freq, seed)`, `move(x,y,z)`, `rotate(rx,ry,rz)`, `scale(sx,sy,sz)`, `array_linear(n,dx,dy,dz)`, `array_radial(n,axis)`, `ground()`, `auto_uv("box"|"cylindrical")`, `subsurface(amount, r, g, b)`, `material(r,g,b,metal,rough,coat,trans,ior,triplanar)`

## `.axmscene` v7.0 JSON Schema
- Top-level: `name`, `fps`, `duration`, `floor_y`, `show_floor`, `floor_color`, `hdri_env_map`, `sky_mode` (`"studio"|"sun"|"night"`), `sun_dir`, `turbidity`, `physics` (`enabled`, `gravity`, `substeps`), `fog`, `fluid_emitter`, `camera`, `lights`, `objects`, `instances`, `particle_emitters`, `ik_chains`.
- Objects: `name`, `parent`, `dsl` or `import`, `pos`, `rot`, `scale`, `instance_of`, `transforms`, `grid`, `skeleton`, `material` (with `"triplanar": true`), `fracture`, `rigid_body`, `cloth_sim`, `anim`.

## MCP HTTP Endpoints (`mcp/axm_mcp.ts`)
- `GET /api/mcp/tools` — lists all 13 v7.0 tools (`axm_build_model`, `axm_pipe_model`, `axm_check_topology`, `axm_render_preview`, `axm_render_thumbnail`, `axm_export_model`, `axm_render_video`, `axm_render_scene`, `axm_render_animated_scene`, `axm_simulate_physics`, `axm_import_model`, `axm_render_cinema_video`, `axm_run_script`).
- `POST /api/mcp/tool` — JSON body `{ "tool": "<name>", "arguments": { ... } }` supporting `engine` (`hybrid|raster|pathtrace`), `preset` (`youtube|shorts|square|hd|movie`), `upscale`, `frame_gen`, `auto_sfx`, `sky`, `sun_dir`, `cinema_bars`, `bloom`, and scene exports (`stl_output`, `obj_output`, `kineta_output`).
- `GET /api/outputs/:filename` — serves generated outputs safely confined to `outputs/`.
- `GET /api/scenes` & `GET /api/scenes/:filename` — lists/reads built-in `.axmscene` files safely confined to `scenes/`.
