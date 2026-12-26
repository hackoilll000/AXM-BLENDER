# AXM-BLENDER AI Agent Specification (`docs/AXM_BLENDER_AI_SPEC.md`)

AXM-BLENDER supports headless execution for automated AI-driven 3D scene generation, rendering audit via contact sheets, and KINETA motion graphics export.

## Headless CLI Commands
```bash
# Render high-resolution PBR path-traced image
axm-blender --headless --open scene.axmb --render out.png --width 1920 --height 1080 --samples 128

# Render animated MP4 sequence from script
axm-blender --headless --script build_scene.axm --render-anim out.mp4 --fps 60

# Generate 3x3 contact sheet grid for visual AI scene audit
axm-blender --headless --open scene.axmb --contact-sheet review.png

# Export scene to KINETA v1.0 motion graphics format
axm-blender --headless --open scene.axmb --export-kineta scene.kineta.json
```

## AXM-LANG v4.1 Syntax Rules
- Use `let` / `let mut`, `fn name(...) -> ret`, `struct`, `for i in 0..n`, `while`, `match`, `io.print("...")`.
- No generics (`fn f<T>`), no `println!`, no `+` string concatenation.
- Use `@fast` + `require` contracts on hot geometry and rendering loops.
- Manage heap buffers via `alloc_f32`, `alloc_i32`, `alloc_u8` and `defer free_buf(...)`.
