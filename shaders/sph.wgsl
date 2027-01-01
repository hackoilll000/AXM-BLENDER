// AXM-BLENDER v10.0.0 — WGSL Spatial-Hash SPH/PBF Compute Kernel
struct Particle {
    pos: vec4<f32>,
    vel: vec4<f32>,
    density_pressure: vec4<f32>,
};

struct SPHParams {
    h: f32,
    mass: f32,
    rest_density: f32,
    stiffness: f32,
    viscosity: f32,
    dt: f32,
    count: u32,
    pad: u32,
};

@group(0) @binding(0) var<storage, read_write> particles: array<Particle>;
@group(0) @binding(1) var<uniform> params: SPHParams;

@compute @workgroup_size(64, 1, 1)
fn cs_integrate(@builtin(global_invocation_id) gid: vec3<u32>) {
    let i = gid.x;
    if (i >= params.count) { return; }
    var p = particles[i];
    p.vel.y += -9.81 * params.dt;
    p.pos += p.vel * params.dt;
    if (p.pos.y < 0.0) {
        p.pos.y = 0.0;
        p.vel.y = abs(p.vel.y) * 0.45;
    }
    particles[i] = p;
}
