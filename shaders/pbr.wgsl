// AXM-BLENDER v10.0.0 — WGSL PBR Forward+/Deferred + ACES Filmic Shader
struct Camera {
    view_proj: mat4x4<f32>,
    eye: vec4<f32>,
    sun_dir: vec4<f32>,
};

@group(0) @binding(0) var<uniform> cam: Camera;

fn aces_tonemap(x: vec3<f32>) -> vec3<f32> {
    let a = 2.51;
    let b = 0.03;
    let c = 2.43;
    let d = 0.59;
    let e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), vec3<f32>(0.0), vec3<f32>(1.0));
}

fn fresnel_schlick(cos_theta: f32, f0: vec3<f32>) -> vec3<f32> {
    return f0 + (vec3<f32>(1.0) - f0) * pow(clamp(1.0 - cos_theta, 0.0, 1.0), 5.0);
}

@fragment
fn fs_main(
    @location(0) world_pos: vec3<f32>,
    @location(1) world_nrm: vec3<f32>,
    @location(2) albedo: vec3<f32>,
    @location(3) mr: vec2<f32>
) -> @location(0) vec4<f32> {
    let n = normalize(world_nrm);
    let v = normalize(cam.eye.xyz - world_pos);
    let l = normalize(cam.sun_dir.xyz);
    let h = normalize(v + l);
    let ndl = max(dot(n, l), 0.0);
    let ndh = max(dot(n, h), 0.0);
    let ndv = max(dot(n, v), 0.001);
    let metallic = mr.x;
    let rough = max(mr.y, 0.04);
    let f0 = mix(vec3<f32>(0.04), albedo, metallic);
    let F = fresnel_schlick(ndv, f0);
    let shin = clamp(2.0 / (rough * rough) - 2.0, 2.0, 256.0);
    let spec = F * pow(ndh, shin) * (shin + 2.0) * 0.045;
    let diff = albedo * (1.0 - metallic) * ndl;
    let color = (diff + spec) * vec3<f32>(3.1, 2.8, 2.3) + albedo * 0.08;
    return vec4<f32>(pow(aces_tonemap(color), vec3<f32>(1.0 / 2.2)), 1.0);
}
