// AXM-BLENDER v10.0.0 — WGSL Skeletal Joint Skinning + Morph Target Vertex Shader
@group(0) @binding(0) var<storage, read> joint_mats: array<mat4x4<f32>>;

struct VertIn {
    @location(0) pos: vec3<f32>,
    @location(1) morph_delta: vec3<f32>,
    @location(2) joints: vec4<u32>,
    @location(3) weights: vec4<f32>,
};

@vertex
fn vs_skin(v: VertIn) -> @builtin(position) vec4<f32> {
    let p = vec4<f32>(v.pos + v.morph_delta, 1.0);
    let skinned =
        (joint_mats[v.joints.x] * p) * v.weights.x +
        (joint_mats[v.joints.y] * p) * v.weights.y +
        (joint_mats[v.joints.z] * p) * v.weights.z +
        (joint_mats[v.joints.w] * p) * v.weights.w;
    return skinned;
}
