// AXM-BLENDER v10.0.0 — WGSL BVH Path Tracing Compute Kernel
struct BVHNode {
    bmin: vec4<f32>,
    bmax: vec4<f32>,
    left_or_first: u32,
    tri_count: u32,
    pad0: u32,
    pad1: u32,
};

@group(0) @binding(0) var<storage, read> nodes: array<BVHNode>;
@group(0) @binding(1) var out_img: texture_storage_2d<rgba8unorm, write>;

fn slab_hit(bmin: vec3<f32>, bmax: vec3<f32>, ro: vec3<f32>, inv_d: vec3<f32>, tmax: f32) -> bool {
    let t1 = (bmin - ro) * inv_d;
    let t2 = (bmax - ro) * inv_d;
    let tmin_v = min(t1, t2);
    let tmax_v = max(t1, t2);
    let tmin = max(max(tmin_v.x, tmin_v.y), tmin_v.z);
    let thit = min(min(tmax_v.x, tmax_v.y), tmax_v.z);
    return thit >= max(0.0, tmin) && tmin <= tmax;
}

@compute @workgroup_size(8, 8, 1)
fn cs_trace(@builtin(global_invocation_id) gid: vec3<u32>) {
    let dims = textureDimensions(out_img);
    if (gid.x >= dims.x || gid.y >= dims.y) { return; }
    let uv = (vec2<f32>(gid.xy) + 0.5) / vec2<f32>(dims);
    let rd = normalize(vec3<f32>(uv * 2.0 - 1.0, -1.0));
    let inv_d = 1.0 / rd;
    let ro = vec3<f32>(0.0, 2.0, 7.0);
    let hit = (arrayLength(&nodes) > 0u) && slab_hit(nodes[0].bmin.xyz, nodes[0].bmax.xyz, ro, inv_d, 100.0);
    let col = select(vec3<f32>(0.16, 0.34, 0.72), vec3<f32>(0.95, 0.62, 0.18), hit);
    textureStore(out_img, vec2<i32>(gid.xy), vec4<f32>(col, 1.0));
}
