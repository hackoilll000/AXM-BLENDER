// AXM-BLENDER v10.0.0 — WGSL Dual-Kawase Bloom Downsample/Upsample
@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var src_smp: sampler;

@fragment
fn fs_downsample(@location(0) uv: vec2<f32>) -> @location(0) vec4<f32> {
    let texel = 1.0 / vec2<f32>(textureDimensions(src_tex));
    var sum = textureSample(src_tex, src_smp, uv) * 4.0;
    sum += textureSample(src_tex, src_smp, uv - texel);
    sum += textureSample(src_tex, src_smp, uv + texel);
    sum += textureSample(src_tex, src_smp, uv + vec2<f32>(texel.x, -texel.y));
    sum += textureSample(src_tex, src_smp, uv + vec2<f32>(-texel.x, texel.y));
    return sum * 0.125;
}
