#ifndef AXM_LOD_HPP
#define AXM_LOD_HPP

#include "mesh.hpp"
#include <unordered_map>
#include <cmath>
#include <algorithm>

namespace axm {

// Fast deterministic Vertex-Cluster Auto-LOD decimator
inline Mesh decimate_mesh_cluster(const Mesh& src, int grid_res) {
    if (src.tris.size() <= 48 || src.verts.empty()) return src;
    grid_res = std::clamp(grid_res, 4, 48);

    Mesh out;
    out.name = src.name + "_LOD";
    out.mat = src.mat;

    Vec3 ext = src.bounds.extent();
    Vec3 inv_step{
        ext.x > 1e-5f ? static_cast<float>(grid_res) / ext.x : 1.0f,
        ext.y > 1e-5f ? static_cast<float>(grid_res) / ext.y : 1.0f,
        ext.z > 1e-5f ? static_cast<float>(grid_res) / ext.z : 1.0f
    };

    struct Accum { Vec3 p{0,0,0}; Vec2 uv{0,0}; int cnt = 0; int new_id = -1; };
    std::unordered_map<uint64_t, Accum> cells;
    cells.reserve(src.verts.size());

    bool has_uv = (src.uvs.size() == src.verts.size());
    std::vector<uint64_t> vert_key(src.verts.size());

    for (size_t i = 0; i < src.verts.size(); ++i) {
        const Vec3& p = src.verts[i];
        int gx = std::clamp(static_cast<int>((p.x - src.bounds.bmin.x) * inv_step.x), 0, grid_res);
        int gy = std::clamp(static_cast<int>((p.y - src.bounds.bmin.y) * inv_step.y), 0, grid_res);
        int gz = std::clamp(static_cast<int>((p.z - src.bounds.bmin.z) * inv_step.z), 0, grid_res);
        uint64_t k = (static_cast<uint64_t>(gx) << 40) | (static_cast<uint64_t>(gy) << 20) | static_cast<uint64_t>(gz);
        vert_key[i] = k;
        auto& ac = cells[k];
        ac.p += p;
        if (has_uv) { ac.uv.x += src.uvs[i].x; ac.uv.y += src.uvs[i].y; }
        ac.cnt++;
    }

    out.verts.reserve(cells.size());
    if (has_uv) out.uvs.reserve(cells.size());
    for (auto& kv : cells) {
        kv.second.new_id = static_cast<int>(out.verts.size());
        float invc = 1.0f / static_cast<float>(kv.second.cnt);
        out.verts.push_back(kv.second.p * invc);
        if (has_uv) out.uvs.push_back({kv.second.uv.x * invc, kv.second.uv.y * invc});
    }

    std::unordered_map<uint64_t, bool> seen_tri;
    seen_tri.reserve(src.tris.size());
    for (const auto& t : src.tris) {
        int a = cells[vert_key[t[0]]].new_id;
        int b = cells[vert_key[t[1]]].new_id;
        int c = cells[vert_key[t[2]]].new_id;
        if (a == b || b == c || c == a) continue;
        // Guard against degenerate zero-area cluster tri
        if (length_sq(cross(out.verts[b] - out.verts[a], out.verts[c] - out.verts[a])) < 1e-10f) continue;
        int s[3] = {a, b, c};
        std::sort(s, s + 3);
        uint64_t tk = (static_cast<uint64_t>(s[0]) << 42) | (static_cast<uint64_t>(s[1]) << 21) | static_cast<uint64_t>(s[2]);
        if (seen_tri.count(tk)) continue;
        seen_tri[tk] = true;
        out.tris.push_back({a, b, c});
    }

    if (out.tris.size() < 4) return src;
    out.recompute_bounds_and_normals();
    return out;
}

} // namespace axm

#endif
