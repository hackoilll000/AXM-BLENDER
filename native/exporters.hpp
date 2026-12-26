#ifndef AXM_EXPORTERS_HPP
#define AXM_EXPORTERS_HPP

#include "mesh.hpp"
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <iomanip>
#include <vector>
#include <string>
#include <cmath>

namespace axm {

struct ExportBuffer {
    std::vector<Vec3> positions;
    std::vector<Vec3> normals;
    std::vector<Vec2> uvs;
    std::vector<uint32_t> indices;
    Vec3 min_pos{0, 0, 0};
    Vec3 max_pos{0, 0, 0};
};

// Build crease-split vertex buffer for crisp shading on CAD bevels & sharp edges
inline ExportBuffer build_render_buffer(const Mesh& m, float crease_deg = 48.0f) {
    ExportBuffer buf;
    int nt = static_cast<int>(m.tris.size());
    if (nt == 0) return buf;

    float cos_crease = std::cos(crease_deg * static_cast<float>(PI / 180.0));
    std::vector<std::vector<int>> v2t(m.verts.size());
    for (int i = 0; i < nt; ++i) {
        v2t[m.tris[i][0]].push_back(i);
        v2t[m.tris[i][1]].push_back(i);
        v2t[m.tris[i][2]].push_back(i);
    }

    AABB b;
    buf.positions.reserve(static_cast<size_t>(nt) * 3);
    buf.normals.reserve(static_cast<size_t>(nt) * 3);
    buf.uvs.reserve(static_cast<size_t>(nt) * 3);
    buf.indices.reserve(static_cast<size_t>(nt) * 3);

    Vec3 ext = m.bounds.extent();
    float inv_x = ext.x > 1e-5f ? 1.0f / ext.x : 1.0f;
    float inv_y = ext.y > 1e-5f ? 1.0f / ext.y : 1.0f;
    float inv_z = ext.z > 1e-5f ? 1.0f / ext.z : 1.0f;

    for (int i = 0; i < nt; ++i) {
        const Vec3& fn = m.face_normals[i];
        float ax = std::fabs(fn.x), ay = std::fabs(fn.y), az = std::fabs(fn.z);
        for (int k = 0; k < 3; ++k) {
            int vid = m.tris[i][k];
            const Vec3& p = m.verts[vid];
            Vec3 sum(0, 0, 0);
            for (int nb : v2t[vid]) {
                if (dot(fn, m.face_normals[nb]) >= cos_crease) {
                    sum += m.face_normals[nb];
                }
            }
            Vec3 n = length_sq(sum) > 1e-8f ? normalize(sum) : fn;
            // Triplanar box UV projection
            Vec2 uv;
            Vec3 rel = p - m.bounds.bmin;
            if (ay >= ax && ay >= az) uv = {rel.x * inv_x, rel.z * inv_z};
            else if (ax >= az) uv = {rel.z * inv_z, rel.y * inv_y};
            else uv = {rel.x * inv_x, rel.y * inv_y};

            buf.indices.push_back(static_cast<uint32_t>(buf.positions.size()));
            buf.positions.push_back(p);
            buf.normals.push_back(n);
            buf.uvs.push_back(uv);
            b.expand(p);
        }
    }
    buf.min_pos = b.bmin;
    buf.max_pos = b.bmax;
    return buf;
}

// 1. Real Binary STL Exporter (80-byte header + uint32 tri_count + 50 bytes per triangle)
inline bool export_stl_binary(const Mesh& m, const std::string& path) {
    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;

    uint8_t header[80];
    std::memset(header, 0, sizeof(header));
    std::snprintf(reinterpret_cast<char*>(header), sizeof(header),
                  "AXM-BLENDER Native Binary STL | tris=%zu", m.tris.size());
    std::fwrite(header, 1, 80, fp);

    uint32_t tri_count = static_cast<uint32_t>(m.tris.size());
    std::fwrite(&tri_count, 4, 1, fp);

    for (size_t i = 0; i < m.tris.size(); ++i) {
        const auto& t = m.tris[i];
        const Vec3& n = (i < m.face_normals.size()) ? m.face_normals[i] : Vec3(0, 1, 0);
        const Vec3& v0 = m.verts[t[0]];
        const Vec3& v1 = m.verts[t[1]];
        const Vec3& v2 = m.verts[t[2]];

        float rec[12] = {
            n.x, n.y, n.z,
            v0.x, v0.y, v0.z,
            v1.x, v1.y, v1.z,
            v2.x, v2.y, v2.z
        };
        std::fwrite(rec, 4, 12, fp);
        uint16_t attr = 0;
        std::fwrite(&attr, 2, 1, fp);
    }

    std::fclose(fp);
    return true;
}

// 2. Real Binary glTF 2.0 (.glb) Exporter (valid JSON + BIN chunks)
inline bool export_glb_binary(const Mesh& m, const std::string& path) {
    ExportBuffer buf = build_render_buffer(m);
    if (buf.indices.empty()) return false;

    size_t pos_bytes = buf.positions.size() * 12;
    size_t norm_bytes = buf.normals.size() * 12;
    size_t idx_bytes = buf.indices.size() * 4;
    size_t bin_len = pos_bytes + norm_bytes + idx_bytes;
    size_t bin_pad = (4 - (bin_len % 4)) % 4;
    size_t bin_chunk_len = bin_len + bin_pad;

    std::ostringstream js;
    js << std::fixed << std::setprecision(6);
    js << "{"
       << "\"asset\":{\"version\":\"2.0\",\"generator\":\"AXM-BLENDER Native Engine\"},"
       << "\"scene\":0,"
       << "\"scenes\":[{\"nodes\":[0]}],"
       << "\"nodes\":[{\"mesh\":0,\"name\":\"" << m.name << "\"}],"
       << "\"materials\":[{\"name\":\"AXM_PrincipledBSDF\",\"pbrMetallicRoughness\":{"
       << "\"baseColorFactor\":[" << m.mat.albedo.x << "," << m.mat.albedo.y << "," << m.mat.albedo.z << ",1.0],"
       << "\"metallicFactor\":" << m.mat.metallic << ","
       << "\"roughnessFactor\":" << m.mat.roughness
       << "}}],"
       << "\"meshes\":[{\"name\":\"" << m.name << "\",\"primitives\":[{"
       << "\"attributes\":{\"POSITION\":0,\"NORMAL\":1},"
       << "\"indices\":2,\"material\":0,\"mode\":4"
       << "}]}],"
       << "\"accessors\":["
       << "{\"bufferView\":0,\"componentType\":5126,\"count\":" << buf.positions.size()
       << ",\"type\":\"VEC3\",\"min\":[" << buf.min_pos.x << "," << buf.min_pos.y << "," << buf.min_pos.z
       << "],\"max\":[" << buf.max_pos.x << "," << buf.max_pos.y << "," << buf.max_pos.z << "]},"
       << "{\"bufferView\":1,\"componentType\":5126,\"count\":" << buf.normals.size() << ",\"type\":\"VEC3\"},"
       << "{\"bufferView\":2,\"componentType\":5125,\"count\":" << buf.indices.size() << ",\"type\":\"SCALAR\"}"
       << "],"
       << "\"bufferViews\":["
       << "{\"buffer\":0,\"byteOffset\":0,\"byteLength\":" << pos_bytes << ",\"target\":34962},"
       << "{\"buffer\":0,\"byteOffset\":" << pos_bytes << ",\"byteLength\":" << norm_bytes << ",\"target\":34962},"
       << "{\"buffer\":0,\"byteOffset\":" << (pos_bytes + norm_bytes) << ",\"byteLength\":" << idx_bytes << ",\"target\":34963}"
       << "],"
       << "\"buffers\":[{\"byteLength\":" << bin_len << "}]"
       << "}";

    std::string json_str = js.str();
    size_t json_pad = (4 - (json_str.size() % 4)) % 4;
    json_str.append(json_pad, ' ');
    uint32_t json_chunk_len = static_cast<uint32_t>(json_str.size());

    uint32_t total_len = 12u + 8u + json_chunk_len + 8u + static_cast<uint32_t>(bin_chunk_len);

    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;

    // 12-byte GLB header: magic 'glTF', version 2, total length
    uint32_t header[3] = {0x46546C67u, 2u, total_len};
    std::fwrite(header, 4, 3, fp);

    // JSON chunk header: length, 'JSON'
    uint32_t jhdr[2] = {json_chunk_len, 0x4E4F534Au};
    std::fwrite(jhdr, 4, 2, fp);
    std::fwrite(json_str.data(), 1, json_chunk_len, fp);

    // BIN chunk header: length, 'BIN\0'
    uint32_t bhdr[2] = {static_cast<uint32_t>(bin_chunk_len), 0x004E4942u};
    std::fwrite(bhdr, 4, 2, fp);
    std::fwrite(buf.positions.data(), 12, buf.positions.size(), fp);
    std::fwrite(buf.normals.data(), 12, buf.normals.size(), fp);
    std::fwrite(buf.indices.data(), 4, buf.indices.size(), fp);
    if (bin_pad > 0) {
        uint8_t zeros[4] = {0, 0, 0, 0};
        std::fwrite(zeros, 1, bin_pad, fp);
    }

    std::fclose(fp);
    return true;
}

// 3. Real Wavefront OBJ + MTL Exporter
inline bool export_obj_with_mtl(const Mesh& m, const std::string& obj_path) {
    ExportBuffer buf = build_render_buffer(m);
    if (buf.indices.empty()) return false;

    std::string mtl_path = obj_path;
    size_t dot_pos = mtl_path.find_last_of('.');
    if (dot_pos != std::string::npos) mtl_path = mtl_path.substr(0, dot_pos) + ".mtl";
    else mtl_path += ".mtl";

    std::string mtl_name = mtl_path;
    size_t slash_pos = mtl_name.find_last_of("/\\");
    if (slash_pos != std::string::npos) mtl_name = mtl_name.substr(slash_pos + 1);

    // Write MTL
    FILE* mfp = std::fopen(mtl_path.c_str(), "w");
    if (mfp) {
        std::fprintf(mfp, "# AXM-BLENDER Principled BSDF Material\n");
        std::fprintf(mfp, "newmtl AXM_Mat\n");
        std::fprintf(mfp, "Kd %.6f %.6f %.6f\n", m.mat.albedo.x, m.mat.albedo.y, m.mat.albedo.z);
        std::fprintf(mfp, "Ks %.6f %.6f %.6f\n", m.mat.metallic, m.mat.metallic, m.mat.metallic);
        float shininess = std::max(1.0f, (1.0f - m.mat.roughness) * 200.0f);
        std::fprintf(mfp, "Ns %.4f\n", shininess);
        std::fprintf(mfp, "Pm %.6f\n", m.mat.metallic);
        std::fprintf(mfp, "Pr %.6f\n", m.mat.roughness);
        std::fprintf(mfp, "Ni %.6f\n", m.mat.ior);
        std::fprintf(mfp, "d %.6f\n", 1.0f - m.mat.transmission);
        std::fclose(mfp);
    }

    FILE* fp = std::fopen(obj_path.c_str(), "w");
    if (!fp) return false;

    std::fprintf(fp, "# AXM-BLENDER Native OBJ Export\n");
    std::fprintf(fp, "# Canonical Vertices: %zu | Triangles: %zu\n", m.verts.size(), m.tris.size());
    std::fprintf(fp, "mtllib %s\n", mtl_name.c_str());
    std::fprintf(fp, "o %s\n", m.name.c_str());

    for (const auto& p : buf.positions) {
        std::fprintf(fp, "v %.6f %.6f %.6f\n", p.x, p.y, p.z);
    }
    for (const auto& uv : buf.uvs) {
        std::fprintf(fp, "vt %.6f %.6f\n", uv.x, uv.y);
    }
    for (const auto& n : buf.normals) {
        std::fprintf(fp, "vn %.6f %.6f %.6f\n", n.x, n.y, n.z);
    }
    std::fprintf(fp, "usemtl AXM_Mat\n");
    for (size_t i = 0; i < buf.indices.size(); i += 3) {
        uint32_t a = buf.indices[i] + 1;
        uint32_t b = buf.indices[i + 1] + 1;
        uint32_t c = buf.indices[i + 2] + 1;
        std::fprintf(fp, "f %u/%u/%u %u/%u/%u %u/%u/%u\n", a, a, a, b, b, b, c, c, c);
    }

    std::fclose(fp);
    return true;
}

// 4. Real Schema-Valid KINETA v1.0 Scene JSON Exporter
inline bool export_kineta_json(const Mesh& m, const std::string& path,
                               const TopologyReport& topo,
                               const std::string& dsl_source = "",
                               int width = 1280, int height = 720, int fps = 30) {
    Vec3 ext = m.bounds.extent();
    Vec3 ctr = m.bounds.center();
    float radius = std::max(1.0f, length(ext) * 0.5f);
    Vec3 cam_pos = ctr + Vec3(radius * 2.1f, radius * 1.2f, radius * 2.2f);

    auto esc_json = [](const std::string& s) -> std::string {
        std::string out;
        for (char c : s) {
            if (c == '"') out += "\\\"";
            else if (c == '\\') out += "\\\\";
            else if (c == '\n') out += "\\n";
            else if (c == '\r') {}
            else out += c;
        }
        return out;
    };

    std::ostringstream js;
    js << std::fixed << std::setprecision(5);
    js << "{\n"
       << "  \"version\": \"1.0\",\n"
       << "  \"meta\": {\n"
       << "    \"generator\": \"AXM-BLENDER Native Engine\",\n"
       << "    \"name\": \"" << esc_json(m.name) << "\",\n"
       << "    \"source_dsl\": \"" << esc_json(dsl_source) << "\"\n"
       << "  },\n"
       << "  \"canvas\": {\n"
       << "    \"width\": " << width << ",\n"
       << "    \"height\": " << height << ",\n"
       << "    \"fps\": " << fps << "\n"
       << "  },\n"
       << "  \"camera\": {\n"
       << "    \"fov\": 42.0,\n"
       << "    \"position\": [" << cam_pos.x << ", " << cam_pos.y << ", " << cam_pos.z << "],\n"
       << "    \"target\": [" << ctr.x << ", " << ctr.y << ", " << ctr.z << "],\n"
       << "    \"keyframes\": [\n"
       << "      {\"frame\": 0, \"azimuth_deg\": 35.0, \"elevation_deg\": 24.0},\n"
       << "      {\"frame\": " << (fps * 3) << ", \"azimuth_deg\": 395.0, \"elevation_deg\": 24.0}\n"
       << "    ]\n"
       << "  },\n"
       << "  \"lights\": [\n"
       << "    {\"name\": \"KeySoftbox\", \"type\": \"area\", \"color\": [1.0, 0.94, 0.86], \"intensity\": 4.2, \"position\": [" << (ctr.x + radius * 2.5f) << ", " << (ctr.y + radius * 2.8f) << ", " << (ctr.z + radius * 2.2f) << "]},\n"
       << "    {\"name\": \"FillSoftbox\", \"type\": \"area\", \"color\": [0.76, 0.86, 1.0], \"intensity\": 1.6, \"position\": [" << (ctr.x - radius * 2.8f) << ", " << (ctr.y + radius * 1.4f) << ", " << (ctr.z + radius * 1.5f) << "]},\n"
       << "    {\"name\": \"RimLight\", \"type\": \"area\", \"color\": [1.0, 0.72, 0.45], \"intensity\": 2.8, \"position\": [" << ctr.x << ", " << (ctr.y + radius * 1.8f) << ", " << (ctr.z - radius * 2.6f) << "]}\n"
       << "  ],\n"
       << "  \"scenes\": [\n"
       << "    {\n"
       << "      \"name\": \"StudioScene\",\n"
       << "      \"layers\": [\n"
       << "        {\n"
       << "          \"id\": \"hero_mesh_0\",\n"
       << "          \"type\": \"3d_mesh\",\n"
       << "          \"name\": \"" << esc_json(m.name) << "\",\n"
       << "          \"vert_count\": " << topo.vert_count << ",\n"
       << "          \"edge_count\": " << topo.edge_count << ",\n"
       << "          \"tri_count\": " << topo.tri_count << ",\n"
       << "          \"topology\": {\n"
       << "            \"is_manifold\": " << (topo.is_manifold ? "true" : "false") << ",\n"
       << "            \"is_watertight\": " << (topo.is_watertight ? "true" : "false") << ",\n"
       << "            \"open_edges\": " << topo.open_edges << ",\n"
       << "            \"non_manifold_edges\": " << topo.non_manifold_edges << ",\n"
       << "            \"degenerate_count\": " << topo.degenerate_count << ",\n"
       << "            \"nan_count\": " << topo.nan_count << ",\n"
       << "            \"euler_characteristic\": " << topo.euler_characteristic << "\n"
       << "          },\n"
       << "          \"bounds\": {\n"
       << "            \"min\": [" << m.bounds.bmin.x << ", " << m.bounds.bmin.y << ", " << m.bounds.bmin.z << "],\n"
       << "            \"max\": [" << m.bounds.bmax.x << ", " << m.bounds.bmax.y << ", " << m.bounds.bmax.z << "],\n"
       << "            \"size\": [" << ext.x << ", " << ext.y << ", " << ext.z << "]\n"
       << "          },\n"
       << "          \"material\": {\n"
       << "            \"albedo\": [" << m.mat.albedo.x << ", " << m.mat.albedo.y << ", " << m.mat.albedo.z << "],\n"
       << "            \"metallic\": " << m.mat.metallic << ",\n"
       << "            \"roughness\": " << m.mat.roughness << ",\n"
       << "            \"clearcoat\": " << m.mat.clearcoat << ",\n"
       << "            \"ior\": " << m.mat.ior << ",\n"
       << "            \"transmission\": " << m.mat.transmission << "\n"
       << "          },\n"
       << "          \"transform\": {\n"
       << "            \"position\": [0.0, 0.0, 0.0],\n"
       << "            \"rotation\": [0.0, 0.0, 0.0],\n"
       << "            \"scale\": [1.0, 1.0, 1.0]\n"
       << "          }\n"
       << "        }\n"
       << "      ]\n"
       << "    }\n"
       << "  ]\n"
       << "}\n";

    std::string content = js.str();
    FILE* fp = std::fopen(path.c_str(), "w");
    if (!fp) return false;
    size_t w = std::fwrite(content.data(), 1, content.size(), fp);
    std::fclose(fp);
    return w == content.size();
}

// 5. Full Multi-Object, Hierarchical, Multi-Material & Animated glTF 2.0 (.glb) Exporter
template <typename SceneT>
inline bool export_scene_glb_binary(const SceneT& scene, const std::string& path) {
    if (scene.objects.empty()) return false;

    auto esc_json = [](const std::string& s) -> std::string {
        std::string out;
        for (char c : s) {
            if (c == '"') out += "\\\"";
            else if (c == '\\') out += "\\\\";
            else if (c == '\n') out += "\\n";
            else if (c == '\r') {}
            else out += c;
        }
        return out;
    };

    std::vector<uint8_t> bin;
    struct BV { size_t offset; size_t len; int target; };
    struct Acc { int bv; int comp_type; size_t count; const char* type; bool has_minmax; Vec3 bmin; Vec3 bmax; };
    std::vector<BV> bvs;
    std::vector<Acc> accs;

    auto align4 = [&]() {
        while (bin.size() % 4 != 0) bin.push_back(0);
    };
    auto append_bytes = [&](const void* ptr, size_t nbytes, int target) -> int {
        align4();
        size_t off = bin.size();
        const uint8_t* p = reinterpret_cast<const uint8_t*>(ptr);
        bin.insert(bin.end(), p, p + nbytes);
        int idx = static_cast<int>(bvs.size());
        bvs.push_back({off, nbytes, target});
        return idx;
    };

    bool use_transmission = false;
    bool use_ior = false;
    bool use_clearcoat = false;

    // Build geometry & materials per object
    std::vector<int> mesh_indices;
    for (const auto& obj : scene.objects) {
        ExportBuffer eb = build_render_buffer(obj.mesh);
        if (eb.indices.empty()) { mesh_indices.push_back(-1); continue; }
        if (obj.mesh.mat.transmission > 0.01f) use_transmission = true;
        if (std::fabs(obj.mesh.mat.ior - 1.5f) > 0.01f || obj.mesh.mat.transmission > 0.01f) use_ior = true;
        if (obj.mesh.mat.clearcoat > 0.01f) use_clearcoat = true;

        int bv_p = append_bytes(eb.positions.data(), eb.positions.size() * 12, 34962);
        int bv_n = append_bytes(eb.normals.data(), eb.normals.size() * 12, 34962);
        int bv_i = append_bytes(eb.indices.data(), eb.indices.size() * 4, 34963);

        int a_p = static_cast<int>(accs.size());
        accs.push_back({bv_p, 5126, eb.positions.size(), "VEC3", true, eb.min_pos, eb.max_pos});
        accs.push_back({bv_n, 5126, eb.normals.size(), "VEC3", false, {}, {}});
        accs.push_back({bv_i, 5125, eb.indices.size(), "SCALAR", false, {}, {}});
        mesh_indices.push_back(a_p);
    }

    // Build glTF 2.0 animation samplers & channels for all animated objects
    struct AnimSampler { int input_acc; int output_acc; };
    struct AnimChannel { int sampler; int node; const char* path; };
    std::vector<AnimSampler> samplers;
    std::vector<AnimChannel> channels;

    int sample_count = std::max(2, static_cast<int>(std::ceil(scene.duration_sec * scene.fps)) + 1);
    std::vector<float> times(sample_count);
    for (int k = 0; k < sample_count; ++k) {
        times[k] = (k == sample_count - 1) ? scene.duration_sec
                 : (scene.duration_sec * static_cast<float>(k) / static_cast<float>(sample_count - 1));
    }

    bool any_anim = false;
    for (const auto& obj : scene.objects) if (obj.anim.has_any()) { any_anim = true; break; }
    int time_acc = -1;
    if (any_anim) {
        int bv_t = append_bytes(times.data(), times.size() * 4, 0);
        time_acc = static_cast<int>(accs.size());
        accs.push_back({bv_t, 5126, times.size(), "SCALAR", true, {times.front(), 0, 0}, {times.back(), 0, 0}});
    }

    for (size_t oi = 0; oi < scene.objects.size(); ++oi) {
        const auto& obj = scene.objects[oi];
        if (!obj.anim.pos.empty()) {
            std::vector<float> vals;
            vals.reserve(times.size() * 3);
            for (float t : times) {
                Vec3 p = obj.anim.pos.evaluate(t, obj.pos);
                vals.push_back(p.x); vals.push_back(p.y); vals.push_back(p.z);
            }
            int bv = append_bytes(vals.data(), vals.size() * 4, 0);
            int acc = static_cast<int>(accs.size());
            accs.push_back({bv, 5126, times.size(), "VEC3", false, {}, {}});
            int sidx = static_cast<int>(samplers.size());
            samplers.push_back({time_acc, acc});
            channels.push_back({sidx, static_cast<int>(oi), "translation"});
        }
        if (!obj.anim.rot.empty()) {
            std::vector<float> vals;
            vals.reserve(times.size() * 4);
            for (float t : times) {
                Quat q = Quat::from_euler_deg(obj.anim.rot.evaluate(t, obj.rot_deg));
                vals.push_back(q.x); vals.push_back(q.y); vals.push_back(q.z); vals.push_back(q.w);
            }
            int bv = append_bytes(vals.data(), vals.size() * 4, 0);
            int acc = static_cast<int>(accs.size());
            accs.push_back({bv, 5126, times.size(), "VEC4", false, {}, {}});
            int sidx = static_cast<int>(samplers.size());
            samplers.push_back({time_acc, acc});
            channels.push_back({sidx, static_cast<int>(oi), "rotation"});
        }
        if (!obj.anim.scale.empty()) {
            std::vector<float> vals;
            vals.reserve(times.size() * 3);
            for (float t : times) {
                Vec3 s = obj.anim.scale.evaluate(t, obj.scale);
                vals.push_back(s.x); vals.push_back(s.y); vals.push_back(s.z);
            }
            int bv = append_bytes(vals.data(), vals.size() * 4, 0);
            int acc = static_cast<int>(accs.size());
            accs.push_back({bv, 5126, times.size(), "VEC3", false, {}, {}});
            int sidx = static_cast<int>(samplers.size());
            samplers.push_back({time_acc, acc});
            channels.push_back({sidx, static_cast<int>(oi), "scale"});
        }
    }

    align4();
    size_t bin_chunk_len = bin.size();

    // Serialize JSON chunk
    std::ostringstream js;
    js << std::fixed << std::setprecision(6);
    js << "{\"asset\":{\"version\":\"2.0\",\"generator\":\"AXM-BLENDER v3.0 Native Engine\"}";

    std::vector<std::string> exts;
    if (use_transmission) exts.push_back("KHR_materials_transmission");
    if (use_ior) exts.push_back("KHR_materials_ior");
    if (use_clearcoat) exts.push_back("KHR_materials_clearcoat");
    if (!exts.empty()) {
        js << ",\"extensionsUsed\":[";
        for (size_t i = 0; i < exts.size(); ++i) js << (i ? "," : "") << "\"" << exts[i] << "\"";
        js << "]";
    }

    // Root scene nodes (objects without parent)
    js << ",\"scene\":0,\"scenes\":[{\"name\":\"" << esc_json(scene.name) << "\",\"nodes\":[";
    bool first_root = true;
    for (size_t i = 0; i < scene.objects.size(); ++i) {
        if (scene.objects[i].parent_idx < 0) {
            if (!first_root) js << ",";
            js << i;
            first_root = false;
        }
    }
    js << "]}]";

    // Nodes with hierarchy & TRS
    js << ",\"nodes\":[";
    for (size_t i = 0; i < scene.objects.size(); ++i) {
        const auto& o = scene.objects[i];
        Quat q = Quat::from_euler_deg(o.rot_deg);
        if (i) js << ",";
        js << "{\"name\":\"" << esc_json(o.name) << "\"";
        if (mesh_indices[i] >= 0) js << ",\"mesh\":" << i;
        js << ",\"translation\":[" << o.pos.x << "," << o.pos.y << "," << o.pos.z << "]";
        js << ",\"rotation\":[" << q.x << "," << q.y << "," << q.z << "," << q.w << "]";
        js << ",\"scale\":[" << o.scale.x << "," << o.scale.y << "," << o.scale.z << "]";
        if (!o.children.empty()) {
            js << ",\"children\":[";
            for (size_t c = 0; c < o.children.size(); ++c) js << (c ? "," : "") << o.children[c];
            js << "]";
        }
        js << "}";
    }
    js << "]";

    // Materials with emissive & KHR PBR extensions
    js << ",\"materials\":[";
    for (size_t i = 0; i < scene.objects.size(); ++i) {
        const auto& mat = scene.objects[i].mesh.mat;
        if (i) js << ",";
        js << "{\"name\":\"" << esc_json(mat.name) << "\",\"pbrMetallicRoughness\":{"
           << "\"baseColorFactor\":[" << mat.albedo.x << "," << mat.albedo.y << "," << mat.albedo.z << ",1.0],"
           << "\"metallicFactor\":" << std::clamp(mat.metallic, 0.0f, 1.0f) << ","
           << "\"roughnessFactor\":" << std::clamp(mat.roughness, 0.0f, 1.0f) << "}";
        if (mat.emission_strength > 0.0f) {
            Vec3 ef = clamp01(mat.emission * std::min(1.0f, mat.emission_strength));
            js << ",\"emissiveFactor\":[" << ef.x << "," << ef.y << "," << ef.z << "]";
        }
        bool has_ext = (mat.transmission > 0.01f) || (std::fabs(mat.ior - 1.5f) > 0.01f) || (mat.clearcoat > 0.01f);
        if (has_ext) {
            js << ",\"extensions\":{";
            bool fe = true;
            if (mat.transmission > 0.01f) {
                js << (fe ? "" : ",") << "\"KHR_materials_transmission\":{\"transmissionFactor\":" << std::clamp(mat.transmission, 0.0f, 1.0f) << "}";
                fe = false;
            }
            if (use_ior && (std::fabs(mat.ior - 1.5f) > 0.01f || mat.transmission > 0.01f)) {
                js << (fe ? "" : ",") << "\"KHR_materials_ior\":{\"ior\":" << std::max(1.0f, mat.ior) << "}";
                fe = false;
            }
            if (mat.clearcoat > 0.01f) {
                js << (fe ? "" : ",") << "\"KHR_materials_clearcoat\":{\"clearcoatFactor\":" << std::clamp(mat.clearcoat, 0.0f, 1.0f) << "}";
                fe = false;
            }
            js << "}";
        }
        js << "}";
    }
    js << "]";

    // Meshes
    js << ",\"meshes\":[";
    for (size_t i = 0; i < scene.objects.size(); ++i) {
        if (i) js << ",";
        int a0 = mesh_indices[i];
        js << "{\"name\":\"" << esc_json(scene.objects[i].name) << "\",\"primitives\":[{";
        if (a0 >= 0) {
            js << "\"attributes\":{\"POSITION\":" << a0 << ",\"NORMAL\":" << (a0 + 1)
               << "},\"indices\":" << (a0 + 2) << ",\"material\":" << i << ",\"mode\":4";
        }
        js << "}]}";
    }
    js << "]";

    // Animations
    if (!channels.empty()) {
        js << ",\"animations\":[{\"name\":\"MainTimeline\",\"samplers\":[";
        for (size_t i = 0; i < samplers.size(); ++i) {
            if (i) js << ",";
            js << "{\"input\":" << samplers[i].input_acc << ",\"interpolation\":\"LINEAR\",\"output\":" << samplers[i].output_acc << "}";
        }
        js << "],\"channels\":[";
        for (size_t i = 0; i < channels.size(); ++i) {
            if (i) js << ",";
            js << "{\"sampler\":" << channels[i].sampler << ",\"target\":{\"node\":" << channels[i].node
               << ",\"path\":\"" << channels[i].path << "\"}}";
        }
        js << "]}]";
    }

    // Accessors
    js << ",\"accessors\":[";
    for (size_t i = 0; i < accs.size(); ++i) {
        const auto& a = accs[i];
        if (i) js << ",";
        js << "{\"bufferView\":" << a.bv << ",\"componentType\":" << a.comp_type
           << ",\"count\":" << a.count << ",\"type\":\"" << a.type << "\"";
        if (a.has_minmax) {
            if (std::strcmp(a.type, "SCALAR") == 0) {
                js << ",\"min\":[" << a.bmin.x << "],\"max\":[" << a.bmax.x << "]";
            } else {
                js << ",\"min\":[" << a.bmin.x << "," << a.bmin.y << "," << a.bmin.z
                   << "],\"max\":[" << a.bmax.x << "," << a.bmax.y << "," << a.bmax.z << "]";
            }
        }
        js << "}";
    }
    js << "]";

    // BufferViews
    js << ",\"bufferViews\":[";
    for (size_t i = 0; i < bvs.size(); ++i) {
        if (i) js << ",";
        js << "{\"buffer\":0,\"byteOffset\":" << bvs[i].offset << ",\"byteLength\":" << bvs[i].len;
        if (bvs[i].target > 0) js << ",\"target\":" << bvs[i].target;
        js << "}";
    }
    js << "]";

    js << ",\"buffers\":[{\"byteLength\":" << bin_chunk_len << "}]}";

    std::string json_str = js.str();
    size_t json_pad = (4 - (json_str.size() % 4)) % 4;
    json_str.append(json_pad, ' ');
    uint32_t json_chunk_len = static_cast<uint32_t>(json_str.size());
    uint32_t total_len = 12u + 8u + json_chunk_len + 8u + static_cast<uint32_t>(bin_chunk_len);

    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;
    uint32_t header[3] = {0x46546C67u, 2u, total_len};
    std::fwrite(header, 4, 3, fp);
    uint32_t jhdr[2] = {json_chunk_len, 0x4E4F534Au};
    std::fwrite(jhdr, 4, 2, fp);
    std::fwrite(json_str.data(), 1, json_chunk_len, fp);
    uint32_t bhdr[2] = {static_cast<uint32_t>(bin_chunk_len), 0x004E4942u};
    std::fwrite(bhdr, 4, 2, fp);
    if (!bin.empty()) std::fwrite(bin.data(), 1, bin.size(), fp);
    std::fclose(fp);
    return true;
}

} // namespace axm

#endif
