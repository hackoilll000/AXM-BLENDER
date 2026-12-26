#ifndef AXM_IMPORTERS_HPP
#define AXM_IMPORTERS_HPP

#include "geometry.hpp"
#include "scene_json.hpp"
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cctype>
#include <cstring>
#include <stdexcept>
#include <unordered_map>

namespace axm {

inline std::string to_lower_ext(const std::string& p) {
    size_t dot = p.find_last_of('.');
    if (dot == std::string::npos) return "";
    std::string ext = p.substr(dot);
    for (char& c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return ext;
}

// 1. Wavefront .OBJ Parser (v, vt, vn, f with triangle/quad/ngon fan triangulation)
inline Mesh import_obj_file(const std::string& path, bool weld_for_cad = true) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) throw std::runtime_error("Failed to open OBJ file: " + path);

    std::vector<Vec3> raw_pos;
    std::vector<Vec2> raw_uv;
    std::vector<std::array<int, 3>> raw_tris;
    std::vector<std::array<int, 3>> raw_tri_uvs;

    std::string line;
    while (std::getline(ifs, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream iss(line);
        std::string tok;
        iss >> tok;
        if (tok == "v") {
            float x = 0, y = 0, z = 0;
            if (iss >> x >> y >> z) raw_pos.push_back({x, y, z});
        } else if (tok == "vt") {
            float u = 0, v = 0;
            if (iss >> u >> v) raw_uv.push_back({u, v});
        } else if (tok == "f") {
            std::vector<int> v_ids;
            std::vector<int> t_ids;
            std::string item;
            while (iss >> item) {
                int vi = 0, ti = 0;
                size_t s1 = item.find('/');
                if (s1 == std::string::npos) {
                    vi = std::stoi(item);
                } else {
                    vi = std::stoi(item.substr(0, s1));
                    size_t s2 = item.find('/', s1 + 1);
                    std::string tstr = (s2 == std::string::npos) ? item.substr(s1 + 1) : item.substr(s1 + 1, s2 - s1 - 1);
                    if (!tstr.empty()) ti = std::stoi(tstr);
                }
                int v_idx = (vi > 0) ? (vi - 1) : (static_cast<int>(raw_pos.size()) + vi);
                int t_idx = (ti > 0) ? (ti - 1) : ((ti < 0) ? (static_cast<int>(raw_uv.size()) + ti) : -1);
                if (v_idx >= 0 && v_idx < static_cast<int>(raw_pos.size())) {
                    v_ids.push_back(v_idx);
                    t_ids.push_back(t_idx);
                }
            }
            for (size_t k = 2; k < v_ids.size(); ++k) {
                raw_tris.push_back({v_ids[0], v_ids[k - 1], v_ids[k]});
                raw_tri_uvs.push_back({t_ids[0], t_ids[k - 1], t_ids[k]});
            }
        }
    }

    if (raw_pos.empty() || raw_tris.empty()) {
        throw std::runtime_error("OBJ contains no valid geometry: " + path);
    }

    Mesh m;
    m.name = "Imported_OBJ";
    m.verts = std::move(raw_pos);
    m.tris = std::move(raw_tris);
    if (!raw_uv.empty()) {
        m.uvs.assign(m.verts.size(), Vec2{0, 0});
        std::vector<uint8_t> uv_set(m.verts.size(), 0);
        for (size_t ti = 0; ti < m.tris.size(); ++ti) {
            for (int k = 0; k < 3; ++k) {
                int vid = m.tris[ti][k];
                int uvi = raw_tri_uvs[ti][k];
                if (!uv_set[vid] && uvi >= 0 && uvi < static_cast<int>(raw_uv.size())) {
                    m.uvs[vid] = raw_uv[uvi];
                    uv_set[vid] = 1;
                }
            }
        }
    }
    if (weld_for_cad) weld_mesh(m, 1e-4);
    if (m.uvs.size() != m.verts.size()) m.compute_auto_uv("box");
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

// 2. Binary & ASCII .STL Parser (auto-detects by exact byte length, welds vertices cleanly)
inline Mesh import_stl_file(const std::string& path, bool weld_for_cad = true) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) throw std::runtime_error("Failed to open STL file: " + path);
    std::streamsize sz = ifs.tellg();
    ifs.seekg(0, std::ios::beg);
    if (sz < 15) throw std::runtime_error("STL file too small: " + path);

    std::vector<uint8_t> buf(static_cast<size_t>(sz));
    if (!ifs.read(reinterpret_cast<char*>(buf.data()), sz)) {
        throw std::runtime_error("Failed reading STL file: " + path);
    }

    Mesh m;
    m.name = "Imported_STL";

    bool is_binary = false;
    if (buf.size() >= 84) {
        uint32_t tri_count = 0;
        std::memcpy(&tri_count, buf.data() + 80, 4);
        size_t expected = 84ULL + static_cast<size_t>(tri_count) * 50ULL;
        if (expected == buf.size()) is_binary = true;
    }

    if (is_binary) {
        uint32_t tri_count = 0;
        std::memcpy(&tri_count, buf.data() + 80, 4);
        m.verts.reserve(static_cast<size_t>(tri_count) * 3);
        m.tris.reserve(tri_count);
        for (uint32_t i = 0; i < tri_count; ++i) {
            const uint8_t* rec = buf.data() + 84 + static_cast<size_t>(i) * 50;
            float coords[12];
            std::memcpy(coords, rec, 48);
            int base = static_cast<int>(m.verts.size());
            m.verts.push_back({coords[3], coords[4], coords[5]});
            m.verts.push_back({coords[6], coords[7], coords[8]});
            m.verts.push_back({coords[9], coords[10], coords[11]});
            m.tris.push_back({base, base + 1, base + 2});
        }
    } else {
        std::string txt(buf.begin(), buf.end());
        std::istringstream iss(txt);
        std::string tok;
        std::vector<Vec3> tri_pts;
        while (iss >> tok) {
            if (tok == "vertex") {
                float x = 0, y = 0, z = 0;
                if (iss >> x >> y >> z) {
                    tri_pts.push_back({x, y, z});
                    if (tri_pts.size() == 3) {
                        int base = static_cast<int>(m.verts.size());
                        m.verts.push_back(tri_pts[0]);
                        m.verts.push_back(tri_pts[1]);
                        m.verts.push_back(tri_pts[2]);
                        m.tris.push_back({base, base + 1, base + 2});
                        tri_pts.clear();
                    }
                }
            }
        }
    }

    if (m.tris.empty()) throw std::runtime_error("STL contains no triangles: " + path);
    if (weld_for_cad) weld_mesh(m, 1e-4);
    m.compute_auto_uv("box");
    m.ensure_outward_winding();
    m.recompute_bounds_and_normals();
    return m;
}

// 3. Binary glTF 2.0 (.GLB) Parser (meshes + node TRS transforms + PBR materials + UVs)
inline Mesh import_glb_file(const std::string& path, bool weld_for_cad = true) {
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) throw std::runtime_error("Failed to open GLB file: " + path);
    std::streamsize sz = ifs.tellg();
    ifs.seekg(0, std::ios::beg);
    if (sz < 20) throw std::runtime_error("Invalid GLB file size: " + path);

    std::vector<uint8_t> data(static_cast<size_t>(sz));
    if (!ifs.read(reinterpret_cast<char*>(data.data()), sz)) {
        throw std::runtime_error("Failed to read GLB file: " + path);
    }

    uint32_t magic = 0, version = 0, total_len = 0;
    std::memcpy(&magic, data.data(), 4);
    std::memcpy(&version, data.data() + 4, 4);
    std::memcpy(&total_len, data.data() + 8, 4);
    if (magic != 0x46546C67u || version != 2) {
        throw std::runtime_error("Unsupported or invalid GLB header: " + path);
    }

    size_t pos = 12;
    std::string json_chunk;
    const uint8_t* bin_ptr = nullptr;
    size_t bin_len = 0;
    while (pos + 8 <= data.size()) {
        uint32_t clen = 0, ctype = 0;
        std::memcpy(&clen, data.data() + pos, 4);
        std::memcpy(&ctype, data.data() + pos + 4, 4);
        pos += 8;
        if (pos + clen > data.size()) break;
        if (ctype == 0x4E4F534Au) {
            json_chunk.assign(reinterpret_cast<const char*>(data.data() + pos), clen);
        } else if (ctype == 0x004E4942u) {
            bin_ptr = data.data() + pos;
            bin_len = clen;
        }
        pos += clen;
    }

    if (json_chunk.empty() || !bin_ptr) {
        throw std::runtime_error("GLB missing JSON or BIN chunk: " + path);
    }

    JsonValue gltf = JsonParser(json_chunk).parse();
    const auto& accs = gltf.get("accessors").arr;
    const auto& bvs = gltf.get("bufferViews").arr;
    const auto& meshes = gltf.get("meshes").arr;
    const auto& nodes = gltf.get("nodes").arr;
    const auto& mats = gltf.get("materials").arr;

    if (meshes.empty()) throw std::runtime_error("GLB contains no meshes: " + path);

    auto get_acc_span = [&](int acc_idx, int& comp_type, size_t& count, size_t& stride) -> const uint8_t* {
        if (acc_idx < 0 || acc_idx >= static_cast<int>(accs.size())) return nullptr;
        const auto& a = accs[acc_idx];
        int bvi = a.get("bufferView").as_i(-1);
        if (bvi < 0 || bvi >= static_cast<int>(bvs.size())) return nullptr;
        const auto& bv = bvs[bvi];
        size_t bv_off = static_cast<size_t>(bv.get("byteOffset").as_i(0));
        size_t a_off = static_cast<size_t>(a.get("byteOffset").as_i(0));
        comp_type = a.get("componentType").as_i(5126);
        count = static_cast<size_t>(a.get("count").as_i(0));
        std::string atype = a.get("type").as_s("VEC3");
        size_t elem_comps = (atype == "VEC3") ? 3 : ((atype == "VEC2") ? 2 : ((atype == "VEC4") ? 4 : 1));
        size_t comp_bytes = (comp_type == 5126 || comp_type == 5125) ? 4 : ((comp_type == 5123 || comp_type == 5122) ? 2 : 1);
        size_t def_stride = elem_comps * comp_bytes;
        stride = static_cast<size_t>(bv.get("byteStride").as_i(static_cast<int>(def_stride)));
        if (stride < def_stride) stride = def_stride;
        if (bv_off + a_off >= bin_len) return nullptr;
        return bin_ptr + bv_off + a_off;
    };

    // Build node world matrices if hierarchy exists
    std::vector<Mat4> node_worlds(nodes.size(), Mat4::identity());
    if (!nodes.empty()) {
        std::vector<int> parent(nodes.size(), -1);
        for (size_t i = 0; i < nodes.size(); ++i) {
            if (nodes[i].has("children")) {
                for (const auto& ch : nodes[i].get("children").arr) {
                    int ci = ch.as_i(-1);
                    if (ci >= 0 && ci < static_cast<int>(nodes.size())) parent[ci] = static_cast<int>(i);
                }
            }
        }
        auto local_mat = [&](const JsonValue& nd) -> Mat4 {
            if (nd.has("matrix") && nd.get("matrix").arr.size() == 16) {
                const auto& ma = nd.get("matrix").arr;
                Mat4 m;
                // glTF matrix is column-major
                for (int c = 0; c < 4; ++c)
                    for (int r = 0; r < 4; ++r)
                        m.m[r][c] = ma[c * 4 + r].as_f(0.0f);
                return m;
            }
            Vec3 t{0, 0, 0}, s{1, 1, 1};
            Quat q{0, 0, 0, 1};
            if (nd.has("translation") && nd.get("translation").arr.size() >= 3) {
                const auto& a = nd.get("translation").arr;
                t = {a[0].as_f(0), a[1].as_f(0), a[2].as_f(0)};
            }
            if (nd.has("rotation") && nd.get("rotation").arr.size() >= 4) {
                const auto& a = nd.get("rotation").arr;
                q = Quat{a[0].as_f(0), a[1].as_f(0), a[2].as_f(0), a[3].as_f(1)}.normalized();
            }
            if (nd.has("scale") && nd.get("scale").arr.size() >= 3) {
                const auto& a = nd.get("scale").arr;
                s = {a[0].as_f(1), a[1].as_f(1), a[2].as_f(1)};
            }
            Vec3 ex = q.rotate_vec({1, 0, 0}) * s.x;
            Vec3 ey = q.rotate_vec({0, 1, 0}) * s.y;
            Vec3 ez = q.rotate_vec({0, 0, 1}) * s.z;
            Mat4 m;
            m.m[0][0] = ex.x; m.m[0][1] = ey.x; m.m[0][2] = ez.x; m.m[0][3] = t.x;
            m.m[1][0] = ex.y; m.m[1][1] = ey.y; m.m[1][2] = ez.y; m.m[1][3] = t.y;
            m.m[2][0] = ex.z; m.m[2][1] = ey.z; m.m[2][2] = ez.z; m.m[2][3] = t.z;
            return m;
        };
        std::vector<uint8_t> solved(nodes.size(), 0);
        auto solve_node = [&](auto& self, int idx, int depth) -> void {
            if (solved[idx] || depth > 32) return;
            Mat4 lm = local_mat(nodes[idx]);
            if (parent[idx] >= 0) {
                self(self, parent[idx], depth + 1);
                node_worlds[idx] = node_worlds[parent[idx]] * lm;
            } else {
                node_worlds[idx] = lm;
            }
            solved[idx] = 1;
        };
        for (size_t i = 0; i < nodes.size(); ++i) solve_node(solve_node, static_cast<int>(i), 0);
    }

    Mesh out;
    out.name = "Imported_GLB";
    bool mat_assigned = false;

    auto append_mesh = [&](int mesh_idx, const Mat4& xform) {
        if (mesh_idx < 0 || mesh_idx >= static_cast<int>(meshes.size())) return;
        const auto& prims = meshes[mesh_idx].get("primitives").arr;
        for (const auto& pr : prims) {
            const auto& attrs = pr.get("attributes");
            int pos_acc = attrs.get("POSITION").as_i(-1);
            if (pos_acc < 0) continue;

            int p_ct = 0; size_t p_cnt = 0, p_str = 0;
            const uint8_t* p_ptr = get_acc_span(pos_acc, p_ct, p_cnt, p_str);
            if (!p_ptr || p_ct != 5126 || p_cnt == 0) continue;

            int uv_acc = attrs.get("TEXCOORD_0").as_i(-1);
            int uv_ct = 0; size_t uv_cnt = 0, uv_str = 0;
            const uint8_t* uv_ptr = uv_acc >= 0 ? get_acc_span(uv_acc, uv_ct, uv_cnt, uv_str) : nullptr;

            int base = static_cast<int>(out.verts.size());
            for (size_t i = 0; i < p_cnt; ++i) {
                float xyz[3];
                std::memcpy(xyz, p_ptr + i * p_str, 12);
                out.verts.push_back(xform.transform_point({xyz[0], xyz[1], xyz[2]}));
                if (uv_ptr && uv_ct == 5126 && i < uv_cnt) {
                    float uv[2];
                    std::memcpy(uv, uv_ptr + i * uv_str, 8);
                    out.uvs.push_back({uv[0], uv[1]});
                } else {
                    out.uvs.push_back({0.0f, 0.0f});
                }
            }

            int idx_acc = pr.get("indices").as_i(-1);
            if (idx_acc >= 0) {
                int i_ct = 0; size_t i_cnt = 0, i_str = 0;
                const uint8_t* i_ptr = get_acc_span(idx_acc, i_ct, i_cnt, i_str);
                if (i_ptr) {
                    auto read_idx = [&](size_t k) -> int {
                        const uint8_t* p = i_ptr + k * i_str;
                        if (i_ct == 5125) { uint32_t v; std::memcpy(&v, p, 4); return static_cast<int>(v); }
                        if (i_ct == 5123) { uint16_t v; std::memcpy(&v, p, 2); return static_cast<int>(v); }
                        return static_cast<int>(*p);
                    };
                    for (size_t k = 0; k + 2 < i_cnt; k += 3) {
                        int a = base + read_idx(k);
                        int b = base + read_idx(k + 1);
                        int c = base + read_idx(k + 2);
                        if (a != b && b != c && c != a) out.tris.push_back({a, b, c});
                    }
                }
            } else {
                for (size_t k = 0; k + 2 < p_cnt; k += 3) {
                    out.tris.push_back({base + static_cast<int>(k), base + static_cast<int>(k + 1), base + static_cast<int>(k + 2)});
                }
            }

            int mat_idx = pr.get("material").as_i(-1);
            if (!mat_assigned && mat_idx >= 0 && mat_idx < static_cast<int>(mats.size())) {
                const auto& jm = mats[mat_idx];
                const auto& pbr = jm.get("pbrMetallicRoughness");
                if (pbr.is_obj()) {
                    const auto& bc = pbr.get("baseColorFactor").arr;
                    if (bc.size() >= 3) out.mat.albedo = {bc[0].as_f(0.8f), bc[1].as_f(0.8f), bc[2].as_f(0.8f)};
                    if (pbr.has("metallicFactor")) out.mat.metallic = pbr.get("metallicFactor").as_f(0.2f);
                    if (pbr.has("roughnessFactor")) out.mat.roughness = pbr.get("roughnessFactor").as_f(0.4f);
                }
                if (jm.has("emissiveFactor") && jm.get("emissiveFactor").arr.size() >= 3) {
                    const auto& ef = jm.get("emissiveFactor").arr;
                    out.mat.emission = {ef[0].as_f(0), ef[1].as_f(0), ef[2].as_f(0)};
                    if (length(out.mat.emission) > 0.01f) out.mat.emission_strength = 1.0f;
                }
                mat_assigned = true;
            }
        }
    };

    bool used_nodes = false;
    for (size_t i = 0; i < nodes.size(); ++i) {
        if (nodes[i].has("mesh")) {
            append_mesh(nodes[i].get("mesh").as_i(-1), node_worlds[i]);
            used_nodes = true;
        }
    }
    if (!used_nodes) {
        for (size_t i = 0; i < meshes.size(); ++i) append_mesh(static_cast<int>(i), Mat4::identity());
    }

    if (out.verts.empty() || out.tris.empty()) {
        throw std::runtime_error("GLB contained no valid triangle geometry: " + path);
    }
    if (weld_for_cad) weld_mesh(out, 1e-4);
    if (out.uvs.size() != out.verts.size()) out.compute_auto_uv("box");
    out.ensure_outward_winding();
    out.recompute_bounds_and_normals();
    return out;
}

inline Mesh import_model_file(const std::string& path, bool weld_for_cad = true) {
    std::string ext = to_lower_ext(path);
    if (ext == ".obj") return import_obj_file(path, weld_for_cad);
    if (ext == ".stl") return import_stl_file(path, weld_for_cad);
    if (ext == ".glb") return import_glb_file(path, weld_for_cad);
    throw std::runtime_error("Unsupported import extension '" + ext + "' (supported: .obj, .stl, .glb)");
}

} // namespace axm

#endif
