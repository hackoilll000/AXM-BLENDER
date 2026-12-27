#ifndef AXM_DSL_HPP
#define AXM_DSL_HPP

#include "cad_ops.hpp"
#include "importers.hpp"
#include "text_svg.hpp"
#include "sdf.hpp"
#include "modifiers_v9.hpp"
#include <string>
#include <vector>
#include <cctype>
#include <stdexcept>
#include <cstdlib>

namespace axm {

enum class TokType {
    IDENT, NUMBER, STRING, LPAREN, RPAREN, LBRACKET, RBRACKET, COMMA, PIPE_GT, END
};

struct Token {
    TokType type;
    std::string text;
    double num = 0.0;
};

class PipeParser {
public:
    explicit PipeParser(const std::string& src) { tokenize(src); }

    Mesh parse_pipeline() {
        Mesh current = parse_primary();
        while (peek().type == TokType::PIPE_GT) {
            advance(); // consume |>
            current = apply_pipe_op(std::move(current));
        }
        return current;
    }

private:
    std::vector<Token> toks;
    size_t pos = 0;

    const Token& peek() const {
        static Token end_tok{TokType::END, "", 0.0};
        return pos < toks.size() ? toks[pos] : end_tok;
    }
    const Token& advance() {
        const Token& t = peek();
        if (pos < toks.size()) pos++;
        return t;
    }
    void expect(TokType tt, const char* msg) {
        if (peek().type != tt) throw std::runtime_error(std::string("DSL syntax error: ") + msg + " near '" + peek().text + "'");
        advance();
    }

    void tokenize(const std::string& src) {
        size_t i = 0;
        while (i < src.size()) {
            char c = src[i];
            if (std::isspace(static_cast<unsigned char>(c))) { i++; continue; }
            if (c == '#') {
                while (i < src.size() && src[i] != '\n') i++;
                continue;
            }
            if (c == '/' && i + 1 < src.size() && src[i + 1] == '/') {
                while (i < src.size() && src[i] != '\n') i++;
                continue;
            }
            if (c == '|' && i + 1 < src.size() && src[i + 1] == '>') {
                toks.push_back({TokType::PIPE_GT, "|>", 0.0}); i += 2; continue;
            }
            if (c == '(') { toks.push_back({TokType::LPAREN, "(", 0.0}); i++; continue; }
            if (c == ')') { toks.push_back({TokType::RPAREN, ")", 0.0}); i++; continue; }
            if (c == '[') { toks.push_back({TokType::LBRACKET, "[", 0.0}); i++; continue; }
            if (c == ']') { toks.push_back({TokType::RBRACKET, "]", 0.0}); i++; continue; }
            if (c == ',') { toks.push_back({TokType::COMMA, ",", 0.0}); i++; continue; }
            if ((c == '+' || c == '-') && i + 1 < src.size() &&
                (std::isalpha(static_cast<unsigned char>(src[i + 1])))) {
                size_t start = i++;
                while (i < src.size() && (std::isalnum(static_cast<unsigned char>(src[i])) || src[i] == '_')) i++;
                toks.push_back({TokType::IDENT, src.substr(start, i - start), 0.0});
                continue;
            }
            if (std::isdigit(static_cast<unsigned char>(c)) ||
                ((c == '-' || c == '+') && i + 1 < src.size() &&
                 (std::isdigit(static_cast<unsigned char>(src[i + 1])) || src[i + 1] == '.'))) {
                size_t start = i++;
                while (i < src.size() && (std::isdigit(static_cast<unsigned char>(src[i])) || src[i] == '.' || src[i] == 'e' || src[i] == 'E')) i++;
                std::string s = src.substr(start, i - start);
                toks.push_back({TokType::NUMBER, s, std::strtod(s.c_str(), nullptr)});
                continue;
            }
            if (c == '"' || c == '\'') {
                char quote = c;
                i++;
                std::string s;
                while (i < src.size() && src[i] != quote) {
                    if (src[i] == '\\' && i + 1 < src.size()) { s += src[i + 1]; i += 2; }
                    else { s += src[i]; i++; }
                }
                if (i >= src.size()) throw std::runtime_error("DSL unterminated string literal");
                i++;
                toks.push_back({TokType::STRING, s, 0.0});
                continue;
            }
            if (std::isalpha(static_cast<unsigned char>(c)) || c == '_') {
                size_t start = i++;
                while (i < src.size() && (std::isalnum(static_cast<unsigned char>(src[i])) || src[i] == '_')) i++;
                toks.push_back({TokType::IDENT, src.substr(start, i - start), 0.0});
                continue;
            }
            throw std::runtime_error(std::string("DSL unexpected character: ") + c);
        }
    }

    float parse_num() {
        const Token& t = peek();
        if (t.type != TokType::NUMBER) throw std::runtime_error("DSL expected number, got '" + t.text + "'");
        advance();
        return static_cast<float>(t.num);
    }

    std::string parse_string() {
        const Token& t = peek();
        if (t.type != TokType::STRING) throw std::runtime_error("DSL expected quoted string, got '" + t.text + "'");
        advance();
        return t.text;
    }

    std::vector<Vec2> parse_points_2d() {
        expect(TokType::LBRACKET, "expected '[' for 2D point list");
        std::vector<Vec2> pts;
        while (peek().type != TokType::RBRACKET && peek().type != TokType::END) {
            expect(TokType::LBRACKET, "expected '[' for 2D point");
            float x = parse_num();
            expect(TokType::COMMA, "expected ',' in 2D point");
            float y = parse_num();
            expect(TokType::RBRACKET, "expected ']' after 2D point");
            pts.push_back({x, y});
            if (peek().type == TokType::COMMA) advance();
            else break;
        }
        expect(TokType::RBRACKET, "expected ']' closing 2D point list");
        return pts;
    }

    std::vector<Vec3> parse_points_3d() {
        expect(TokType::LBRACKET, "expected '[' for 3D point list");
        std::vector<Vec3> pts;
        while (peek().type != TokType::RBRACKET && peek().type != TokType::END) {
            expect(TokType::LBRACKET, "expected '[' for 3D point");
            float x = parse_num();
            expect(TokType::COMMA, "expected ',' in 3D point");
            float y = parse_num();
            expect(TokType::COMMA, "expected ',' in 3D point");
            float z = parse_num();
            expect(TokType::RBRACKET, "expected ']' after 3D point");
            pts.push_back({x, y, z});
            if (peek().type == TokType::COMMA) advance();
            else break;
        }
        expect(TokType::RBRACKET, "expected ']' closing 3D point list");
        return pts;
    }

    std::string parse_selector_arg() {
        const Token& t = peek();
        if (t.type != TokType::IDENT) throw std::runtime_error("DSL expected selector identifier");
        std::string head = advance().text;
        if (peek().type == TokType::LPAREN) {
            advance();
            std::string val = advance().text;
            expect(TokType::RPAREN, "expected ')' after selector value");
            return val;
        }
        return head;
    }

    int parse_edge_mask(const std::string& s) {
        if (s == "top") return 1;
        if (s == "bottom") return 2;
        if (s == "vertical") return 4;
        return 7;
    }

    Mesh parse_primary() {
        if (peek().type == TokType::LPAREN) {
            advance();
            Mesh m = parse_pipeline();
            expect(TokType::RPAREN, "expected ')'");
            return m;
        }
        if (peek().type != TokType::IDENT) {
            throw std::runtime_error("DSL expected primitive name, got '" + peek().text + "'");
        }
        std::string name = advance().text;
        expect(TokType::LPAREN, "expected '(' after primitive");

        if (name == "import") {
            std::string path = parse_string();
            bool weld_cad = true;
            if (peek().type == TokType::COMMA) {
                advance();
                weld_cad = parse_num() > 0.5f;
            }
            expect(TokType::RPAREN, "expected ')' after import");
            return import_model_file(path, weld_cad);
        }

        // v3.0 CAD primitives with point arrays
        if (name == "extrude") {
            auto pts = parse_points_2d();
            float height = 10.0f;
            if (peek().type == TokType::COMMA) { advance(); height = parse_num(); }
            expect(TokType::RPAREN, "expected ')' after extrude");
            return make_extrude(pts, height);
        }
        if (name == "revolve") {
            auto prof = parse_points_2d();
            int segs = 32;
            float angle = 360.0f;
            if (peek().type == TokType::COMMA) { advance(); segs = static_cast<int>(parse_num()); }
            if (peek().type == TokType::COMMA) { advance(); angle = parse_num(); }
            expect(TokType::RPAREN, "expected ')' after revolve");
            return make_revolve(prof, segs, angle);
        }
        if (name == "sweep") {
            float radius = parse_num();
            expect(TokType::COMMA, "expected ',' after sweep radius");
            auto pts = parse_points_3d();
            int segs = 16;
            if (peek().type == TokType::COMMA) { advance(); segs = static_cast<int>(parse_num()); }
            expect(TokType::RPAREN, "expected ')' after sweep");
            return make_sweep(radius, pts, segs);
        }
        if (name == "text") {
            std::string txt = parse_string();
            float depth = 2.5f, bevel = 0.25f;
            if (peek().type == TokType::COMMA) { advance(); depth = parse_num(); }
            if (peek().type == TokType::COMMA) { advance(); bevel = parse_num(); }
            expect(TokType::RPAREN, "expected ')' after text");
            return make_text_3d(txt, depth, bevel);
        }
        if (name == "extrude_svg") {
            std::string p = parse_string();
            float depth = 4.0f, bevel = 0.0f;
            if (peek().type == TokType::COMMA) { advance(); depth = parse_num(); }
            if (peek().type == TokType::COMMA) { advance(); bevel = parse_num(); }
            expect(TokType::RPAREN, "expected ')' after extrude_svg");
            return make_extrude_svg(p, depth, bevel);
        }

        std::vector<float> nums;
        while (peek().type != TokType::RPAREN && peek().type != TokType::END) {
            nums.push_back(parse_num());
            if (peek().type == TokType::COMMA) advance();
            else break;
        }
        expect(TokType::RPAREN, "expected ')'");

        if (name == "box" || name == "cube") {
            float w = nums.size() > 0 ? nums[0] : 20.0f;
            float h = nums.size() > 1 ? nums[1] : w;
            float d = nums.size() > 2 ? nums[2] : w;
            return make_box(w, h, d);
        }
        if (name == "cylinder") {
            float r = nums.size() > 0 ? nums[0] : 5.0f;
            float h = nums.size() > 1 ? nums[1] : 20.0f;
            int segs = nums.size() > 2 ? static_cast<int>(nums[2]) : 32;
            return make_cylinder(r, h, segs);
        }
        if (name == "sphere") {
            float r = nums.size() > 0 ? nums[0] : 10.0f;
            int segs = nums.size() > 1 ? static_cast<int>(nums[1]) : 28;
            int rings = nums.size() > 2 ? static_cast<int>(nums[2]) : std::max(8, segs / 2);
            return make_sphere(r, segs, rings);
        }
        if (name == "cone") {
            float r1 = nums.size() > 0 ? nums[0] : 8.0f;
            float r2 = nums.size() > 1 ? nums[1] : 0.0f;
            float h = nums.size() > 2 ? nums[2] : 16.0f;
            int segs = nums.size() > 3 ? static_cast<int>(nums[3]) : 32;
            return make_cone(r1, r2, h, segs);
        }
        if (name == "torus") {
            float R = nums.size() > 0 ? nums[0] : 12.0f;
            float r = nums.size() > 1 ? nums[1] : 4.0f;
            int maj = nums.size() > 2 ? static_cast<int>(nums[2]) : 32;
            int min_s = nums.size() > 3 ? static_cast<int>(nums[3]) : 16;
            return make_torus(R, r, maj, min_s);
        }
        if (name == "screw") {
            float rad = nums.size() > 0 ? nums[0] : 1.2f;
            float tr = nums.size() > 1 ? nums[1] : 0.25f;
            float pitch = nums.size() > 2 ? nums[2] : 1.2f;
            float turns = nums.size() > 3 ? nums[3] : 2.5f;
            int steps = nums.size() > 4 ? static_cast<int>(nums[4]) : 48;
            int psegs = nums.size() > 5 ? static_cast<int>(nums[5]) : 10;
            return make_screw_profile(rad, tr, pitch, turns, steps, psegs);
        }
        if (name == "bezier_tube") {
            Vec3 p0 = nums.size() >= 3 ? Vec3(nums[0], nums[1], nums[2]) : Vec3(-2, 0, 0);
            Vec3 p1 = nums.size() >= 6 ? Vec3(nums[3], nums[4], nums[5]) : Vec3(-0.7f, 2.5f, 0);
            Vec3 p2 = nums.size() >= 9 ? Vec3(nums[6], nums[7], nums[8]) : Vec3(0.7f, -2.5f, 0);
            Vec3 p3 = nums.size() >= 12 ? Vec3(nums[9], nums[10], nums[11]) : Vec3(2, 0, 0);
            float rad = nums.size() > 12 ? nums[12] : 0.28f;
            int steps = nums.size() > 13 ? static_cast<int>(nums[13]) : 24;
            int segs = nums.size() > 14 ? static_cast<int>(nums[14]) : 12;
            return make_bezier_tube(p0, p1, p2, p3, rad, steps, segs);
        }
        throw std::runtime_error("Unknown primitive: " + name);
    }

    Mesh apply_pipe_op(Mesh m) {
        if (peek().type != TokType::IDENT) {
            throw std::runtime_error("DSL expected pipe operation name");
        }
        std::string op = advance().text;
        expect(TokType::LPAREN, "expected '(' after pipe op");

        if (op == "bevel") {
            float r = parse_num();
            int segs = 3;
            int mask = 7;
            if (peek().type == TokType::COMMA) { advance(); segs = static_cast<int>(parse_num()); }
            if (peek().type == TokType::COMMA) { advance(); mask = parse_edge_mask(parse_selector_arg()); }
            expect(TokType::RPAREN, "expected ')' after bevel");
            return apply_bevel(m, r, segs, mask);
        }
        if (op == "chamfer") {
            float r = parse_num();
            int segs = 1;
            int mask = 7;
            if (peek().type == TokType::COMMA) { advance(); segs = static_cast<int>(parse_num()); }
            if (peek().type == TokType::COMMA) { advance(); mask = parse_edge_mask(parse_selector_arg()); }
            expect(TokType::RPAREN, "expected ')' after chamfer");
            return apply_chamfer(m, r, segs, mask);
        }
        if (op == "shell") {
            float thickness = parse_num();
            std::string face = "top";
            if (peek().type == TokType::COMMA) { advance(); face = parse_selector_arg(); }
            expect(TokType::RPAREN, "expected ')' after shell");
            return apply_shell(m, thickness, face);
        }
        if (op == "hollow") {
            float thickness = parse_num();
            std::string face = "none";
            if (peek().type == TokType::COMMA) { advance(); face = parse_selector_arg(); }
            expect(TokType::RPAREN, "expected ')' after hollow");
            return apply_hollow(m, thickness, face);
        }
        if (op == "subdivide") {
            int levels = 1;
            if (peek().type == TokType::NUMBER) levels = static_cast<int>(parse_num());
            expect(TokType::RPAREN, "expected ')' after subdivide");
            return apply_subdivide(m, levels);
        }
        if (op == "mirror") {
            std::string axis = "x";
            if (peek().type == TokType::IDENT) axis = advance().text;
            expect(TokType::RPAREN, "expected ')' after mirror");
            return apply_mirror(m, axis);
        }
        if (op == "cut") {
            Mesh other = parse_pipeline();
            expect(TokType::RPAREN, "expected ')' after cut");
            return csg_subtract(m, other);
        }
        if (op == "union") {
            Mesh other = parse_pipeline();
            expect(TokType::RPAREN, "expected ')' after union");
            return csg_union(m, other);
        }
        if (op == "intersect") {
            Mesh other = parse_pipeline();
            expect(TokType::RPAREN, "expected ')' after intersect");
            return csg_intersect(m, other);
        }
        if (op == "move") {
            float x = parse_num();
            expect(TokType::COMMA, "expected ',' in move");
            float y = parse_num();
            expect(TokType::COMMA, "expected ',' in move");
            float z = parse_num();
            expect(TokType::RPAREN, "expected ')' after move");
            m.move(x, y, z);
            return m;
        }
        if (op == "rotate") {
            float rx = parse_num();
            expect(TokType::COMMA, "expected ',' in rotate");
            float ry = parse_num();
            expect(TokType::COMMA, "expected ',' in rotate");
            float rz = parse_num();
            expect(TokType::RPAREN, "expected ')' after rotate");
            m.rotate(rx, ry, rz);
            return m;
        }
        if (op == "scale") {
            float sx = parse_num();
            float sy = sx, sz = sx;
            if (peek().type == TokType::COMMA) {
                advance(); sy = parse_num();
                if (peek().type == TokType::COMMA) { advance(); sz = parse_num(); }
            }
            expect(TokType::RPAREN, "expected ')' after scale");
            m.scale(sx, sy, sz);
            return m;
        }
        if (op == "array_linear") {
            int n = static_cast<int>(parse_num());
            expect(TokType::COMMA, "expected ',' in array_linear");
            float dx = parse_num();
            expect(TokType::COMMA, "expected ',' in array_linear");
            float dy = parse_num();
            expect(TokType::COMMA, "expected ',' in array_linear");
            float dz = parse_num();
            expect(TokType::RPAREN, "expected ')' after array_linear");
            return apply_array_linear(m, n, dx, dy, dz);
        }
        if (op == "array_radial") {
            int n = static_cast<int>(parse_num());
            std::string axis = "y";
            if (peek().type == TokType::COMMA) {
                advance();
                axis = advance().text;
            }
            expect(TokType::RPAREN, "expected ')' after array_radial");
            return apply_array_radial(m, n, axis);
        }
        if (op == "ground") {
            expect(TokType::RPAREN, "expected ')' after ground");
            m.ground();
            return m;
        }
        if (op == "material") {
            std::vector<float> v;
            while (peek().type != TokType::RPAREN && peek().type != TokType::END) {
                v.push_back(parse_num());
                if (peek().type == TokType::COMMA) advance();
                else break;
            }
            expect(TokType::RPAREN, "expected ')' after material");
            if (v.size() >= 3) m.mat.albedo = {v[0], v[1], v[2]};
            if (v.size() >= 4) m.mat.metallic = v[3];
            if (v.size() >= 5) m.mat.roughness = v[4];
            if (v.size() >= 6) m.mat.clearcoat = v[5];
            if (v.size() >= 7) m.mat.transmission = v[6];
            if (v.size() >= 8) m.mat.ior = v[7];
            return m;
        }
        if (op == "subsurface") {
            float s = parse_num();
            m.mat.subsurface = std::clamp(s, 0.0f, 1.0f);
            if (peek().type == TokType::COMMA) {
                advance();
                float r = parse_num();
                expect(TokType::COMMA, "expected ',' in subsurface RGB");
                float g = parse_num();
                expect(TokType::COMMA, "expected ',' in subsurface RGB");
                float b = parse_num();
                m.mat.subsurface_color = {r, g, b};
            }
            expect(TokType::RPAREN, "expected ')' after subsurface");
            return m;
        }
        if (op == "fracture") {
            int pieces = 6;
            uint32_t seed = 42u;
            if (peek().type == TokType::NUMBER) pieces = static_cast<int>(parse_num());
            if (peek().type == TokType::COMMA) { advance(); seed = static_cast<uint32_t>(std::max(0.0f, parse_num())); }
            expect(TokType::RPAREN, "expected ')' after fracture");
            return apply_fracture(m, pieces, seed);
        }
        if (op == "auto_uv") {
            std::string mode = "box";
            if (peek().type == TokType::IDENT) mode = advance().text;
            else if (peek().type == TokType::STRING) mode = parse_string();
            expect(TokType::RPAREN, "expected ')' after auto_uv");
            m.compute_auto_uv(mode);
            return m;
        }
        if (op == "sdf_smooth_union") {
            Mesh other = parse_pipeline();
            float k = 2.5f;
            int res = 44;
            if (peek().type == TokType::COMMA) { advance(); k = parse_num(); }
            if (peek().type == TokType::COMMA) { advance(); res = static_cast<int>(parse_num()); }
            expect(TokType::RPAREN, "expected ')' after sdf_smooth_union");
            return sdf_smooth_union(m, other, k, res);
        }
        if (op == "sdf_smooth_sub") {
            Mesh other = parse_pipeline();
            float k = 2.5f;
            int res = 44;
            if (peek().type == TokType::COMMA) { advance(); k = parse_num(); }
            if (peek().type == TokType::COMMA) { advance(); res = static_cast<int>(parse_num()); }
            expect(TokType::RPAREN, "expected ')' after sdf_smooth_sub");
            return sdf_smooth_sub(m, other, k, res);
        }
        if (op == "displace_noise") {
            float sc_n = 0.2f, amp = 2.0f;
            int oct = 4;
            if (peek().type == TokType::NUMBER) sc_n = parse_num();
            if (peek().type == TokType::COMMA) { advance(); amp = parse_num(); }
            if (peek().type == TokType::COMMA) { advance(); oct = static_cast<int>(parse_num()); }
            expect(TokType::RPAREN, "expected ')' after displace_noise");
            return apply_displace_noise(m, sc_n, amp, oct);
        }
        if (op == "solidify") {
            float thick = 0.25f;
            if (peek().type == TokType::NUMBER) thick = parse_num();
            expect(TokType::RPAREN, "expected ')' after solidify");
            return apply_solidify(m, thick);
        }
        if (op == "decimate") {
            float ratio = 0.5f;
            if (peek().type == TokType::NUMBER) ratio = parse_num();
            expect(TokType::RPAREN, "expected ')' after decimate");
            return apply_decimate(m, ratio);
        }
        if (op == "voxel_remesh") {
            int res = 28;
            if (peek().type == TokType::NUMBER) res = static_cast<int>(parse_num());
            expect(TokType::RPAREN, "expected ')' after voxel_remesh");
            return apply_voxel_remesh(m, res);
        }
        if (op == "weighted_normals") {
            expect(TokType::RPAREN, "expected ')' after weighted_normals");
            return apply_weighted_normals(m);
        }
        if (op == "lattice_twist") {
            float deg = 90.0f;
            if (peek().type == TokType::NUMBER) deg = parse_num();
            expect(TokType::RPAREN, "expected ')' after lattice_twist");
            return apply_lattice_twist(m, deg);
        }
        if (op == "lattice_bend") {
            float deg = 45.0f;
            if (peek().type == TokType::NUMBER) deg = parse_num();
            expect(TokType::RPAREN, "expected ')' after lattice_bend");
            return apply_lattice_bend(m, deg);
        }
        if (op == "lattice_taper") {
            float top_s = 0.45f;
            if (peek().type == TokType::NUMBER) top_s = parse_num();
            expect(TokType::RPAREN, "expected ')' after lattice_taper");
            return apply_lattice_taper(m, top_s);
        }
        if (op == "merge_verts") {
            float eps = 1e-4f;
            if (peek().type == TokType::NUMBER) eps = parse_num();
            expect(TokType::RPAREN, "expected ')' after merge_verts");
            return apply_merge_by_distance(m, eps);
        }
        if (op == "extrude_top") {
            float h = 1.0f, inset = 0.85f;
            if (peek().type == TokType::NUMBER) h = parse_num();
            if (peek().type == TokType::COMMA) { advance(); inset = parse_num(); }
            expect(TokType::RPAREN, "expected ')' after extrude_top");
            return apply_extrude_top(m, h, inset);
        }
        if (op == "uv_pack") {
            float pad = 0.02f;
            if (peek().type == TokType::NUMBER) pad = parse_num();
            expect(TokType::RPAREN, "expected ')' after uv_pack");
            return apply_uv_pack_atlas(m, pad);
        }
        throw std::runtime_error("Unknown pipe operation: " + op);
    }
};

inline Mesh eval_pipe_dsl(const std::string& src) {
    PipeParser parser(src);
    return parser.parse_pipeline();
}

} // namespace axm

#endif
