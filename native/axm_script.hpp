#ifndef AXM_SCRIPT_HPP
#define AXM_SCRIPT_HPP

#include <string>
#include <vector>
#include <unordered_map>
#include <stdexcept>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>
#include <iomanip>
#include <unistd.h>
#include <sys/wait.h>

namespace axm {

struct AxmScriptResult {
    std::string mode; // "scene" or "dsl"
    std::string payload;
    bool used_external_axmc = false;
    std::vector<std::string> logs;
};

namespace axm_lang_detail {

inline std::string read_text_file(const std::string& path) {
    FILE* fp = std::fopen(path.c_str(), "rb");
    if (!fp) throw std::runtime_error("Cannot open AXM script file: " + path);
    std::string out;
    char buf[4096];
    size_t n = 0;
    while ((n = std::fread(buf, 1, sizeof(buf), fp)) > 0) out.append(buf, n);
    std::fclose(fp);
    return out;
}

inline bool try_external_axmc(const std::string& path, std::string& out_stdout) {
    const char* env_bin = std::getenv("AXMC_BIN");
    const char* bin = (env_bin && env_bin[0] != '\0') ? env_bin : "axmc";

    int pipe_fd[2];
    if (pipe(pipe_fd) != 0) return false;
    pid_t pid = fork();
    if (pid < 0) {
        close(pipe_fd[0]);
        close(pipe_fd[1]);
        return false;
    }
    if (pid == 0) {
        dup2(pipe_fd[1], STDOUT_FILENO);
        close(pipe_fd[0]);
        close(pipe_fd[1]);
        char* const argv[] = {
            const_cast<char*>(bin),
            const_cast<char*>("run"),
            const_cast<char*>(path.c_str()),
            nullptr
        };
        execvp(bin, argv);
        _exit(127);
    }
    close(pipe_fd[1]);
    out_stdout.clear();
    char buf[4096];
    ssize_t n = 0;
    while ((n = read(pipe_fd[0], buf, sizeof(buf))) > 0) {
        out_stdout.append(buf, static_cast<size_t>(n));
    }
    close(pipe_fd[0]);
    int status = 0;
    waitpid(pid, &status, 0);
    return WIFEXITED(status) && WEXITSTATUS(status) == 0 && !out_stdout.empty();
}

enum class TokKind {
    Eof, Ident, Num, Str,
    Plus, Minus, Star, Slash, Percent,
    Assign, Eq, Neq, Lt, Le, Gt, Ge,
    And, Or, Bang, Dot, DotDot,
    LParen, RParen, LBrace, RBrace, Comma, Semi
};

struct Token {
    TokKind kind = TokKind::Eof;
    std::string text;
    double num = 0.0;
};

inline std::vector<Token> tokenize_axm(const std::string& src) {
    std::vector<Token> toks;
    size_t i = 0, n = src.size();
    while (i < n) {
        char c = src[i];
        if (std::isspace(static_cast<unsigned char>(c))) { ++i; continue; }
        if (c == '#') {
            while (i < n && src[i] != '\n') ++i;
            continue;
        }
        if (c == '/' && i + 1 < n && src[i + 1] == '/') {
            while (i < n && src[i] != '\n') ++i;
            continue;
        }
        if (c == '"') {
            ++i;
            std::string s;
            while (i < n && src[i] != '"') {
                if (src[i] == '\\' && i + 1 < n) {
                    char esc = src[i + 1];
                    if (esc == 'n') s += '\n';
                    else if (esc == 't') s += '\t';
                    else s += esc;
                    i += 2;
                } else {
                    s += src[i++];
                }
            }
            if (i < n && src[i] == '"') ++i;
            toks.push_back({TokKind::Str, s, 0.0});
            continue;
        }
        if (std::isdigit(static_cast<unsigned char>(c)) ||
            (c == '.' && i + 1 < n && std::isdigit(static_cast<unsigned char>(src[i + 1])))) {
            size_t st = i;
            while (i < n && (std::isdigit(static_cast<unsigned char>(src[i])) ||
                             (src[i] == '.' && !(i + 1 < n && src[i + 1] == '.')))) ++i;
            std::string raw = src.substr(st, i - st);
            toks.push_back({TokKind::Num, raw, std::stod(raw)});
            continue;
        }
        if (std::isalpha(static_cast<unsigned char>(c)) || c == '_') {
            size_t st = i;
            while (i < n && (std::isalnum(static_cast<unsigned char>(src[i])) || src[i] == '_')) ++i;
            toks.push_back({TokKind::Ident, src.substr(st, i - st), 0.0});
            continue;
        }
        if (c == '.' && i + 1 < n && src[i + 1] == '.') { toks.push_back({TokKind::DotDot, "..", 0}); i += 2; continue; }
        if (c == '=' && i + 1 < n && src[i + 1] == '=') { toks.push_back({TokKind::Eq, "==", 0}); i += 2; continue; }
        if (c == '!' && i + 1 < n && src[i + 1] == '=') { toks.push_back({TokKind::Neq, "!=", 0}); i += 2; continue; }
        if (c == '<' && i + 1 < n && src[i + 1] == '=') { toks.push_back({TokKind::Le, "<=", 0}); i += 2; continue; }
        if (c == '>' && i + 1 < n && src[i + 1] == '=') { toks.push_back({TokKind::Ge, ">=", 0}); i += 2; continue; }
        if (c == '&' && i + 1 < n && src[i + 1] == '&') { toks.push_back({TokKind::And, "&&", 0}); i += 2; continue; }
        if (c == '|' && i + 1 < n && src[i + 1] == '|') { toks.push_back({TokKind::Or, "||", 0}); i += 2; continue; }

        TokKind single = TokKind::Eof;
        if (c == '+') single = TokKind::Plus;
        else if (c == '-') single = TokKind::Minus;
        else if (c == '*') single = TokKind::Star;
        else if (c == '/') single = TokKind::Slash;
        else if (c == '%') single = TokKind::Percent;
        else if (c == '=') single = TokKind::Assign;
        else if (c == '<') single = TokKind::Lt;
        else if (c == '>') single = TokKind::Gt;
        else if (c == '!') single = TokKind::Bang;
        else if (c == '.') single = TokKind::Dot;
        else if (c == '(') single = TokKind::LParen;
        else if (c == ')') single = TokKind::RParen;
        else if (c == '{') single = TokKind::LBrace;
        else if (c == '}') single = TokKind::RBrace;
        else if (c == ',') single = TokKind::Comma;
        else if (c == ';') single = TokKind::Semi;
        if (single != TokKind::Eof) {
            toks.push_back({single, std::string(1, c), 0.0});
        }
        ++i;
    }
    toks.push_back({TokKind::Eof, "", 0.0});
    return toks;
}

struct Val {
    bool is_str = false;
    double num = 0.0;
    std::string str;

    static Val make_num(double v) { return {false, v, ""}; }
    static Val make_str(const std::string& s) { return {true, 0.0, s}; }

    std::string as_string() const {
        if (is_str) return str;
        if (std::fabs(num - std::round(num)) < 1e-7) {
            return std::to_string(static_cast<long long>(std::llround(num)));
        }
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(4) << num;
        std::string s = ss.str();
        while (s.size() > 1 && s.back() == '0') s.pop_back();
        if (!s.empty() && s.back() == '.') s.pop_back();
        return s;
    }
    bool truthy() const { return is_str ? !str.empty() : (std::fabs(num) > 1e-9); }
};

struct FnDef {
    std::vector<std::string> params;
    size_t body_tok_idx = 0; // points to '{'
};

class BuiltinInterp {
public:
    std::vector<Token> toks;
    size_t pos = 0;
    std::vector<std::unordered_map<std::string, Val>> scopes;
    std::unordered_map<std::string, FnDef> funcs;
    std::string emitted_dsl;
    std::string emitted_scene;
    std::vector<std::string> logs;
    bool returned = false;
    Val ret_val;
    int step_budget = 250000;

    explicit BuiltinInterp(std::vector<Token> t) : toks(std::move(t)) {
        scopes.emplace_back();
        scopes[0]["PI"] = Val::make_num(3.141592653589793);
        scopes[0]["true"] = Val::make_num(1.0);
        scopes[0]["false"] = Val::make_num(0.0);
    }

    const Token& peek() const { return toks[std::min(pos, toks.size() - 1)]; }
    const Token& advance() {
        const Token& t = peek();
        if (pos + 1 < toks.size()) ++pos;
        return t;
    }
    bool match(TokKind k) {
        if (peek().kind == k) { advance(); return true; }
        return false;
    }
    void expect(TokKind k, const char* msg) {
        if (!match(k)) throw std::runtime_error(std::string("AXM script parse error: ") + msg + " near '" + peek().text + "'");
    }

    Val* find_var(const std::string& name) {
        for (int i = static_cast<int>(scopes.size()) - 1; i >= 0; --i) {
            auto it = scopes[static_cast<size_t>(i)].find(name);
            if (it != scopes[static_cast<size_t>(i)].end()) return &it->second;
        }
        return nullptr;
    }

    Val eval_expr() { return eval_or(); }

    Val eval_or() {
        Val v = eval_and();
        while (match(TokKind::Or)) {
            Val r = eval_and();
            v = Val::make_num((v.truthy() || r.truthy()) ? 1.0 : 0.0);
        }
        return v;
    }
    Val eval_and() {
        Val v = eval_eq();
        while (match(TokKind::And)) {
            Val r = eval_eq();
            v = Val::make_num((v.truthy() && r.truthy()) ? 1.0 : 0.0);
        }
        return v;
    }
    Val eval_eq() {
        Val v = eval_cmp();
        while (peek().kind == TokKind::Eq || peek().kind == TokKind::Neq) {
            TokKind k = advance().kind;
            Val r = eval_cmp();
            bool eq = (v.is_str || r.is_str) ? (v.as_string() == r.as_string()) : (std::fabs(v.num - r.num) < 1e-7);
            v = Val::make_num((k == TokKind::Eq ? eq : !eq) ? 1.0 : 0.0);
        }
        return v;
    }
    Val eval_cmp() {
        Val v = eval_add();
        while (peek().kind == TokKind::Lt || peek().kind == TokKind::Le ||
               peek().kind == TokKind::Gt || peek().kind == TokKind::Ge) {
            TokKind k = advance().kind;
            Val r = eval_add();
            bool res = false;
            if (k == TokKind::Lt) res = v.num < r.num;
            else if (k == TokKind::Le) res = v.num <= r.num;
            else if (k == TokKind::Gt) res = v.num > r.num;
            else res = v.num >= r.num;
            v = Val::make_num(res ? 1.0 : 0.0);
        }
        return v;
    }
    Val eval_add() {
        Val v = eval_mul();
        while (peek().kind == TokKind::Plus || peek().kind == TokKind::Minus) {
            TokKind k = advance().kind;
            Val r = eval_mul();
            if (k == TokKind::Plus && (v.is_str || r.is_str)) {
                v = Val::make_str(v.as_string() + r.as_string());
            } else if (k == TokKind::Plus) {
                v = Val::make_num(v.num + r.num);
            } else {
                v = Val::make_num(v.num - r.num);
            }
        }
        return v;
    }
    Val eval_mul() {
        Val v = eval_unary();
        while (peek().kind == TokKind::Star || peek().kind == TokKind::Slash || peek().kind == TokKind::Percent) {
            TokKind k = advance().kind;
            Val r = eval_unary();
            if (k == TokKind::Star) v = Val::make_num(v.num * r.num);
            else if (k == TokKind::Slash) v = Val::make_num(std::fabs(r.num) < 1e-12 ? 0.0 : (v.num / r.num));
            else v = Val::make_num(static_cast<double>(static_cast<long long>(v.num) % std::max(1LL, static_cast<long long>(r.num))));
        }
        return v;
    }
    Val eval_unary() {
        if (match(TokKind::Minus)) return Val::make_num(-eval_unary().num);
        if (match(TokKind::Plus)) return eval_unary();
        if (match(TokKind::Bang)) return Val::make_num(eval_unary().truthy() ? 0.0 : 1.0);
        return eval_primary();
    }

    Val call_func(const std::string& fn, const std::vector<Val>& args) {
        auto argn = [&](size_t i, double def = 0.0) { return i < args.size() ? args[i].num : def; };
        auto args_s = [&](size_t i) { return i < args.size() ? args[i].as_string() : std::string(); };

        if (fn == "sin") return Val::make_num(std::sin(argn(0)));
        if (fn == "cos") return Val::make_num(std::cos(argn(0)));
        if (fn == "tan") return Val::make_num(std::tan(argn(0)));
        if (fn == "sqrt") return Val::make_num(std::sqrt(std::max(0.0, argn(0))));
        if (fn == "abs") return Val::make_num(std::fabs(argn(0)));
        if (fn == "floor") return Val::make_num(std::floor(argn(0)));
        if (fn == "ceil") return Val::make_num(std::ceil(argn(0)));
        if (fn == "round") return Val::make_num(std::round(argn(0)));
        if (fn == "pow") return Val::make_num(std::pow(argn(0), argn(1, 1.0)));
        if (fn == "min") return Val::make_num(std::min(argn(0), argn(1)));
        if (fn == "max") return Val::make_num(std::max(argn(0), argn(1)));
        if (fn == "str") return Val::make_str(args_s(0));
        if (fn == "int") return Val::make_num(static_cast<double>(static_cast<long long>(argn(0))));
        if (fn == "float") return Val::make_num(argn(0));
        if (fn == "emit_dsl") {
            std::string s = args_s(0);
            if (!emitted_dsl.empty() && !s.empty() && s.rfind("|>", 0) != 0) emitted_dsl += " ";
            emitted_dsl += s;
            return Val::make_str(s);
        }
        if (fn == "emit_scene") {
            emitted_scene = args_s(0);
            return Val::make_str(emitted_scene);
        }
        if (fn == "print" || fn == "println" || fn == "io.print") {
            std::string line;
            for (size_t i = 0; i < args.size(); ++i) {
                if (i) line += " ";
                line += args[i].as_string();
            }
            logs.push_back(line);
            return Val::make_str(line);
        }

        auto fit = funcs.find(fn);
        if (fit != funcs.end()) {
            size_t saved_pos = pos;
            bool saved_ret = returned;
            Val saved_rval = ret_val;
            scopes.emplace_back();
            for (size_t i = 0; i < fit->second.params.size(); ++i) {
                scopes.back()[fit->second.params[i]] = (i < args.size()) ? args[i] : Val::make_num(0.0);
            }
            pos = fit->second.body_tok_idx;
            returned = false;
            exec_block();
            Val res = ret_val;
            scopes.pop_back();
            pos = saved_pos;
            returned = saved_ret;
            ret_val = saved_rval;
            return res;
        }
        throw std::runtime_error("Unknown AXM function: " + fn);
    }

    Val eval_primary() {
        if (match(TokKind::LParen)) {
            Val v = eval_expr();
            expect(TokKind::RParen, "expected ')'");
            return v;
        }
        if (peek().kind == TokKind::Num) return Val::make_num(advance().num);
        if (peek().kind == TokKind::Str) return Val::make_str(advance().text);
        if (peek().kind == TokKind::Ident) {
            std::string id = advance().text;
            while (match(TokKind::Dot)) {
                id += "." + advance().text;
            }
            if (match(TokKind::LParen)) {
                std::vector<Val> args;
                if (peek().kind != TokKind::RParen) {
                    do { args.push_back(eval_expr()); } while (match(TokKind::Comma));
                }
                expect(TokKind::RParen, "expected ')'");
                return call_func(id, args);
            }
            Val* vp = find_var(id);
            if (!vp) throw std::runtime_error("Undefined AXM variable: " + id);
            return *vp;
        }
        throw std::runtime_error("Unexpected token in AXM expression: '" + peek().text + "'");
    }

    void skip_block() {
        expect(TokKind::LBrace, "expected '{'");
        int depth = 1;
        while (depth > 0 && peek().kind != TokKind::Eof) {
            if (peek().kind == TokKind::LBrace) ++depth;
            else if (peek().kind == TokKind::RBrace) --depth;
            advance();
        }
    }

    void exec_block() {
        expect(TokKind::LBrace, "expected '{'");
        scopes.emplace_back();
        while (peek().kind != TokKind::RBrace && peek().kind != TokKind::Eof && !returned) {
            exec_stmt();
        }
        scopes.pop_back();
        expect(TokKind::RBrace, "expected '}'");
    }

    void exec_stmt() {
        if (--step_budget <= 0) throw std::runtime_error("AXM script execution step limit exceeded");
        if (match(TokKind::Semi)) return;

        if (peek().kind == TokKind::LBrace) {
            exec_block();
            return;
        }

        if (peek().kind == TokKind::Ident && peek().text == "fn") {
            advance();
            std::string name = advance().text;
            expect(TokKind::LParen, "expected '('");
            FnDef fd;
            if (peek().kind != TokKind::RParen) {
                do {
                    fd.params.push_back(advance().text);
                } while (match(TokKind::Comma));
            }
            expect(TokKind::RParen, "expected ')'");
            fd.body_tok_idx = pos;
            skip_block();
            funcs[name] = std::move(fd);
            return;
        }

        if (peek().kind == TokKind::Ident && peek().text == "let") {
            advance();
            if (peek().kind == TokKind::Ident && peek().text == "mut") advance();
            std::string name = advance().text;
            Val v = Val::make_num(0.0);
            if (match(TokKind::Assign)) v = eval_expr();
            match(TokKind::Semi);
            scopes.back()[name] = v;
            return;
        }

        if (peek().kind == TokKind::Ident && peek().text == "return") {
            advance();
            ret_val = (peek().kind == TokKind::Semi || peek().kind == TokKind::RBrace) ? Val::make_num(0.0) : eval_expr();
            match(TokKind::Semi);
            returned = true;
            return;
        }

        if (peek().kind == TokKind::Ident && peek().text == "if") {
            advance();
            Val cond = eval_expr();
            if (cond.truthy()) {
                exec_block();
                while (peek().kind == TokKind::Ident && peek().text == "else") {
                    advance();
                    if (peek().kind == TokKind::Ident && peek().text == "if") {
                        advance();
                        (void)eval_expr();
                        skip_block();
                    } else {
                        skip_block();
                    }
                }
            } else {
                skip_block();
                if (peek().kind == TokKind::Ident && peek().text == "else") {
                    advance();
                    if (peek().kind == TokKind::Ident && peek().text == "if") exec_stmt();
                    else exec_block();
                }
            }
            return;
        }

        if (peek().kind == TokKind::Ident && peek().text == "for") {
            advance();
            std::string var = advance().text;
            if (peek().kind == TokKind::Ident && peek().text == "in") advance();
            int start_i = static_cast<int>(std::llround(eval_expr().num));
            expect(TokKind::DotDot, "expected '..' in for-range");
            int end_i = static_cast<int>(std::llround(eval_expr().num));
            size_t body_pos = pos;
            for (int v = start_i; v < end_i && !returned; ++v) {
                pos = body_pos;
                scopes.emplace_back();
                scopes.back()[var] = Val::make_num(static_cast<double>(v));
                exec_block();
                scopes.pop_back();
            }
            if (!returned) {
                pos = body_pos;
                skip_block();
            }
            return;
        }

        if (peek().kind == TokKind::Ident && peek().text == "while") {
            advance();
            size_t cond_pos = pos;
            while (!returned) {
                pos = cond_pos;
                Val c = eval_expr();
                if (!c.truthy()) {
                    skip_block();
                    break;
                }
                exec_block();
            }
            return;
        }

        // Assignment or expression statement
        if (peek().kind == TokKind::Ident && pos + 1 < toks.size() && toks[pos + 1].kind == TokKind::Assign) {
            std::string name = advance().text;
            advance(); // '='
            Val v = eval_expr();
            match(TokKind::Semi);
            if (Val* vp = find_var(name)) *vp = v;
            else scopes.back()[name] = v;
            return;
        }

        (void)eval_expr();
        match(TokKind::Semi);
    }

    void run() {
        while (peek().kind != TokKind::Eof && !returned) {
            exec_stmt();
        }
    }
};

} // namespace axm_lang_detail

inline AxmScriptResult execute_axm_script(const std::string& path) {
    AxmScriptResult res;
    std::string ext_out;
    if (axm_lang_detail::try_external_axmc(path, ext_out)) {
        size_t first = ext_out.find_first_not_of(" \t\r\n");
        std::string trimmed = (first == std::string::npos) ? "" : ext_out.substr(first);
        res.used_external_axmc = true;
        res.mode = (!trimmed.empty() && trimmed[0] == '{') ? "scene" : "dsl";
        res.payload = trimmed;
        return res;
    }

    std::string src = axm_lang_detail::read_text_file(path);
    auto toks = axm_lang_detail::tokenize_axm(src);
    axm_lang_detail::BuiltinInterp interp(std::move(toks));
    interp.run();
    res.logs = interp.logs;

    if (!interp.emitted_scene.empty()) {
        res.mode = "scene";
        res.payload = interp.emitted_scene;
    } else if (!interp.emitted_dsl.empty()) {
        res.mode = "dsl";
        res.payload = interp.emitted_dsl;
    } else if (!interp.logs.empty()) {
        std::string joined;
        for (const auto& l : interp.logs) joined += l + "\n";
        size_t first = joined.find_first_not_of(" \t\r\n");
        std::string trimmed = (first == std::string::npos) ? "" : joined.substr(first);
        res.mode = (!trimmed.empty() && trimmed[0] == '{') ? "scene" : "dsl";
        res.payload = trimmed;
    } else {
        throw std::runtime_error("AXM script produced no emit_dsl(...), emit_scene(...), or print(...) output");
    }
    return res;
}

} // namespace axm

#endif
