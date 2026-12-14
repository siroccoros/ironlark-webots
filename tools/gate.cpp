// Ironlark-Webots C++20 Zero-Regression Gate (bin/webots-gate).
// Zero Python, zero external dependencies. Sub-second fast gate + optional --runtime probe + --ratchet.
//
// Enforces:
//   1. Direct ELF64 analysis of bin/webots-bin, lib/webots/libode.so, lib/controller/libController.so:
//      exact byte ceilings, .text / .eh_frame / .rela.dyn ceilings, exported dynamic symbol ceilings,
//      DT_NEEDED count ceilings, and forbidden shared library denylist (libQt6WebSockets, libGLU, etc.).
//   2. Multi-threaded static boundary scan over src/webots/ & tools/build.py:
//      forbids WbTelemetry, WbTcpServer, WbRobotWindow, WbHttpReply, GL/glu.h, -rdynamic, etc.
//   3. include/controller/c/webots/inproc.h ABI v2 contract verification.
//   4. Runtime headless probe (--runtime or default): boots probe.wbt with probe_ctrl.wbplugin.so
//      under IRONLARK_NO_WINDOW=1 (multi-sample), verifies zero child controller processes,
//      ABI v2 load, cold world-load latency (ms), per-step latency (us), total process CPU time (ms),
//      peak PSS (KB), hardware GPU VRAM (KB, when available), threads, and FDs.
//   5. One-way --ratchet mode (inspired by vercel-labs/fx): tightens budgets.json only downward,
//      refusing to loosen any ceiling or lower any floor.

#include <dirent.h>
#include <dlfcn.h>
#include <elf.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <variant>
#include <vector>

namespace fs = std::filesystem;

namespace {

  // ============================================================================
  // Minimal zero-dependency JSON parser + writer
  // ============================================================================

  struct JVal;
  using JObj = std::map<std::string, JVal>;
  using JArr = std::vector<JVal>;

  struct JVal {
    std::variant<std::nullptr_t, bool, double, std::string, JArr, JObj> v;
    JVal() : v(nullptr) {}
    JVal(std::nullptr_t) : v(nullptr) {}
    JVal(bool b) : v(b) {}
    JVal(int64_t i) : v(static_cast<double>(i)) {}
    JVal(double d) : v(d) {}
    JVal(std::string s) : v(std::move(s)) {}
    JVal(JArr a) : v(std::move(a)) {}
    JVal(JObj o) : v(std::move(o)) {}

    bool is_num() const { return std::holds_alternative<double>(v); }
    bool is_bool() const { return std::holds_alternative<bool>(v); }
    bool is_str() const { return std::holds_alternative<std::string>(v); }
    bool is_arr() const { return std::holds_alternative<JArr>(v); }
    bool is_obj() const { return std::holds_alternative<JObj>(v); }
    double num() const { return std::get<double>(v); }
    int64_t i64() const { return static_cast<int64_t>(std::llround(std::get<double>(v))); }
    bool b() const { return std::get<bool>(v); }
    const std::string &str() const { return std::get<std::string>(v); }
    const JArr &arr() const { return std::get<JArr>(v); }
    const JObj &obj() const { return std::get<JObj>(v); }
    JObj &obj_mut() { return std::get<JObj>(v); }
    bool has(const std::string &k) const { return is_obj() && obj().count(k) > 0; }
    const JVal &at(const std::string &k) const { return obj().at(k); }
  };

  class JParser {
  public:
    explicit JParser(std::string_view s) : s_(s) {}
    JVal parse() {
      ws();
      JVal r = val();
      ws();
      if (p_ != s_.size())
        throw std::runtime_error("trailing JSON garbage");
      return r;
    }

  private:
    std::string_view s_;
    size_t p_ = 0;
    void ws() {
      while (p_ < s_.size() && (s_[p_] == ' ' || s_[p_] == '\t' || s_[p_] == '\n' || s_[p_] == '\r'))
        ++p_;
    }
    char peek() const {
      if (p_ >= s_.size())
        throw std::runtime_error("JSON EOF");
      return s_[p_];
    }
    char get() {
      char c = peek();
      ++p_;
      return c;
    }
    bool lit(const char *t) {
      size_t n = std::strlen(t);
      if (s_.substr(p_, n) == t) {
        p_ += n;
        return true;
      }
      return false;
    }
    JVal val() {
      ws();
      char c = peek();
      if (c == '{')
        return obj();
      if (c == '[')
        return arr();
      if (c == '"')
        return JVal(str());
      if (c == 't' && lit("true"))
        return JVal(true);
      if (c == 'f' && lit("false"))
        return JVal(false);
      if (c == 'n' && lit("null"))
        return JVal(nullptr);
      if (c == '-' || (c >= '0' && c <= '9'))
        return num();
      throw std::runtime_error("bad JSON value");
    }
    std::string str() {
      if (get() != '"')
        throw std::runtime_error("expected '\"'");
      std::string out;
      while (p_ < s_.size()) {
        char c = get();
        if (c == '"')
          return out;
        if (c == '\\') {
          char e = get();
          switch (e) {
            case '"':
              out.push_back('"');
              break;
            case '\\':
              out.push_back('\\');
              break;
            case '/':
              out.push_back('/');
              break;
            case 'n':
              out.push_back('\n');
              break;
            case 'r':
              out.push_back('\r');
              break;
            case 't':
              out.push_back('\t');
              break;
            default:
              out.push_back(e);
              break;
          }
        } else {
          out.push_back(c);
        }
      }
      throw std::runtime_error("unterminated string");
    }
    JVal num() {
      size_t st = p_;
      if (p_ < s_.size() && s_[p_] == '-')
        ++p_;
      while (p_ < s_.size() && s_[p_] >= '0' && s_[p_] <= '9')
        ++p_;
      if (p_ < s_.size() && s_[p_] == '.') {
        ++p_;
        while (p_ < s_.size() && s_[p_] >= '0' && s_[p_] <= '9')
          ++p_;
      }
      if (p_ < s_.size() && (s_[p_] == 'e' || s_[p_] == 'E')) {
        ++p_;
        if (p_ < s_.size() && (s_[p_] == '+' || s_[p_] == '-'))
          ++p_;
        while (p_ < s_.size() && s_[p_] >= '0' && s_[p_] <= '9')
          ++p_;
      }
      std::string tok(s_.substr(st, p_ - st));
      return JVal(std::strtod(tok.c_str(), nullptr));
    }
    JVal arr() {
      get();
      JArr a;
      ws();
      if (peek() == ']') {
        get();
        return JVal(std::move(a));
      }
      for (;;) {
        a.push_back(val());
        ws();
        char c = get();
        if (c == ']')
          break;
        if (c != ',')
          throw std::runtime_error("expected ',' or ']'");
      }
      return JVal(std::move(a));
    }
    JVal obj() {
      get();
      JObj o;
      ws();
      if (peek() == '}') {
        get();
        return JVal(std::move(o));
      }
      for (;;) {
        ws();
        std::string k = str();
        ws();
        if (get() != ':')
          throw std::runtime_error("expected ':'");
        o.emplace(std::move(k), val());
        ws();
        char c = get();
        if (c == '}')
          break;
        if (c != ',')
          throw std::runtime_error("expected ',' or '}'");
      }
      return JVal(std::move(o));
    }
  };

  void dump_esc(std::string &out, std::string_view s) {
    out.push_back('"');
    for (char c : s) {
      if (c == '"' || c == '\\')
        out.push_back('\\');
      out.push_back(c);
    }
    out.push_back('"');
  }

  void dump_jval(const JVal &v, std::string &out, int depth = 0) {
    if (std::holds_alternative<std::nullptr_t>(v.v)) {
      out += "null";
      return;
    }
    if (v.is_bool()) {
      out += v.b() ? "true" : "false";
      return;
    }
    if (v.is_num()) {
      double d = v.num();
      char buf[64];
      if (std::floor(d) == d && std::abs(d) < 1e15) {
        std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(std::llround(d)));
      } else {
        std::snprintf(buf, sizeof(buf), "%.3f", d);
        char *dot = std::strchr(buf, '.');
        if (dot) {
          char *end = buf + std::strlen(buf) - 1;
          while (end > dot + 1 && *end == '0')
            *end-- = '\0';
        }
      }
      out += buf;
      return;
    }
    if (v.is_str()) {
      dump_esc(out, v.str());
      return;
    }
    if (v.is_arr()) {
      const auto &a = v.arr();
      out.push_back('[');
      for (size_t i = 0; i < a.size(); ++i) {
        if (i)
          out += ", ";
        dump_jval(a[i], out, depth + 1);
      }
      out.push_back(']');
      return;
    }
    const auto &o = v.obj();
    out += "{\n";
    size_t idx = 0;
    for (const auto &[k, val] : o) {
      out.append(static_cast<size_t>((depth + 1) * 2), ' ');
      dump_esc(out, k);
      out += ": ";
      dump_jval(val, out, depth + 1);
      if (++idx < o.size())
        out.push_back(',');
      out.push_back('\n');
    }
    out.append(static_cast<size_t>(depth * 2), ' ');
    out.push_back('}');
  }

  std::string read_file(const fs::path &p) {
    FILE *fp = std::fopen(p.c_str(), "rb");
    if (!fp)
      return {};
    std::string out;
    if (std::fseek(fp, 0, SEEK_END) == 0) {
      long sz = std::ftell(fp);
      if (sz > 0) {
        std::rewind(fp);
        out.resize(static_cast<size_t>(sz));
        size_t n = std::fread(out.data(), 1, out.size(), fp);
        out.resize(n);
        std::fclose(fp);
        return out;
      }
      std::rewind(fp);
    }
    // Virtual files (e.g. /proc/*) report size 0 on SEEK_END: stream directly.
    char buf[8192];
    for (;;) {
      size_t n = std::fread(buf, 1, sizeof(buf), fp);
      if (n == 0)
        break;
      out.append(buf, n);
    }
    std::fclose(fp);
    return out;
  }

  // ============================================================================
  // Direct ELF64 Inspector (zero readelf/nm/ldd subprocesses)
  // ============================================================================

  struct ElfMetrics {
    bool ok = false;
    std::string error;
    int64_t file_bytes = 0;
    int64_t text_bytes = 0;
    int64_t rodata_bytes = 0;
    int64_t eh_frame_bytes = 0;
    int64_t rela_dyn_bytes = 0;
    int64_t exported_dynsyms = 0;
    std::vector<std::string> dt_needed;
    std::vector<std::string> leak_hits;
  };

  std::string builder_home_prefix() {
    const char *h = std::getenv("HOME");
    if (!h || !*h)
      return {};
    std::string s(h);
    while (s.size() > 1 && s.back() == '/')
      s.pop_back();
    if (s.rfind("/home/", 0) == 0 || s.rfind("/Users/", 0) == 0)
      return s;
    return {};
  }

  std::vector<std::string> scan_bytes_for_leaks(std::string_view raw, const std::string &home_prefix) {
    std::vector<std::string> hits;
    auto is_ident = [](unsigned char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_'; };
    auto is_alnum = [](unsigned char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'); };
    auto check_needle = [&](const std::string &needle, const char *tag, bool word_boundary, size_t min_alnum_after) {
      if (needle.empty())
        return;
      size_t pos = 0;
      while ((pos = raw.find(needle, pos)) != std::string_view::npos) {
        bool ok_left = !word_boundary || pos == 0 || !is_ident(static_cast<unsigned char>(raw[pos - 1]));
        size_t after = pos + needle.size();
        size_t alnum_cnt = 0;
        while (after + alnum_cnt < raw.size() && alnum_cnt < min_alnum_after &&
               is_alnum(static_cast<unsigned char>(raw[after + alnum_cnt]))) {
          ++alnum_cnt;
        }
        if (ok_left && alnum_cnt >= min_alnum_after) {
          hits.push_back(std::string(tag) + " (" + needle + ")");
          return;
        }
        pos += needle.size();
      }
    };
    if (!home_prefix.empty())
      check_needle(home_prefix + "/", "builder-home-path", false, 0);
    // Secret prefixes (split so gate.cpp itself contains zero literal matches)
    check_needle(std::string("gh") + "p_", "secret-prefix", true, 10);
    check_needle(std::string("github_") + "pat_", "secret-prefix", true, 10);
    check_needle(std::string("AIza") + "Sy", "secret-prefix", true, 10);
    check_needle(std::string("sk-") + "ant-", "secret-prefix", true, 10);
    check_needle(std::string("-----BEGIN OPENSSH ") + "PRIVATE KEY-----", "private-key", false, 0);
    return hits;
  }

  ElfMetrics inspect_elf64_bytes(std::string_view raw, const std::string &label, const std::string &home_prefix) {
    ElfMetrics m;
    if (raw.size() < sizeof(Elf64_Ehdr)) {
      m.error = "missing or truncated ELF: " + label;
      return m;
    }
    m.file_bytes = static_cast<int64_t>(raw.size());
    m.leak_hits = scan_bytes_for_leaks(raw, home_prefix);
    const auto *bytes = reinterpret_cast<const uint8_t *>(raw.data());
    const auto *eh = reinterpret_cast<const Elf64_Ehdr *>(bytes);
    if (std::memcmp(eh->e_ident, ELFMAG, SELFMAG) != 0 || eh->e_ident[EI_CLASS] != ELFCLASS64) {
      m.error = "not an ELF64 file: " + label;
      return m;
    }
    if (eh->e_shoff == 0 || eh->e_shnum == 0 || eh->e_shentsize < sizeof(Elf64_Shdr) ||
        eh->e_shoff > raw.size() ||
        static_cast<uint64_t>(eh->e_shnum) * eh->e_shentsize > raw.size() - eh->e_shoff ||
        eh->e_shstrndx >= eh->e_shnum) {
      m.error = "invalid section table: " + label;
      return m;
    }
    auto shdr = [&](uint16_t i) -> const Elf64_Shdr * {
      return reinterpret_cast<const Elf64_Shdr *>(bytes + eh->e_shoff + static_cast<size_t>(i) * eh->e_shentsize);
    };
    const Elf64_Shdr *shstr = shdr(eh->e_shstrndx);
    if (shstr->sh_offset > raw.size() || shstr->sh_size > raw.size() - shstr->sh_offset) {
      m.error = "corrupt shstrtab";
      return m;
    }
    const char *shstrtab = reinterpret_cast<const char *>(bytes + shstr->sh_offset);

    const Elf64_Shdr *dynsym_sec = nullptr;
    const Elf64_Shdr *dynstr_sec = nullptr;
    const Elf64_Shdr *dynamic_sec = nullptr;

    for (uint16_t i = 0; i < eh->e_shnum; ++i) {
      const Elf64_Shdr *s = shdr(i);
      if (s->sh_name >= shstr->sh_size)
        continue;
      std::string_view name(shstrtab + s->sh_name);
      if (name == ".text")
        m.text_bytes = static_cast<int64_t>(s->sh_size);
      else if (name == ".rodata")
        m.rodata_bytes = static_cast<int64_t>(s->sh_size);
      else if (name == ".eh_frame" || name == ".eh_frame_hdr" || name == ".gcc_except_table")
        m.eh_frame_bytes += static_cast<int64_t>(s->sh_size);
      else if (name == ".rela.dyn" || name == ".relr.dyn")
        m.rela_dyn_bytes += static_cast<int64_t>(s->sh_size);
      if (s->sh_type == SHT_DYNSYM)
        dynsym_sec = s;
      else if (s->sh_type == SHT_DYNAMIC)
        dynamic_sec = s;
    }

    if (dynsym_sec && dynsym_sec->sh_offset <= raw.size() && dynsym_sec->sh_size <= raw.size() - dynsym_sec->sh_offset &&
        dynsym_sec->sh_entsize >= sizeof(Elf64_Sym)) {
      size_t n = dynsym_sec->sh_size / dynsym_sec->sh_entsize;
      for (size_t i = 0; i < n; ++i) {
        const auto *sym = reinterpret_cast<const Elf64_Sym *>(bytes + dynsym_sec->sh_offset + i * dynsym_sec->sh_entsize);
        uint8_t bind = ELF64_ST_BIND(sym->st_info);
        if (sym->st_shndx != SHN_UNDEF && (bind == STB_GLOBAL || bind == STB_WEAK)) {
          ++m.exported_dynsyms;
        }
      }
    }

    if (dynamic_sec && dynamic_sec->sh_link < eh->e_shnum) {
      dynstr_sec = shdr(static_cast<uint16_t>(dynamic_sec->sh_link));
    }
    if (dynamic_sec && dynstr_sec && dynamic_sec->sh_offset <= raw.size() &&
        dynamic_sec->sh_size <= raw.size() - dynamic_sec->sh_offset && dynstr_sec->sh_offset <= raw.size() &&
        dynstr_sec->sh_size <= raw.size() - dynstr_sec->sh_offset) {
      const char *dynstr = reinterpret_cast<const char *>(bytes + dynstr_sec->sh_offset);
      size_t n = dynamic_sec->sh_size / sizeof(Elf64_Dyn);
      const auto *dyns = reinterpret_cast<const Elf64_Dyn *>(bytes + dynamic_sec->sh_offset);
      for (size_t i = 0; i < n; ++i) {
        if (dyns[i].d_tag == DT_NEEDED && dyns[i].d_un.d_val < dynstr_sec->sh_size) {
          m.dt_needed.emplace_back(dynstr + dyns[i].d_un.d_val);
        }
      }
    }
    m.ok = true;
    return m;
  }

  ElfMetrics inspect_elf64(const fs::path &path, const std::string &home_prefix) {
    std::string raw = read_file(path);
    return inspect_elf64_bytes(raw, path.string(), home_prefix);
  }

  // ============================================================================
  // Comment-Stripping Static Scanner + Size Ledger + Post-GC Linker Map Blame
  // ============================================================================

  std::string strip_c_comments(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    enum State { Code, LineCom, BlockCom, Str, Chr };
    State st = Code;
    for (size_t i = 0; i < s.size(); ++i) {
      char c = s[i];
      char nx = (i + 1 < s.size()) ? s[i + 1] : '\0';
      if (st == Code) {
        if (c == '/' && nx == '/') {
          st = LineCom;
          ++i;
        } else if (c == '/' && nx == '*') {
          st = BlockCom;
          ++i;
        } else if (c == '"') {
          st = Str;
          out.push_back(c);
        } else if (c == '\'') {
          st = Chr;
          out.push_back(c);
        } else {
          out.push_back(c);
        }
      } else if (st == LineCom) {
        if (c == '\n') {
          st = Code;
          out.push_back('\n');
        }
      } else if (st == BlockCom) {
        if (c == '*' && nx == '/') {
          st = Code;
          out.push_back(' ');
          ++i;
        } else if (c == '\n') {
          out.push_back('\n');
        }
      } else if (st == Str) {
        out.push_back(c);
        if (c == '\\' && i + 1 < s.size()) {
          out.push_back(s[++i]);
        } else if (c == '"') {
          st = Code;
        }
      } else if (st == Chr) {
        out.push_back(c);
        if (c == '\\' && i + 1 < s.size()) {
          out.push_back(s[++i]);
        } else if (c == '\'') {
          st = Code;
        }
      }
    }
    return out;
  }

  std::string strip_hash_comments(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    bool in_sq = false, in_dq = false, in_com = false;
    for (size_t i = 0; i < s.size(); ++i) {
      char c = s[i];
      if (in_com) {
        if (c == '\n') {
          in_com = false;
          out.push_back('\n');
        }
        continue;
      }
      if (in_dq) {
        out.push_back(c);
        if (c == '\\' && i + 1 < s.size())
          out.push_back(s[++i]);
        else if (c == '"')
          in_dq = false;
      } else if (in_sq) {
        out.push_back(c);
        if (c == '\\' && i + 1 < s.size())
          out.push_back(s[++i]);
        else if (c == '\'')
          in_sq = false;
      } else {
        if (c == '#') {
          in_com = true;
        } else if (c == '"') {
          in_dq = true;
          out.push_back(c);
        } else if (c == '\'') {
          in_sq = true;
          out.push_back(c);
        } else {
          out.push_back(c);
        }
      }
    }
    return out;
  }

  std::map<std::string, int64_t> parse_size_ledger(const fs::path &p) {
    std::map<std::string, int64_t> extra;
    std::string raw = read_file(p);
    std::istringstream iss(raw);
    std::string line;
    while (std::getline(iss, line)) {
      auto hash = line.find('#');
      if (hash != std::string::npos)
        line.resize(hash);
      size_t st = line.find_first_not_of(" \t\r\n");
      if (st == std::string::npos)
        continue;
      std::istringstream ls(line.substr(st));
      std::string bin, delta;
      if (!(ls >> bin >> delta))
        continue;
      int64_t val = std::strtoll(delta.c_str(), nullptr, 10);
      if (val > 0)
        extra[bin] += val;
    }
    return extra;
  }

  // Parse post-GC, post-ICF demangled symbol sizes from lld --Map file (zero subprocesses).
  std::map<std::string, int64_t> parse_lld_map_syms(const fs::path &map_path) {
    std::map<std::string, int64_t> syms;
    std::string raw = read_file(map_path);
    if (raw.empty())
      return syms;
    std::istringstream iss(raw);
    std::string line;
    bool in_text = false;
    while (std::getline(iss, line)) {
      if (line.size() < 45)
        continue;
      // lld map format: 16-char VMA, sp, 16-char LMA, sp, 8-char hex Size, sp, 5-char Align, sp, body
      // Out section starts at column 49 (no leading spaces), In section at col 57 (8 spaces), Symbol at col 65 (16 spaces).
      const char *p = line.c_str();
      char *end1 = nullptr, *end2 = nullptr, *end3 = nullptr, *end4 = nullptr;
      (void)std::strtoull(p, &end1, 16);
      if (!end1 || end1 == p)
        continue;
      (void)std::strtoull(end1, &end2, 16);
      if (!end2 || end2 == end1)
        continue;
      unsigned long long sz = std::strtoull(end2, &end3, 16);
      if (!end3 || end3 == end2)
        continue;
      (void)std::strtoull(end3, &end4, 10);
      if (!end4 || end4 == end3)
        continue;
      size_t col = static_cast<size_t>(end4 - p);
      if (col >= line.size())
        continue;
      size_t sp = 0;
      while (col + sp < line.size() && line[col + sp] == ' ')
        ++sp;
      std::string_view rest = std::string_view(line).substr(col + sp);
      if (sp == 1) {
        in_text = (rest == ".text");
      } else if (in_text && sp >= 15 && sz > 0) {
        syms[std::string(rest)] += static_cast<int64_t>(sz);
      }
    }
    return syms;
  }

  std::map<std::string, int64_t> read_sym_snapshot(const fs::path &tsv) {
    std::map<std::string, int64_t> syms;
    std::string raw = read_file(tsv);
    std::istringstream iss(raw);
    std::string line;
    while (std::getline(iss, line)) {
      auto tab = line.find('\t');
      if (tab == std::string::npos)
        continue;
      int64_t sz = std::strtoll(line.substr(0, tab).c_str(), nullptr, 10);
      syms[line.substr(tab + 1)] = sz;
    }
    return syms;
  }

  void write_sym_snapshot(const fs::path &tsv, const std::map<std::string, int64_t> &syms) {
    std::error_code ec;
    fs::create_directories(tsv.parent_path(), ec);
    FILE *fp = std::fopen(tsv.c_str(), "wb");
    if (!fp)
      return;
    for (const auto &[name, sz] : syms)
      std::fprintf(fp, "%lld\t%s\n", static_cast<long long>(sz), name.c_str());
    std::fclose(fp);
  }

  fs::path find_map_for_target(const fs::path &root, const std::string &rel) {
    std::string stem;
    if (rel == "bin/webots-bin")
      stem = "webots-bin.map";
    else if (rel == "lib/webots/libode.so")
      stem = "libode.map";
    else if (rel == "lib/controller/libController.so")
      stem = "libController.map";
    else if (rel.find("probe_ctrl") != std::string::npos)
      stem = "probe_ctrl.map";
    if (stem.empty())
      return {};
    for (const char *cfg : {"clang_unity", "clang_dev", "gcc_unity", "gcc_dev"}) {
      fs::path cand = root / "build_ninja" / cfg / stem;
      if (fs::is_regular_file(cand))
        return cand;
    }
    return {};
  }

  void print_symbol_blame(const fs::path &root, const std::string &rel) {
    fs::path map_p = find_map_for_target(root, rel);
    if (map_p.empty())
      return;
    auto cur = parse_lld_map_syms(map_p);
    if (cur.empty())
      return;
    fs::path snap_p = root / "build_ninja/gate-cache" / ("syms-" + map_p.stem().string() + ".tsv");
    auto prev = read_sym_snapshot(snap_p);
    std::vector<std::pair<int64_t, std::string>> rows;
    if (!prev.empty()) {
      for (const auto &[k, sz] : cur) {
        int64_t d = sz - (prev.count(k) ? prev.at(k) : 0);
        if (d > 0)
          rows.emplace_back(d, k);
      }
      std::sort(rows.begin(), rows.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
      if (!rows.empty()) {
        std::printf("    [blame] top .text growers in %s (vs snapshot):\n", rel.c_str());
        for (size_t i = 0; i < std::min<size_t>(8, rows.size()); ++i) {
          std::string n = rows[i].second;
          if (n.size() > 88)
            n = n.substr(0, 85) + "...";
          std::printf("      +%7lld B  %s\n", static_cast<long long>(rows[i].first), n.c_str());
        }
        return;
      }
    }
    for (const auto &[k, sz] : cur)
      rows.emplace_back(sz, k);
    std::sort(rows.begin(), rows.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
    std::printf("    [blame] top .text symbols in %s:\n", rel.c_str());
    for (size_t i = 0; i < std::min<size_t>(8, rows.size()); ++i) {
      std::string n = rows[i].second;
      if (n.size() > 88)
        n = n.substr(0, 85) + "...";
      std::printf("      %8lld B  %s\n", static_cast<long long>(rows[i].first), n.c_str());
    }
  }

  // ============================================================================
  // Process, /proc CPU & hardware GPU VRAM measurement helpers
  // ============================================================================

  // Optional zero-dependency hardware GPU VRAM sampler:
  //   1. NVIDIA GPUs via dlopen("libnvidia-ml.so.1") (zero DT_NEEDED / build dep).
  //   2. AMD / Intel Linux GPUs via /proc/<pid>/fdinfo/* drm-memory-vram.
  //   3. Returns 0 cleanly under software GL (llvmpipe / CI).
  class GpuVramSampler {
  public:
    GpuVramSampler() { init_nvml(); }
    ~GpuVramSampler() {
      if (nvml_initialized_ && nvml_shutdown_)
        nvml_shutdown_();
      if (nvml_dl_)
        ::dlclose(nvml_dl_);
    }
    GpuVramSampler(const GpuVramSampler &) = delete;
    GpuVramSampler &operator=(const GpuVramSampler &) = delete;

    int64_t sample_pid_kb(pid_t pid) const {
      if (pid <= 0)
        return 0;
      if (nvml_initialized_) {
        int64_t nv = query_nvml_kb(static_cast<unsigned int>(pid));
        if (nv > 0)
          return nv;
      }
      return query_drm_fdinfo_kb(pid);
    }

  private:
    struct NvmlProcessInfoV2 {
      unsigned int pid;
      unsigned long long usedGpuMemory;
      unsigned int gpuInstanceId;
      unsigned int computeInstanceId;
    };
    using FnInit = int (*)();
    using FnShutdown = int (*)();
    using FnGetCount = int (*)(unsigned int *);
    using FnGetHandle = int (*)(unsigned int, void **);
    using FnGetProcs = int (*)(void *, unsigned int *, NvmlProcessInfoV2 *);

    void *nvml_dl_ = nullptr;
    bool nvml_initialized_ = false;
    FnShutdown nvml_shutdown_ = nullptr;
    FnGetProcs nvml_gfx_procs_ = nullptr;
    FnGetProcs nvml_cmp_procs_ = nullptr;
    std::vector<void *> nvml_devs_;

    void init_nvml() {
      nvml_dl_ = ::dlopen("libnvidia-ml.so.1", RTLD_LAZY);
      if (!nvml_dl_)
        return;
      auto fn_init = reinterpret_cast<FnInit>(::dlsym(nvml_dl_, "nvmlInit_v2"));
      nvml_shutdown_ = reinterpret_cast<FnShutdown>(::dlsym(nvml_dl_, "nvmlShutdown"));
      auto fn_count = reinterpret_cast<FnGetCount>(::dlsym(nvml_dl_, "nvmlDeviceGetCount_v2"));
      auto fn_handle = reinterpret_cast<FnGetHandle>(::dlsym(nvml_dl_, "nvmlDeviceGetHandleByIndex_v2"));
      nvml_gfx_procs_ = reinterpret_cast<FnGetProcs>(::dlsym(nvml_dl_, "nvmlDeviceGetGraphicsRunningProcesses_v3"));
      if (!nvml_gfx_procs_)
        nvml_gfx_procs_ = reinterpret_cast<FnGetProcs>(::dlsym(nvml_dl_, "nvmlDeviceGetGraphicsRunningProcesses_v2"));
      nvml_cmp_procs_ = reinterpret_cast<FnGetProcs>(::dlsym(nvml_dl_, "nvmlDeviceGetComputeRunningProcesses_v3"));
      if (!nvml_cmp_procs_)
        nvml_cmp_procs_ = reinterpret_cast<FnGetProcs>(::dlsym(nvml_dl_, "nvmlDeviceGetComputeRunningProcesses_v2"));
      if (!fn_init || !nvml_shutdown_ || !fn_count || !fn_handle || (!nvml_gfx_procs_ && !nvml_cmp_procs_))
        return;
      if (fn_init() != 0)
        return;
      nvml_initialized_ = true;
      unsigned int dev_count = 0;
      if (fn_count(&dev_count) != 0)
        return;
      for (unsigned int i = 0; i < dev_count; ++i) {
        void *dev = nullptr;
        if (fn_handle(i, &dev) == 0 && dev)
          nvml_devs_.push_back(dev);
      }
    }

    static unsigned long long query_nvml_list(FnGetProcs fn, void *dev, unsigned int target_pid) {
      if (!fn)
        return 0;
      unsigned int cnt = 64;
      std::vector<NvmlProcessInfoV2> buf(cnt);
      int rc = fn(dev, &cnt, buf.data());
      if (rc == 7 /* NVML_ERROR_INSUFFICIENT_SIZE */ && cnt > 0) {
        buf.resize(cnt);
        rc = fn(dev, &cnt, buf.data());
      }
      if (rc != 0)
        return 0;
      constexpr unsigned long long kNotAvailable = ~0ULL;
      for (unsigned int i = 0; i < cnt; ++i) {
        if (buf[i].pid == target_pid && buf[i].usedGpuMemory != kNotAvailable)
          return buf[i].usedGpuMemory;
      }
      return 0;
    }

    int64_t query_nvml_kb(unsigned int target_pid) const {
      unsigned long long total_bytes = 0;
      for (void *dev : nvml_devs_) {
        unsigned long long g = query_nvml_list(nvml_gfx_procs_, dev, target_pid);
        unsigned long long c = query_nvml_list(nvml_cmp_procs_, dev, target_pid);
        total_bytes += std::max(g, c);
      }
      return static_cast<int64_t>(total_bytes / 1024ULL);
    }

    static int64_t query_drm_fdinfo_kb(pid_t pid) {
      std::string dir = "/proc/" + std::to_string(pid) + "/fdinfo";
      DIR *d = opendir(dir.c_str());
      if (!d)
        return 0;
      std::set<std::string> seen_clients;
      int64_t total_kb = 0;
      while (auto *ent = readdir(d)) {
        if (ent->d_name[0] == '.')
          continue;
        std::string txt = read_file(dir + "/" + ent->d_name);
        if (txt.find("drm-memory-vram:") == std::string::npos)
          continue;
        std::string client_id;
        if (auto cp = txt.find("drm-client-id:"); cp != std::string::npos) {
          auto eol = txt.find('\n', cp);
          client_id = txt.substr(cp + 14, (eol == std::string::npos ? txt.size() : eol) - (cp + 14));
          if (!seen_clients.insert(client_id).second)
            continue;
        }
        auto vp = txt.find("drm-memory-vram:");
        if (vp != std::string::npos) {
          const char *p = txt.c_str() + vp + 16;
          char *end = nullptr;
          long long val = std::strtoll(p, &end, 10);
          if (end && val > 0) {
            while (*end == ' ' || *end == '\t')
              ++end;
            if (std::strncmp(end, "GiB", 3) == 0)
              total_kb += val * 1024LL * 1024LL;
            else if (std::strncmp(end, "MiB", 3) == 0)
              total_kb += val * 1024LL;
            else if (std::strncmp(end, "KiB", 3) == 0 || std::strncmp(end, "kB", 2) == 0)
              total_kb += val;
            else
              total_kb += val / 1024LL;
          }
        }
      }
      closedir(d);
      return total_kb;
    }
  };

  struct ProcStats {
    int64_t pss_kb = 0;
    int64_t rss_kb = 0;
    int64_t threads = 0;
    int64_t fds = 0;
    int64_t child_procs = 0;
    double cpu_ms = 0.0;
    int64_t vram_kb = 0;
  };

  int count_direct_children(pid_t ppid) {
    int count = 0;
    DIR *d = opendir("/proc");
    if (!d)
      return 0;
    while (auto *ent = readdir(d)) {
      if (ent->d_name[0] < '0' || ent->d_name[0] > '9')
        continue;
      std::string st = read_file(std::string("/proc/") + ent->d_name + "/stat");
      auto rparen = st.rfind(')');
      if (rparen == std::string::npos || rparen + 4 >= st.size())
        continue;
      int p = 0;
      char state = 0;
      if (std::sscanf(st.c_str() + rparen + 2, "%c %d", &state, &p) == 2 && p == ppid)
        ++count;
    }
    closedir(d);
    return count;
  }

  ProcStats sample_proc(pid_t pid, const GpuVramSampler *vram = nullptr) {
    ProcStats ps;
    std::string smaps = read_file("/proc/" + std::to_string(pid) + "/smaps_rollup");
    auto parse_kb = [&](const char *key) -> int64_t {
      auto pos = smaps.find(key);
      if (pos == std::string::npos)
        return 0;
      return std::strtoll(smaps.c_str() + pos + std::strlen(key), nullptr, 10);
    };
    ps.pss_kb = parse_kb("Pss:");
    ps.rss_kb = parse_kb("Rss:");

    std::string status = read_file("/proc/" + std::to_string(pid) + "/status");
    if (auto pos = status.find("Threads:"); pos != std::string::npos) {
      ps.threads = std::strtoll(status.c_str() + pos + 8, nullptr, 10);
    }
    std::string stat = read_file("/proc/" + std::to_string(pid) + "/stat");
    if (auto rparen = stat.rfind(')'); rparen != std::string::npos && rparen + 2 < stat.size()) {
      unsigned long long utime = 0, stime = 0;
      if (std::sscanf(stat.c_str() + rparen + 2, "%*c %*d %*d %*d %*d %*d %*u %*lu %*lu %*lu %*lu %llu %llu", &utime, &stime) ==
          2) {
        static const double clk_tck = static_cast<double>(std::max<long>(1, ::sysconf(_SC_CLK_TCK)));
        ps.cpu_ms = static_cast<double>(utime + stime) * 1000.0 / clk_tck;
      }
    }
    std::string fd_dir = "/proc/" + std::to_string(pid) + "/fd";
    if (DIR *d = opendir(fd_dir.c_str())) {
      while (auto *e = readdir(d)) {
        if (e->d_name[0] != '.')
          ++ps.fds;
      }
      closedir(d);
    }
    ps.child_procs = count_direct_children(pid);
    if (vram)
      ps.vram_kb = vram->sample_pid_kb(pid);
    return ps;
  }

  pid_t find_webots_bin_child(pid_t launcher_pid) {
    DIR *d = opendir("/proc");
    if (!d)
      return -1;
    pid_t found = -1;
    while (auto *ent = readdir(d)) {
      if (ent->d_name[0] < '0' || ent->d_name[0] > '9')
        continue;
      pid_t p = static_cast<pid_t>(std::atoi(ent->d_name));
      std::string st = read_file(std::string("/proc/") + ent->d_name + "/stat");
      auto rparen = st.rfind(')');
      if (rparen == std::string::npos)
        continue;
      char state = 0;
      int ppid = 0, pgrp = 0;
      if (std::sscanf(st.c_str() + rparen + 2, "%c %d %d", &state, &ppid, &pgrp) == 3) {
        if (pgrp == launcher_pid) {
          std::string comm = read_file(std::string("/proc/") + ent->d_name + "/comm");
          if (comm.rfind("webots-bin", 0) == 0) {
            found = p;
            break;
          }
        }
      }
    }
    closedir(d);
    return found;
  }

  void kill_pgrp(pid_t pgid) {
    if (pgid <= 0)
      return;
    ::kill(-pgid, SIGTERM);
    for (int i = 0; i < 40; ++i) {
      int st = 0;
      if (::waitpid(pgid, &st, WNOHANG) == pgid)
        return;
      if (::kill(-pgid, 0) != 0)
        return;
      ::usleep(25000);
    }
    ::kill(-pgid, SIGKILL);
    int st = 0;
    ::waitpid(pgid, &st, 0);
  }

  struct ProbeConfig {
    std::string world_rel = "tests/inproc_probe/worlds/probe.wbt";
    int steps = 500;
    bool no_rendering = true;
    bool expect_camera = false;
    int timeout_sec = 30;
  };

  struct RuntimeResult {
    bool ok = false;
    std::string error;
    double load_to_first_step_ms = 0.0;
    double step_us_mean = 0.0;
    double cpu_ms = 0.0;
    int64_t peak_pss_kb = 0;
    int64_t peak_vram_kb = 0;
    int64_t max_threads = 0;   // steady-state simulation threads (from in-proc probe)
    int64_t peak_threads = 0;  // peak threads across boot + simulation (from live /proc polling)
    int64_t max_fds = 0;
    int64_t max_controller_children = 0;
    int64_t abi_ok = 0;
    int64_t cam_w = 0;
    int64_t cam_h = 0;
    int64_t cam_unique = 0;
    int64_t cam_min_luma = 0;
    int64_t cam_max_luma = 0;
    std::string cam_hash;
  };

  RuntimeResult run_single_probe(const fs::path &root, int sample_idx, const GpuVramSampler *vram,
                                 const ProbeConfig &cfg = {}) {
    RuntimeResult res;
    fs::path tmp_dir = fs::temp_directory_path() / ("wb-gate-" + std::to_string(getpid()) + "-" + std::to_string(sample_idx));
    std::error_code ec;
    fs::remove_all(tmp_dir, ec);
    fs::create_directories(tmp_dir / "config/Cyberbotics", ec);
    fs::path probe_out = tmp_dir / "probe.json";
    fs::path log_out = tmp_dir / "webots.log";
    fs::path world = root / cfg.world_rel;

    int64_t t_launch_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();

    bool has_display = (std::getenv("DISPLAY") && *std::getenv("DISPLAY"));
    pid_t pid = ::fork();
    if (pid == 0) {
      ::setpgid(0, 0);
      int log_fd = ::open(log_out.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      if (log_fd >= 0) {
        ::dup2(log_fd, STDOUT_FILENO);
        ::dup2(log_fd, STDERR_FILENO);
        ::close(log_fd);
      }
      ::setenv("IRONLARK_NO_WINDOW", "1", 1);
      ::setenv("IRONLARK_PROBE_OUT", probe_out.c_str(), 1);
      std::string steps_s = std::to_string(cfg.steps);
      ::setenv("IRONLARK_PROBE_STEPS", steps_s.c_str(), 1);
      ::setenv("QT_QPA_PLATFORM", "xcb", 1);
      ::setenv("XDG_CONFIG_HOME", (tmp_dir / "config").c_str(), 1);
      std::string wb = (root / "webots").string();
      std::string wpath = world.string();
      std::vector<const char *> argv_exec;
      if (!has_display) {
        argv_exec.push_back("xvfb-run");
        argv_exec.push_back("-a");
      }
      argv_exec.push_back(wb.c_str());
      argv_exec.push_back("--batch");
      if (cfg.no_rendering)
        argv_exec.push_back("--no-rendering");
      argv_exec.push_back("--minimize");
      argv_exec.push_back("--mode=fast");
      argv_exec.push_back("--stdout");
      argv_exec.push_back("--stderr");
      argv_exec.push_back(wpath.c_str());
      argv_exec.push_back(nullptr);
      if (has_display)
        ::execv(wb.c_str(), const_cast<char *const *>(argv_exec.data()));
      else
        ::execvp("xvfb-run", const_cast<char *const *>(argv_exec.data()));
      ::_exit(127);
    }
    if (pid < 0) {
      res.error = "fork() failed";
      return res;
    }

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(cfg.timeout_sec);
    bool done = false;
    while (std::chrono::steady_clock::now() < deadline) {
      pid_t wb_pid = find_webots_bin_child(pid);
      if (wb_pid > 0) {
        ProcStats ps = sample_proc(wb_pid, vram);
        res.cpu_ms = std::max(res.cpu_ms, ps.cpu_ms);
        res.peak_pss_kb = std::max(res.peak_pss_kb, ps.pss_kb);
        res.peak_vram_kb = std::max(res.peak_vram_kb, ps.vram_kb);
        res.peak_threads = std::max(res.peak_threads, ps.threads);
        res.max_fds = std::max(res.max_fds, ps.fds);
        res.max_controller_children = std::max(res.max_controller_children, ps.child_procs);
      }
      if (fs::is_regular_file(probe_out)) {
        // Sample once more at completion
        if (wb_pid > 0) {
          ProcStats ps = sample_proc(wb_pid, vram);
          res.cpu_ms = std::max(res.cpu_ms, ps.cpu_ms);
          res.peak_pss_kb = std::max(res.peak_pss_kb, ps.pss_kb);
          res.peak_vram_kb = std::max(res.peak_vram_kb, ps.vram_kb);
          res.peak_threads = std::max(res.peak_threads, ps.threads);
          res.max_fds = std::max(res.max_fds, ps.fds);
          res.max_controller_children = std::max(res.max_controller_children, ps.child_procs);
        }
        done = true;
        break;
      }
      int st = 0;
      if (::waitpid(pid, &st, WNOHANG) == pid)
        break;
      ::usleep(10000);
    }
    kill_pgrp(pid);

    if (!done) {
      res.error = "probe timed out or exited early (log: " + read_file(log_out).substr(0, 400) + ")";
      fs::remove_all(tmp_dir, ec);
      return res;
    }

    try {
      std::string raw = read_file(probe_out);
      JVal j = JParser(raw).parse();
      int64_t first_ns = j.at("first_step_ns").i64();
      int64_t abi = j.at("abi_version").i64();
      int64_t abi_ok = j.has("abi_ok") ? j.at("abi_ok").i64() : 1;
      int64_t steps = j.at("steps").i64();
      bool has_self = j.at("has_self_node").b();
      double qnorm = j.at("imu_q_norm").num();
      if (abi < 2 || abi_ok != 1 || steps < cfg.steps || !has_self || std::abs(qnorm - 1.0) > 0.05) {
        res.error = "probe contract failed: " + raw;
        fs::remove_all(tmp_dir, ec);
        return res;
      }
      res.abi_ok = abi_ok;
      res.load_to_first_step_ms = static_cast<double>(first_ns - t_launch_ns) * 1e-6;
      res.step_us_mean = j.at("step_us_mean").num();
      res.peak_pss_kb = std::max(res.peak_pss_kb, j.at("pss_kb").i64());
      res.max_threads = j.at("threads").i64();
      res.peak_threads = std::max(res.peak_threads, res.max_threads);
      res.max_fds = std::max(res.max_fds, j.at("fds").i64());
      res.max_controller_children = std::max(res.max_controller_children, j.at("children").i64());
      if (j.has("cam_w")) {
        res.cam_w = j.at("cam_w").i64();
        res.cam_h = j.at("cam_h").i64();
        res.cam_unique = j.at("cam_unique").i64();
        res.cam_min_luma = j.at("cam_min_luma").i64();
        res.cam_max_luma = j.at("cam_max_luma").i64();
        if (j.has("cam_hash") && j.at("cam_hash").is_str())
          res.cam_hash = j.at("cam_hash").str();
      }
      if (cfg.expect_camera && (res.cam_w != 64 || res.cam_h != 48)) {
        res.error = "expected 64x48 camera output, got " + std::to_string(res.cam_w) + "x" + std::to_string(res.cam_h);
        fs::remove_all(tmp_dir, ec);
        return res;
      }
      std::string wlog = read_file(log_out);
      if (wlog.find("Loaded in-process controller plugin") == std::string::npos) {
        res.error = "in-process plugin load message missing in webots.log";
        fs::remove_all(tmp_dir, ec);
        return res;
      }
      res.ok = true;
    } catch (const std::exception &ex) {
      res.error = std::string("failed to parse probe output: ") + ex.what();
    }
    fs::remove_all(tmp_dir, ec);
    return res;
  }

  double median(std::vector<double> v) {
    if (v.empty())
      return 0.0;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  }

  double mad_dbl(const std::vector<double> &v) {
    if (v.empty())
      return 0.0;
    double m = median(v);
    std::vector<double> dev;
    dev.reserve(v.size());
    for (double x : v)
      dev.push_back(std::abs(x - m));
    return median(std::move(dev));
  }

  // Exact two-sided Mann-Whitney U / Wilcoxon rank-sum p-value (exact DP for n,m <= 16, normal fallback otherwise).
  double wilcoxon_p_value(const std::vector<double> &a, const std::vector<double> &b) {
    size_t na = a.size(), nb = b.size();
    if (na == 0 || nb == 0)
      return 1.0;
    double u = 0.0;
    for (double xa : a) {
      for (double xb : b) {
        if (xa > xb)
          u += 1.0;
        else if (xa == xb)
          u += 0.5;
      }
    }
    double u_min = std::min(u, static_cast<double>(na * nb) - u);
    if (na <= 16 && nb <= 16) {
      size_t max_u = na * nb;
      std::vector<std::vector<double>> dp(na + 1, std::vector<double>(max_u + 1, 0.0));
      dp[0][0] = 1.0;
      for (size_t i = 0; i <= nb; ++i) {
        for (size_t k = 1; k <= na; ++k) {
          for (size_t s = 0; s <= max_u; ++s) {
            if (s >= i)
              dp[k][s] += dp[k - 1][s - i];
          }
        }
      }
      double total = 0.0, tail = 0.0;
      for (size_t s = 0; s <= max_u; ++s) {
        total += dp[na][s];
        if (static_cast<double>(s) <= u_min + 1e-9)
          tail += dp[na][s];
      }
      return total > 0.0 ? std::min(1.0, 2.0 * tail / total) : 1.0;
    }
    double mu = static_cast<double>(na * nb) * 0.5;
    double sigma = std::sqrt(static_cast<double>(na * nb * (na + nb + 1)) / 12.0);
    if (sigma <= 0.0)
      return 1.0;
    double z = std::abs(u - mu) / sigma;
    return std::erfc(z / std::sqrt(2.0));
  }

  int64_t median_i64(std::vector<int64_t> v) {
    if (v.empty())
      return 0;
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  }

  void check_monotone_obj(const JVal &base, const JVal &head, const std::string &prefix, int &checked,
                          std::vector<std::string> &violations) {
    if (!base.is_obj() || !head.is_obj()) {
      violations.push_back(prefix + ": expected JSON object");
      return;
    }
    for (const auto &[k, bv] : base.obj()) {
      std::string path = prefix.empty() ? k : (prefix + "." + k);
      if (!head.has(k)) {
        violations.push_back(path + ": deleted existing budget key");
        continue;
      }
      const JVal &hv = head.at(k);
      if (bv.is_obj()) {
        check_monotone_obj(bv, hv, path, checked, violations);
      } else if (bv.is_num() && hv.is_num()) {
        ++checked;
        bool is_floor = (k.size() >= 4 && k.compare(k.size() - 4, 4, "_min") == 0);
        if (is_floor) {
          if (hv.num() < bv.num() - 1e-9) {
            char buf[256];
            std::snprintf(buf, sizeof(buf), "%s: floor lowered (%.4f -> %.4f)", path.c_str(), bv.num(), hv.num());
            violations.emplace_back(buf);
          }
        } else {
          if (hv.num() > bv.num() + 1e-9) {
            char buf[256];
            std::snprintf(buf, sizeof(buf), "%s: ceiling loosened (%.4f -> %.4f)", path.c_str(), bv.num(), hv.num());
            violations.emplace_back(buf);
          }
        }
      }
    }
  }

  // ============================================================================
  // Tracked-Repo Leak Scanner (zero Python, uses git ls-files)
  // ============================================================================

  std::vector<std::string> scan_tracked_repo_leaks(const fs::path &root, const std::string &home_prefix, int &scanned_files) {
    std::vector<std::string> violations;
    scanned_files = 0;
    std::vector<std::string> rels;
    std::string cmd = "git -C \"" + root.string() + "\" ls-files -z 2>/dev/null";
    if (FILE *fp = ::popen(cmd.c_str(), "r")) {
      std::string buf;
      char chunk[8192];
      while (size_t n = std::fread(chunk, 1, sizeof(chunk), fp))
        buf.append(chunk, n);
      ::pclose(fp);
      size_t start = 0;
      while (start < buf.size()) {
        size_t nul = buf.find('\0', start);
        if (nul == std::string::npos)
          nul = buf.size();
        if (nul > start)
          rels.emplace_back(buf.substr(start, nul - start));
        start = nul + 1;
      }
    }
    for (const auto &rel : rels) {
      fs::path full = root / rel;
      std::error_code ec;
      auto fsz = fs::file_size(full, ec);
      if (ec || fsz == 0 || fsz > 2 * 1024 * 1024)
        continue;
      std::string raw = read_file(full);
      ++scanned_files;
      auto hits = scan_bytes_for_leaks(raw, home_prefix);
      for (const auto &h : hits)
        violations.push_back(rel + ": " + h);
    }
    return violations;
  }

  // ============================================================================
  // Tear Stateful Explorer + Fixed-Point Shortlex Shrinker + --verify-checks
  // ============================================================================

  struct TearRng {
    uint64_t s;
    explicit TearRng(uint64_t seed) : s(seed ? seed : 0x9e3779b97f4a7c15ULL) {}
    uint64_t next() {
      uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
      z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
      z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
      return z ^ (z >> 31);
    }
    int range(int lo, int hi) { return lo + static_cast<int>(next() % static_cast<uint64_t>(hi - lo + 1)); }
  };

  struct TearStep {
    int op = 0;
    int a = 0;
    int b = 0;
    bool operator==(const TearStep &o) const { return op == o.op && a == o.a && b == o.b; }
  };

  using TearSeq = std::vector<TearStep>;

  std::string seq_key(const TearSeq &seq) {
    std::string k;
    k.reserve(seq.size() * 10);
    for (const auto &st : seq) {
      k += std::to_string(st.op);
      k.push_back(',');
      k += std::to_string(st.a);
      k.push_back(',');
      k += std::to_string(st.b);
      k.push_back(';');
    }
    return k;
  }

  TearSeq tear_shrink_shortlex(const TearSeq &orig, const std::function<bool(const TearSeq &)> &still_fails) {
    TearSeq cur = orig;
    std::unordered_set<std::string> seen;
    seen.insert(seq_key(cur));
    auto test = [&](const TearSeq &cand) -> bool {
      if (cand.empty())
        return false;
      std::string k = seq_key(cand);
      if (!seen.insert(k).second)
        return false;
      return still_fails(cand);
    };
    bool improved = true;
    while (improved) {
      improved = false;
      // 1. ddmin chunk deletion
      for (size_t chunk = std::max<size_t>(1, cur.size() / 2); chunk >= 1; chunk /= 2) {
        for (size_t i = 0; i < cur.size();) {
          size_t end = std::min(cur.size(), i + chunk);
          TearSeq cand;
          cand.reserve(cur.size() - (end - i));
          cand.insert(cand.end(), cur.begin(), cur.begin() + static_cast<ptrdiff_t>(i));
          cand.insert(cand.end(), cur.begin() + static_cast<ptrdiff_t>(end), cur.end());
          if (test(cand)) {
            cur = std::move(cand);
            improved = true;
          } else {
            i += chunk;
          }
        }
        if (chunk == 1)
          break;
      }
      // 2. Binary-search shrink on numeric arguments
      for (size_t i = 0; i < cur.size(); ++i) {
        for (int field = 0; field < 2; ++field) {
          int &val = (field == 0) ? cur[i].a : cur[i].b;
          if (val == 0)
            continue;
          int lo = 0, hi = val;
          while (lo < hi) {
            int mid = lo + (hi - lo) / 2;
            TearSeq cand = cur;
            ((field == 0) ? cand[i].a : cand[i].b) = mid;
            if (test(cand)) {
              hi = mid;
              cur = std::move(cand);
              improved = true;
            } else {
              lo = mid + 1;
            }
          }
        }
      }
      // 3. Adjacent swap toward lexicographic minimum
      for (size_t i = 0; i + 1 < cur.size(); ++i) {
        if (cur[i + 1].op < cur[i].op) {
          TearSeq cand = cur;
          std::swap(cand[i], cand[i + 1]);
          if (test(cand)) {
            cur = std::move(cand);
            improved = true;
          }
        }
      }
    }
    return cur;
  }

  int run_verify_checks(const fs::path &root) {
    auto t0 = std::chrono::steady_clock::now();
    std::printf("=== Ironlark-Webots Gate Self-Verification (--verify-checks) ===\n");
    int passed = 0, total = 0;
    auto report = [&](const std::string &name, bool ok, const std::string &detail) {
      ++total;
      if (ok)
        ++passed;
      std::printf("  [%s] %-42s %s\n", ok ? " ok " : "FAIL", name.c_str(), detail.c_str());
    };

    // 1. Stateful JSON roundtrip explorer (clean must pass 100 trials; planted corruption must fail & shrink)
    {
      auto run_json_seq = [](const TearSeq &seq, bool plant_bug) -> bool {
        JObj obj;
        for (const auto &st : seq) {
          std::string key = "k" + std::to_string(st.a);
          if (st.op == 0)
            obj[key] = JVal(static_cast<int64_t>(st.b));
          else if (st.op == 1)
            obj[key] = JVal(static_cast<double>(st.b) * 0.25);
          else if (st.op == 2)
            obj[key] = JVal("v" + std::to_string(st.b));
          else
            obj[key] = JVal((st.b & 1) != 0);
        }
        std::string dumped;
        dump_jval(JVal(obj), dumped);
        if (plant_bug && obj.count("k0"))
          dumped += " GARBAGE";
        try {
          JVal reparsed = JParser(dumped).parse();
          std::string redumped;
          dump_jval(reparsed, redumped);
          return redumped == dumped;
        } catch (...) {
          return false;
        }
      };
      bool clean_ok = true;
      TearRng rng(0x12345678ULL);
      for (int t = 0; t < 100 && clean_ok; ++t) {
        TearSeq seq;
        for (int s = 0; s < 16; ++s)
          seq.push_back({rng.range(0, 3), rng.range(0, 5), rng.range(0, 100)});
        if (!run_json_seq(seq, false))
          clean_ok = false;
      }
      report("tear/json-roundtrip (clean x100)", clean_ok, "100 stateful trials");

      TearSeq failing;
      for (int t = 0; t < 100 && failing.empty(); ++t) {
        TearSeq seq;
        for (int s = 0; s < 14; ++s)
          seq.push_back({rng.range(0, 3), rng.range(0, 5), rng.range(0, 50)});
        if (!run_json_seq(seq, true))
          failing = seq;
      }
      TearSeq shrunk = failing.empty() ? TearSeq{} : tear_shrink_shortlex(failing, [&](const TearSeq &s) {
        return !run_json_seq(s, true);
      });
      report("tear/json-roundtrip (planted trailing)", !failing.empty() && shrunk.size() == 1,
             "shrunk " + std::to_string(failing.size()) + " -> " + std::to_string(shrunk.size()) + " step");
    }

    // 2. Stateful monotone budget explorer (clean passes; planted loosen/floor-drop/delete caught & shrunk to 1 step!)
    {
      auto run_monotone_seq = [](const TearSeq &seq, int plant_mode) -> bool {
        JObj base_m;
        base_m["file_bytes"] = JVal(int64_t{10000});
        base_m["fps_min"] = JVal(int64_t{60});
        base_m["step_us"] = JVal(20.0);
        JVal base(base_m);
        JVal head(base_m);
        for (const auto &st : seq) {
          auto &hm = head.obj_mut();
          if (st.op == 0 && hm.count("file_bytes"))
            hm["file_bytes"] = JVal(std::max<int64_t>(100, hm["file_bytes"].i64() - st.a));
          else if (st.op == 1 && hm.count("fps_min"))
            hm["fps_min"] = JVal(hm["fps_min"].i64() + st.a);
          else if (st.op == 2 && hm.count("step_us"))
            hm["step_us"] = JVal(std::max(1.0, hm["step_us"].num() - st.a * 0.1));
          else if (st.op == 3) {
            if (plant_mode == 1 && hm.count("file_bytes"))
              hm["file_bytes"] = JVal(base.at("file_bytes").i64() + 1);
            else if (plant_mode == 2 && hm.count("fps_min"))
              hm["fps_min"] = JVal(base.at("fps_min").i64() - 1);
            else if (plant_mode == 3)
              hm.erase("step_us");
          }
        }
        int checked = 0;
        std::vector<std::string> viol;
        check_monotone_obj(base, head, "", checked, viol);
        return viol.empty();
      };
      TearRng rng(0xCAFEBABEULL);
      bool clean_ok = true;
      for (int t = 0; t < 100 && clean_ok; ++t) {
        TearSeq seq;
        for (int s = 0; s < 12; ++s)
          seq.push_back({rng.range(0, 3), rng.range(0, 20), 0});
        if (!run_monotone_seq(seq, 0))
          clean_ok = false;
      }
      report("tear/monotone-ratchet (clean x100)", clean_ok, "100 stateful trials");
      const char *names[3] = {"planted ceiling loosen", "planted floor lower", "planted key delete"};
      for (int mode = 1; mode <= 3; ++mode) {
        TearSeq failing;
        for (int t = 0; t < 100 && failing.empty(); ++t) {
          TearSeq seq;
          for (int s = 0; s < 12; ++s)
            seq.push_back({rng.range(0, 3), rng.range(0, 20), 0});
          if (!run_monotone_seq(seq, mode))
            failing = seq;
        }
        TearSeq shrunk = failing.empty() ? TearSeq{} : tear_shrink_shortlex(failing, [&](const TearSeq &s) {
          return !run_monotone_seq(s, mode);
        });
        report(std::string("tear/monotone (") + names[mode - 1] + ")", !failing.empty() && shrunk.size() == 1,
               "shrunk " + std::to_string(failing.size()) + " -> " + std::to_string(shrunk.size()) + " step");
      }
    }

    // 3. ELF64 parser safety + planted builder-path leak detection
    {
      std::string trunc(16, '\0');
      auto m1 = inspect_elf64_bytes(trunc, "truncated", "/home/testuser");
      std::string bad_magic(sizeof(Elf64_Ehdr), '\0');
      auto m2 = inspect_elf64_bytes(bad_magic, "bad_magic", "/home/testuser");
      std::string bad_shoff(sizeof(Elf64_Ehdr), '\0');
      auto *eh = reinterpret_cast<Elf64_Ehdr *>(bad_shoff.data());
      std::memcpy(eh->e_ident, ELFMAG, SELFMAG);
      eh->e_ident[EI_CLASS] = ELFCLASS64;
      eh->e_shoff = 999999;
      eh->e_shnum = 4;
      eh->e_shentsize = sizeof(Elf64_Shdr);
      auto m3 = inspect_elf64_bytes(bad_shoff, "corrupt_shoff", "/home/testuser");
      report("elf64/corrupt-header-rejection", !m1.ok && !m2.ok && !m3.ok, "rejected truncated/magic/shoff");

      std::string leaked = "clean bytes /home/testuser/Projects/secret.c tail";
      auto hits = scan_bytes_for_leaks(leaked, "/home/testuser");
      report("leak-scan/planted-builder-path", !hits.empty(), hits.empty() ? "MISSED" : hits[0]);
      std::string secret_buf = std::string("token=") + "gh" + "p_1234567890";
      auto shits = scan_bytes_for_leaks(secret_buf, "/home/testuser");
      report("leak-scan/planted-secret-prefix", !shits.empty(), shits.empty() ? "MISSED" : shits[0]);
    }

    // 4. Comment-stripping scanner firewall
    {
      std::string clean_src = "// WbTelemetry removed!\n/* GL/glu.h removed */\nint ok = 1;\n";
      std::string stripped_clean = strip_c_comments(clean_src);
      bool clean_ok = stripped_clean.find("WbTelemetry") == std::string::npos &&
                      stripped_clean.find("GL/glu.h") == std::string::npos;
      std::string dirty_src = "// ok\n#include \"WbTelemetry.hpp\"\n";
      std::string stripped_dirty = strip_c_comments(dirty_src);
      bool dirty_caught = stripped_dirty.find("WbTelemetry") != std::string::npos;
      std::string py_clean = "# -rdynamic removed\nflags = '-O3'\n";
      bool py_ok = strip_hash_comments(py_clean).find("-rdynamic") == std::string::npos;
      std::string py_dirty = "flags = '-O3 -rdynamic'\n";
      bool py_caught = strip_hash_comments(py_dirty).find("-rdynamic") != std::string::npos;
      report("scanner/comment-firewall", clean_ok && dirty_caught && py_ok && py_caught,
             "ignores comments, catches active code & includes");
    }

    // 5. ABI v2 header contract planted-regression check
    {
      std::string inproc = read_file(root / "include/controller/c/webots/inproc.h");
      auto check_abi = [](const std::string &h) {
        return h.find("#define WB_INPROC_ABI_VERSION 2") != std::string::npos &&
               h.find("sup_node_get_pose") != std::string::npos &&
               h.find("sup_node_get_contact_points") != std::string::npos &&
               h.find("sup_set_label") != std::string::npos &&
               h.find("keyboard_get_key") != std::string::npos &&
               h.find("mouse_get_state") != std::string::npos;
      };
      bool real_ok = check_abi(inproc);
      std::string downgraded = inproc;
      if (auto pos = downgraded.find("WB_INPROC_ABI_VERSION 2"); pos != std::string::npos)
        downgraded.replace(pos, 23, "WB_INPROC_ABI_VERSION 1");
      report("abi-v2/planted-version-downgrade", real_ok && !check_abi(downgraded), "clean PASS, v1 downgrade CAUGHT");
    }

    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("\nverify-checks: %s (%d/%d passed) in %.1f ms\n", passed == total ? "PASS" : "FAIL", passed, total, ms);
    return passed == total ? 0 : 1;
  }

}  // namespace

int main(int argc, char **argv) {
  auto t_start = std::chrono::steady_clock::now();
  fs::path root;
  fs::path budget_path;
  fs::path monotone_base;
  fs::path ab_base_root;
  bool fast_only = false;
  bool ratchet = false;
  bool dump_measured = false;
  bool ci_mode = false;
  bool render_probe = false;
  bool verify_checks = false;
  bool ab_mode = false;
  bool show_blame = false;
  int samples = 3;
  bool samples_set = false;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--fast")
      fast_only = true;
    else if (a == "--runtime")
      fast_only = false;
    else if (a == "--render-probe")
      render_probe = true;
    else if (a == "--verify-checks")
      verify_checks = true;
    else if (a == "--ab")
      ab_mode = true;
    else if (a == "--ab-base" && i + 1 < argc) {
      ab_mode = true;
      ab_base_root = argv[++i];
    } else if (a == "--blame")
      show_blame = true;
    else if (a == "--ratchet")
      ratchet = true;
    else if (a == "--dump")
      dump_measured = true;
    else if (a == "--ci")
      ci_mode = true;
    else if (a == "--check-monotone" && i + 1 < argc)
      monotone_base = argv[++i];
    else if (a == "--root" && i + 1 < argc)
      root = argv[++i];
    else if (a == "--budgets" && i + 1 < argc)
      budget_path = argv[++i];
    else if (a == "--samples" && i + 1 < argc) {
      samples = std::max(1, std::atoi(argv[++i]));
      samples_set = true;
    } else {
      std::fprintf(stderr,
                   "Usage: %s [--fast|--runtime] [--render-probe] [--verify-checks] [--ab [--ab-base DIR]] [--blame] "
                   "[--ratchet] [--dump] [--ci] [--check-monotone BASE_JSON] [--root DIR] [--budgets FILE] [--samples N]\n",
                   argv[0]);
      return 2;
    }
  }

  if (root.empty()) {
    char buf[4096];
    ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      root = fs::path(buf).parent_path().parent_path();
    } else {
      root = fs::current_path();
    }
  }
  if (budget_path.empty())
    budget_path = root / "budgets.json";

  if (verify_checks)
    return run_verify_checks(root);

  if (ab_mode) {
    int n = samples_set ? samples : 5;
    fs::path root_a = ab_base_root.empty() ? root : ab_base_root;
    std::printf("=== Interleaved %s Wilcoxon + MAD Probe (%d samples/arm) ===\n",
                ab_base_root.empty() ? "A/A Noise Floor" : "A/B Comparison", n);
    GpuVramSampler vram_sampler;
    const GpuVramSampler *vram_ptr = ci_mode ? nullptr : &vram_sampler;
    std::vector<double> load_a, load_b, step_a, step_b, cpu_a, cpu_b, pss_a, pss_b;
    for (int i = 0; i < n; ++i) {
      bool flip = (i & 1) != 0;
      auto r1 = run_single_probe(flip ? root : root_a, i * 2, vram_ptr);
      auto r2 = run_single_probe(flip ? root_a : root, i * 2 + 1, vram_ptr);
      const auto &ra = flip ? r2 : r1;
      const auto &rb = flip ? r1 : r2;
      if (!ra.ok || !rb.ok) {
        std::fprintf(stderr, "FAIL: ab probe failed: %s %s\n", ra.error.c_str(), rb.error.c_str());
        return 1;
      }
      load_a.push_back(ra.load_to_first_step_ms);
      load_b.push_back(rb.load_to_first_step_ms);
      step_a.push_back(ra.step_us_mean);
      step_b.push_back(rb.step_us_mean);
      cpu_a.push_back(ra.cpu_ms);
      cpu_b.push_back(rb.cpu_ms);
      pss_a.push_back(static_cast<double>(ra.peak_pss_kb));
      pss_b.push_back(static_cast<double>(rb.peak_pss_kb));
    }
    int ab_fail = 0;
    auto eval_ab = [&](const char *label, const std::vector<double> &va, const std::vector<double> &vb,
                       double pct_thresh) {
      double ma = median(va), mb = median(vb);
      double mada = mad_dbl(va), madb = mad_dbl(vb);
      double p = wilcoxon_p_value(va, vb);
      double pct = (ma > 1e-9) ? ((mb - ma) / ma * 100.0) : 0.0;
      double noise_floor = std::max({mada, madb, 1e-9}) * 3.0;
      bool regressed = (!ab_base_root.empty() && p < 0.05 && (mb - ma) > noise_floor && pct > pct_thresh);
      if (regressed)
        ++ab_fail;
      std::printf("  [%s] %-26s A=%8.2f (MAD=%.2f)  B=%8.2f (MAD=%.2f)  delta=%+6.2f%%  p=%.4f\n",
                  regressed ? "FAIL" : " ok ", label, ma, mada, mb, madb, pct, p);
    };
    eval_ab("load_to_first_step_ms", load_a, load_b, 5.0);
    eval_ab("step_us_mean", step_a, step_b, 8.0);
    eval_ab("cpu_ms", cpu_a, cpu_b, 8.0);
    eval_ab("peak_pss_kb", pss_a, pss_b, 3.0);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    std::printf("\nab-probe: %s in %.1f ms\n", ab_fail == 0 ? "PASS" : "FAIL", ms);
    return ab_fail == 0 ? 0 : 1;
  }

  if (render_probe) {
    std::printf("=== WREN Offscreen Render + Shadow + --twice Determinism Probe ===\n");
    ProbeConfig cfg;
    cfg.world_rel = "tests/inproc_probe/worlds/render_probe.wbt";
    cfg.steps = 20;
    cfg.no_rendering = true;  // Camera still renders full WREN PBR + CSM shadows while skipping unused main-viewport FBOs
    cfg.expect_camera = true;
    cfg.timeout_sec = ci_mode ? 90 : 30;
    int rfail = 0, rchecks = 0;
    auto rcheck = [&](const std::string &lbl, bool ok, const std::string &det) {
      ++rchecks;
      if (!ok)
        ++rfail;
      std::printf("  [%s] %-42s %s\n", ok ? " ok " : "FAIL", lbl.c_str(), det.c_str());
    };
    GpuVramSampler vram_sampler;
    const GpuVramSampler *vram_ptr = ci_mode ? nullptr : &vram_sampler;
    auto r1 = run_single_probe(root, 100, vram_ptr, cfg);
    auto r2 = run_single_probe(root, 101, vram_ptr, cfg);
    if (!r1.ok || !r2.ok) {
      rcheck("render_probe boot", false, !r1.ok ? r1.error : r2.error);
    } else {
      rcheck("render_probe abi_v2_ok", r1.abi_ok == 1 && r2.abi_ok == 1, "abi_ok=1");
      rcheck("render_probe zero_child_procs", r1.max_controller_children == 0 && r2.max_controller_children == 0,
             "children=" + std::to_string(std::max(r1.max_controller_children, r2.max_controller_children)));
      rcheck("render_probe resolution", r1.cam_w == 64 && r1.cam_h == 48,
             std::to_string(r1.cam_w) + "x" + std::to_string(r1.cam_h));
      rcheck("render_probe shaded_color_richness", r1.cam_unique >= 12 && r2.cam_unique >= 12,
             "unique=" + std::to_string(r1.cam_unique) + "/" + std::to_string(r2.cam_unique) + " (min>=12)");
      int64_t contrast1 = r1.cam_max_luma - r1.cam_min_luma;
      int64_t contrast2 = r2.cam_max_luma - r2.cam_min_luma;
      rcheck("render_probe shadow_luma_contrast", contrast1 >= 35 && contrast2 >= 35,
             "luma=[" + std::to_string(r1.cam_min_luma) + ".." + std::to_string(r1.cam_max_luma) + "] contrast=" +
               std::to_string(contrast1) + " (min>=35)");
      rcheck("render_probe --twice determinism", !r1.cam_hash.empty() && r1.cam_hash == r2.cam_hash,
             "hash=" + r1.cam_hash + (r1.cam_hash == r2.cam_hash ? " (exact match)" : (" != " + r2.cam_hash)));
    }
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    std::printf("\nrender-probe: %s (%d checks, %d failed) in %.1f ms\n", rfail == 0 ? "PASS" : "FAIL", rchecks, rfail,
                ms);
    return rfail == 0 ? 0 : 1;
  }

  JVal budgets;
  bool has_budgets = fs::is_regular_file(budget_path);
  if (has_budgets) {
    try {
      budgets = JParser(read_file(budget_path)).parse();
    } catch (const std::exception &ex) {
      std::fprintf(stderr, "FAIL: invalid %s: %s\n", budget_path.c_str(), ex.what());
      return 1;
    }
  } else if (!dump_measured) {
    std::fprintf(stderr, "FAIL: missing %s (run with --dump to generate initial measurements)\n", budget_path.c_str());
    return 1;
  }

  if (!monotone_base.empty()) {
    try {
      JVal base_j = JParser(read_file(monotone_base)).parse();
      int checked = 0;
      std::vector<std::string> violations;
      check_monotone_obj(base_j, budgets, "", checked, violations);
      if (violations.empty()) {
        std::printf("monotone-ratchet: PASS (%d budget keys verified <= base)\n", checked);
        return 0;
      }
      for (const auto &v : violations)
        std::fprintf(stderr, "  [FAIL] monotone-ratchet: %s\n", v.c_str());
      std::fprintf(stderr, "monotone-ratchet: FAIL (%zu violation(s) across %d keys)\n", violations.size(), checked);
      return 1;
    } catch (const std::exception &ex) {
      std::fprintf(stderr, "FAIL: monotone check failed: %s\n", ex.what());
      return 1;
    }
  }

  int failures = 0;
  int checks = 0;

  auto check_max_i64 = [&](const std::string &label, int64_t actual, int64_t limit) -> bool {
    ++checks;
    bool fail = actual > limit;
    if (fail)
      ++failures;
    std::printf("  [%s] %-42s actual=%-10lld budget<=%-10lld\n", fail ? "FAIL" : " ok ", label.c_str(),
                static_cast<long long>(actual), static_cast<long long>(limit));
    return !fail;
  };
  auto check_max_dbl = [&](const std::string &label, double actual, double limit) {
    ++checks;
    bool fail = actual > limit;
    if (fail)
      ++failures;
    std::printf("  [%s] %-42s actual=%-10.2f budget<=%-10.2f\n", fail ? "FAIL" : " ok ", label.c_str(), actual, limit);
  };
  auto check_bool = [&](const std::string &label, bool ok, const std::string &detail = "") {
    ++checks;
    if (!ok)
      ++failures;
    std::printf("  [%s] %-42s %s\n", ok ? " ok " : "FAIL", label.c_str(), detail.c_str());
  };

  const std::string home_prefix = builder_home_prefix();
  const auto ledger = parse_size_ledger(root / "size-ledger");

  // ==========================================================================
  // 1. Direct ELF64 Binary, Leak & Dependency Gate
  // ==========================================================================
  std::printf("=== 1. ELF64 Binary, Section, Leak & DT_NEEDED Gate ===\n");
  const std::vector<std::string> elf_targets = {
    "bin/webots-bin",
    "lib/webots/libode.so",
    "lib/controller/libController.so",
    "tests/inproc_probe/controllers/probe_ctrl/probe_ctrl.wbplugin.so",
  };
  const std::vector<std::string> banned_libs = {
    "libQt6WebSockets", "libGLU", "libQt6WebEngine", "libQt6Quick", "libQt6Multimedia",
  };

  std::map<std::string, ElfMetrics> elf_res;
  for (const auto &rel : elf_targets) {
    ElfMetrics m = inspect_elf64(root / rel, home_prefix);
    elf_res[rel] = m;
    if (!m.ok) {
      check_bool(rel, false, m.error);
      continue;
    }
    if (m.leak_hits.empty()) {
      check_bool(rel + " no_builder_or_secret_leaks", true, "0 leaks");
    } else {
      check_bool(rel + " no_builder_or_secret_leaks", false, m.leak_hits[0]);
    }
    for (const auto &lib : m.dt_needed) {
      for (const auto &ban : banned_libs) {
        if (lib.find(ban) != std::string::npos) {
          check_bool(rel + " banned DT_NEEDED", false, "found " + lib);
        }
      }
    }
    bool size_grew = false;
    if (has_budgets && budgets.has("elf") && budgets.at("elf").has(rel)) {
      const auto &b = budgets.at("elf").at(rel);
      const double sz_mul = ci_mode ? 1.18 : 1.0;
      const int64_t small_pad = ci_mode ? 256 : 0;
      const int64_t extra = ledger.count(rel) ? ledger.at(rel) : 0;
      if (!check_max_i64(rel + " file_bytes", m.file_bytes,
                         static_cast<int64_t>(std::llround(b.at("file_bytes").num() * sz_mul)) + extra))
        size_grew = true;
      if (!check_max_i64(rel + " text_bytes", m.text_bytes,
                         static_cast<int64_t>(std::llround(b.at("text_bytes").num() * sz_mul)) + extra))
        size_grew = true;
      check_max_i64(rel + " eh_frame_bytes", m.eh_frame_bytes,
                    static_cast<int64_t>(std::llround(b.at("eh_frame_bytes").num() * sz_mul)) + small_pad);
      check_max_i64(rel + " rela_dyn_bytes", m.rela_dyn_bytes,
                    static_cast<int64_t>(std::llround(b.at("rela_dyn_bytes").num() * sz_mul)) + small_pad);
      check_max_i64(rel + " exported_dynsyms", m.exported_dynsyms, b.at("exported_dynsyms").i64());
      check_max_i64(rel + " dt_needed_count", static_cast<int64_t>(m.dt_needed.size()), b.at("dt_needed_count").i64());
    }
    if (size_grew || show_blame)
      print_symbol_blame(root, rel);
  }

  // ==========================================================================
  // 2. Multi-Threaded Comment-Stripping Static Boundary, Leak & ABI v2 Gate
  // ==========================================================================
  std::printf("=== 2. Static Boundary, Repo Leak & ABI v2 Contract Gate ===\n");
  {
    std::vector<fs::path> files;
    auto collect = [&](const fs::path &dir) {
      if (!fs::is_directory(dir))
        return;
      for (auto it = fs::recursive_directory_iterator(dir); it != fs::recursive_directory_iterator(); ++it) {
        if (it->is_directory() && it->path().filename() == "build") {
          it.disable_recursion_pending();
          continue;
        }
        if (!it->is_regular_file())
          continue;
        auto ext = it->path().extension().string();
        if (ext == ".cpp" || ext == ".hpp" || ext == ".h" || ext == ".c" || it->path().filename() == "Makefile") {
          files.push_back(it->path());
        }
      }
    };
    collect(root / "src/webots");
    files.push_back(root / "tools/build.py");

    std::atomic<size_t> next_idx{0};
    std::mutex viol_mu;
    std::vector<std::string> violations;

    auto worker = [&] {
      for (;;) {
        size_t i = next_idx.fetch_add(1, std::memory_order_relaxed);
        if (i >= files.size())
          break;
        const auto &p = files[i];
        std::string rel = fs::relative(p, root).string();
        std::string raw = read_file(p);
        std::string txt =
          (rel == "tools/build.py" || p.filename() == "Makefile") ? strip_hash_comments(raw) : strip_c_comments(raw);

        auto forbid = [&](const char *needle) {
          if (txt.find(needle) != std::string::npos) {
            std::lock_guard<std::mutex> lk(viol_mu);
            violations.push_back(rel + " contains banned '" + needle + "'");
          }
        };

        if (rel == "tools/build.py") {
          forbid("-rdynamic");
          forbid("-lQt6WebSockets");
          forbid("-lGLU");
        } else if (rel == "src/webots/Makefile" || rel.rfind("src/webots/app/", 0) == 0 ||
                   rel.rfind("src/webots/gui/", 0) == 0) {
          forbid("WbTelemetry");
          forbid("WbTcpServer");
          forbid("WbRobotWindow");
          forbid("WbHttpReply");
          forbid("GL/glu.h");
          forbid("gluNewTess");
        } else if (rel.rfind("src/webots/wren/", 0) == 0) {
          forbid("GL/glu.h");
          forbid("gluNewTess");
        }
      }
    };

    unsigned nth = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (unsigned t = 0; t < nth; ++t)
      pool.emplace_back(worker);
    for (auto &th : pool)
      th.join();

    if (violations.empty()) {
      check_bool("static_boundary_scan (" + std::to_string(files.size()) + " files)", true, "0 violations");
    } else {
      for (const auto &v : violations)
        check_bool("static_boundary_scan", false, v);
    }

    int repo_scanned = 0;
    auto repo_leaks = scan_tracked_repo_leaks(root, home_prefix, repo_scanned);
    if (repo_leaks.empty()) {
      check_bool("tracked_repo_leak_scan (" + std::to_string(repo_scanned) + " files)", true, "0 leaks");
    } else {
      for (size_t i = 0; i < std::min<size_t>(5, repo_leaks.size()); ++i)
        check_bool("tracked_repo_leak_scan", false, repo_leaks[i]);
    }

    // ABI v2 header contract
    std::string inproc = read_file(root / "include/controller/c/webots/inproc.h");
    bool abi_ok =
      (inproc.find("#define WB_INPROC_ABI_VERSION 2") != std::string::npos &&
       inproc.find("sup_node_get_pose") != std::string::npos &&
       inproc.find("sup_node_get_contact_points") != std::string::npos && inproc.find("sup_set_label") != std::string::npos &&
       inproc.find("keyboard_get_key") != std::string::npos && inproc.find("mouse_get_state") != std::string::npos);
    check_bool("inproc_abi_v2_contract", abi_ok, abi_ok ? "ABI v2 intact" : "missing ABI v2 symbols");
  }

  // ==========================================================================
  // 3. Headless Runtime & Zero-Fork In-Process Probe
  // ==========================================================================
  RuntimeResult rt_med;
  if (!fast_only) {
    std::printf("=== 3. Headless Runtime & ABI v2 Probe (%d samples) ===\n", samples);
    GpuVramSampler vram_sampler;
    const GpuVramSampler *vram_ptr = ci_mode ? nullptr : &vram_sampler;
    std::vector<double> load_ms, step_us, cpu_ms;
    std::vector<int64_t> pss_kb, vram_kb, threads, peak_threads, fds, children;
    bool all_ok = true;
    for (int s = 0; s < samples; ++s) {
      auto r = run_single_probe(root, s, vram_ptr);
      if (!r.ok) {
        check_bool("runtime_probe[" + std::to_string(s) + "]", false, r.error);
        all_ok = false;
        break;
      }
      load_ms.push_back(r.load_to_first_step_ms);
      step_us.push_back(r.step_us_mean);
      cpu_ms.push_back(r.cpu_ms);
      pss_kb.push_back(r.peak_pss_kb);
      if (r.peak_vram_kb > 0)
        vram_kb.push_back(r.peak_vram_kb);
      threads.push_back(r.max_threads);
      peak_threads.push_back(r.peak_threads);
      fds.push_back(r.max_fds);
      children.push_back(r.max_controller_children);
    }
    if (all_ok) {
      rt_med.ok = true;
      rt_med.load_to_first_step_ms = median(load_ms);
      rt_med.step_us_mean = median(step_us);
      rt_med.cpu_ms = median(cpu_ms);
      rt_med.peak_pss_kb = median_i64(pss_kb);
      rt_med.peak_vram_kb = vram_kb.empty() ? 0 : median_i64(vram_kb);
      rt_med.max_threads = *std::max_element(threads.begin(), threads.end());
      rt_med.peak_threads = *std::max_element(peak_threads.begin(), peak_threads.end());
      rt_med.max_fds = *std::max_element(fds.begin(), fds.end());
      rt_med.max_controller_children = *std::max_element(children.begin(), children.end());

      check_max_i64("runtime controller_child_procs", rt_med.max_controller_children, 0);
      if (has_budgets && budgets.has("runtime")) {
        const auto &rb = budgets.at("runtime");
        const double rt_mul = ci_mode ? 2.5 : 1.0;  // shared CI runners may run on software llvmpipe/Xvfb
        check_max_dbl("runtime load_to_first_step_ms", rt_med.load_to_first_step_ms,
                      rb.at("load_to_first_step_ms").num() * rt_mul);
        check_max_dbl("runtime step_us_mean", rt_med.step_us_mean, rb.at("step_us_mean").num() * rt_mul);
        if (rb.has("cpu_ms")) {
          // Under --ci, headless Xvfb runs software Mesa llvmpipe (CPU GL rasterizer + LLVM shader JIT).
          const double cpu_mul = ci_mode ? 4.5 : 1.0;
          check_max_dbl("runtime cpu_ms", rt_med.cpu_ms, rb.at("cpu_ms").num() * cpu_mul);
        }
        // Under --ci, headless Xvfb runs software Mesa llvmpipe (libLLVM ~180 MB PSS + worker threads).
        check_max_i64("runtime peak_pss_kb", rt_med.peak_pss_kb, rb.at("peak_pss_kb").i64() + (ci_mode ? 240000 : 0));
        if (rb.has("peak_vram_kb")) {
          if (!ci_mode && rt_med.peak_vram_kb > 0) {
            check_max_i64("runtime peak_vram_kb", rt_med.peak_vram_kb, rb.at("peak_vram_kb").i64());
          } else {
            std::printf("  [skip] %-42s (no hardware GPU VRAM counter / --ci)\n", "runtime peak_vram_kb");
          }
        }
        check_max_i64("runtime max_threads", rt_med.max_threads, rb.at("max_threads").i64() + (ci_mode ? 12 : 0));
        if (rb.has("peak_threads")) {
          check_max_i64("runtime peak_threads", rt_med.peak_threads, rb.at("peak_threads").i64() + (ci_mode ? 12 : 0));
        }
        check_max_i64("runtime max_fds", rt_med.max_fds, rb.at("max_fds").i64() + (ci_mode ? 8 : 0));
      } else {
        std::printf("  [info] load_ms=%.2f step_us=%.2f cpu_ms=%.1f pss_kb=%lld vram_kb=%lld threads=%lld "
                    "peak_threads=%lld fds=%lld children=%lld\n",
                    rt_med.load_to_first_step_ms, rt_med.step_us_mean, rt_med.cpu_ms,
                    static_cast<long long>(rt_med.peak_pss_kb), static_cast<long long>(rt_med.peak_vram_kb),
                    static_cast<long long>(rt_med.max_threads), static_cast<long long>(rt_med.peak_threads),
                    static_cast<long long>(rt_med.max_fds), static_cast<long long>(rt_med.max_controller_children));
      }
    }
  }

  // ==========================================================================
  // 4. --dump or --ratchet
  // ==========================================================================
  if (dump_measured) {
    JObj root_j;
    JObj elf_j;
    for (const auto &[rel, m] : elf_res) {
      if (!m.ok)
        continue;
      JObj o;
      o["file_bytes"] = JVal(m.file_bytes);
      o["text_bytes"] = JVal(m.text_bytes);
      o["eh_frame_bytes"] = JVal(m.eh_frame_bytes);
      o["rela_dyn_bytes"] = JVal(m.rela_dyn_bytes);
      o["exported_dynsyms"] = JVal(m.exported_dynsyms);
      o["dt_needed_count"] = JVal(static_cast<int64_t>(m.dt_needed.size()));
      elf_j[rel] = JVal(std::move(o));
    }
    root_j["elf"] = JVal(std::move(elf_j));
    if (rt_med.ok) {
      JObj rt;
      rt["load_to_first_step_ms"] = JVal(std::round(rt_med.load_to_first_step_ms * 1.25 * 10.0) / 10.0);
      rt["step_us_mean"] = JVal(std::round(rt_med.step_us_mean * 1.35 * 10.0) / 10.0);
      rt["cpu_ms"] = JVal(std::round(rt_med.cpu_ms * 1.30 * 10.0) / 10.0);
      rt["peak_pss_kb"] = JVal(static_cast<int64_t>(std::llround(rt_med.peak_pss_kb * 1.12)));
      if (rt_med.peak_vram_kb > 0)
        rt["peak_vram_kb"] = JVal(static_cast<int64_t>(std::llround(rt_med.peak_vram_kb * 1.08)));
      rt["max_threads"] = JVal(rt_med.max_threads);
      rt["peak_threads"] = JVal(rt_med.peak_threads + 1);
      rt["max_fds"] = JVal(rt_med.max_fds + 4);
      root_j["runtime"] = JVal(std::move(rt));
    }
    std::string s;
    dump_jval(JVal(std::move(root_j)), s);
    s.push_back('\n');
    std::printf("\n%s", s.c_str());
    return 0;
  }

  if (ratchet) {
    if (failures > 0) {
      std::fprintf(stderr, "RATCHET REFUSED: %d check(s) failed — cannot loosen budgets.\n", failures);
      return 1;
    }
    int tightened = 0;
    auto tighten_i64 = [&](JObj &obj, const std::string &k, int64_t cand) {
      if (obj.count(k) && cand < obj[k].i64()) {
        std::printf("  [ratchet] %s: %lld -> %lld\n", k.c_str(), static_cast<long long>(obj[k].i64()),
                    static_cast<long long>(cand));
        obj[k] = JVal(cand);
        ++tightened;
      }
    };
    auto tighten_dbl = [&](JObj &obj, const std::string &k, double cand) {
      if (obj.count(k) && cand < obj[k].num() - 1e-6) {
        std::printf("  [ratchet] %s: %.2f -> %.2f\n", k.c_str(), obj[k].num(), cand);
        obj[k] = JVal(cand);
        ++tightened;
      }
    };
    if (budgets.has("elf")) {
      auto &ej = budgets.obj_mut()["elf"].obj_mut();
      for (const auto &[rel, m] : elf_res) {
        if (!m.ok || !ej.count(rel))
          continue;
        auto &b = ej[rel].obj_mut();
        tighten_i64(b, "file_bytes", m.file_bytes);
        tighten_i64(b, "text_bytes", m.text_bytes);
        tighten_i64(b, "eh_frame_bytes", m.eh_frame_bytes);
        tighten_i64(b, "rela_dyn_bytes", m.rela_dyn_bytes);
        tighten_i64(b, "exported_dynsyms", m.exported_dynsyms);
        tighten_i64(b, "dt_needed_count", static_cast<int64_t>(m.dt_needed.size()));
      }
    }
    if (rt_med.ok && budgets.has("runtime")) {
      auto &rb = budgets.obj_mut()["runtime"].obj_mut();
      tighten_dbl(rb, "load_to_first_step_ms", std::round(rt_med.load_to_first_step_ms * 1.25 * 10.0) / 10.0);
      tighten_dbl(rb, "step_us_mean", std::round(rt_med.step_us_mean * 1.35 * 10.0) / 10.0);
      tighten_dbl(rb, "cpu_ms", std::round(rt_med.cpu_ms * 1.30 * 10.0) / 10.0);
      tighten_i64(rb, "peak_pss_kb", static_cast<int64_t>(std::llround(rt_med.peak_pss_kb * 1.12)));
      if (rt_med.peak_vram_kb > 0)
        tighten_i64(rb, "peak_vram_kb", static_cast<int64_t>(std::llround(rt_med.peak_vram_kb * 1.08)));
      tighten_i64(rb, "max_threads", rt_med.max_threads);
      tighten_i64(rb, "peak_threads", rt_med.peak_threads + 1);
      tighten_i64(rb, "max_fds", rt_med.max_fds + 4);
    }
    if (tightened > 0) {
      std::string out;
      dump_jval(budgets, out);
      out.push_back('\n');
      fs::path tmp = budget_path;
      tmp += ".tmp";
      if (FILE *fp = std::fopen(tmp.c_str(), "wb")) {
        std::fwrite(out.data(), 1, out.size(), fp);
        std::fclose(fp);
        std::rename(tmp.c_str(), budget_path.c_str());
      }
      std::printf("RATCHET: tightened %d budget(s) in %s\n", tightened, budget_path.c_str());
    } else {
      std::printf("RATCHET: all budgets already at current floor.\n");
    }
    // Persist post-GC symbol snapshots for future delta blame
    for (const auto &rel : elf_targets) {
      fs::path mp = find_map_for_target(root, rel);
      if (!mp.empty()) {
        auto syms = parse_lld_map_syms(mp);
        if (!syms.empty())
          write_sym_snapshot(root / "build_ninja/gate-cache" / ("syms-" + mp.stem().string() + ".tsv"), syms);
      }
    }
  } else if (failures == 0) {
    // Seed symbol snapshots if absent so future runs immediately show deltas
    for (const auto &rel : elf_targets) {
      fs::path mp = find_map_for_target(root, rel);
      if (!mp.empty()) {
        fs::path snap_p = root / "build_ninja/gate-cache" / ("syms-" + mp.stem().string() + ".tsv");
        if (!fs::is_regular_file(snap_p)) {
          auto syms = parse_lld_map_syms(mp);
          if (!syms.empty())
            write_sym_snapshot(snap_p, syms);
        }
      }
    }
  }

  double wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
  std::printf("\nwebots-gate: %s (%d checks, %d failed) in %.1f ms\n", failures == 0 ? "PASS" : "FAIL", checks, failures,
              wall_ms);
  return failures == 0 ? 0 : 1;
}
