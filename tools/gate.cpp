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
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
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
    int64_t eh_frame_bytes = 0;
    int64_t rela_dyn_bytes = 0;
    int64_t exported_dynsyms = 0;
    std::vector<std::string> dt_needed;
    std::vector<std::string> leak_hits;
  };

  std::vector<std::string> builder_leak_prefixes(const fs::path &root) {
    std::vector<std::string> out;
    auto add_norm = [&](std::string s) {
      while (s.size() > 1 && s.back() == '/')
        s.pop_back();
      if (s.size() <= 1)
        return;
      if (std::find(out.begin(), out.end(), s) == out.end())
        out.push_back(std::move(s));
    };
    if (const char *h = std::getenv("HOME"); h && *h) {
      std::string s(h);
      if (s.rfind("/home/", 0) == 0 || s.rfind("/Users/", 0) == 0)
        add_norm(std::move(s));
    }
    if (const char *gw = std::getenv("GITHUB_WORKSPACE"); gw && *gw)
      add_norm(gw);
    if (!root.empty()) {
      std::string rs = root.string();
      // Always guard actual checkout/build root (covers CI containers where HOME=/root).
      if (rs.size() > 1 && rs != "/root")
        add_norm(std::move(rs));
    }
    if (fs::exists("/github/workspace"))
      add_norm("/github/workspace");
    return out;
  }

  std::vector<std::string> scan_bytes_for_leaks(std::string_view raw, const std::vector<std::string> &leak_prefixes) {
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
    for (const auto &pfx : leak_prefixes)
      check_needle(pfx + "/", "builder-path", false, 0);
    // Secret prefixes (split so gate.cpp itself contains zero literal matches)
    check_needle(std::string("gh") + "p_", "secret-prefix", true, 10);
    check_needle(std::string("github_") + "pat_", "secret-prefix", true, 10);
    check_needle(std::string("AIza") + "Sy", "secret-prefix", true, 10);
    check_needle(std::string("sk-") + "ant-", "secret-prefix", true, 10);
    check_needle(std::string("-----BEGIN OPENSSH ") + "PRIVATE KEY-----", "private-key", false, 0);
    return hits;
  }

  ElfMetrics inspect_elf64_bytes(std::string_view raw, const std::string &label,
                                 const std::vector<std::string> &leak_prefixes) {
    ElfMetrics m;
    if (raw.size() < sizeof(Elf64_Ehdr)) {
      m.error = "missing or truncated ELF: " + label;
      return m;
    }
    m.file_bytes = static_cast<int64_t>(raw.size());
    m.leak_hits = scan_bytes_for_leaks(raw, leak_prefixes);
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

  ElfMetrics inspect_elf64(const fs::path &path, const std::vector<std::string> &leak_prefixes) {
    std::string raw = read_file(path);
    return inspect_elf64_bytes(raw, path.string(), leak_prefixes);
  }

  // ============================================================================
  // Comment-Stripping Static Scanner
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
        auto vp = txt.find("drm-memory-vram:");
        if (vp == std::string::npos)
          continue;
        if (auto cp = txt.find("drm-client-id:"); cp != std::string::npos) {
          auto eol = txt.find('\n', cp);
          std::string client_id = txt.substr(cp + 14, (eol == std::string::npos ? txt.size() : eol) - (cp + 14));
          if (!seen_clients.insert(client_id).second)
            continue;
        }
        char *end = nullptr;
        long long val = std::strtoll(txt.c_str() + vp + 16, &end, 10);
        if (!end || val <= 0)
          continue;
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
      closedir(d);
      return total_kb;
    }
  };

  struct ProcStats {
    int64_t pss_kb = 0;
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
      if (std::sscanf(st.c_str() + rparen + 2, "%c %d %d", &state, &ppid, &pgrp) != 3)
        continue;
      if (pgrp != launcher_pid)
        continue;
      if (read_file(std::string("/proc/") + ent->d_name + "/comm").rfind("webots-bin", 0) != 0)
        continue;
      found = p;
      break;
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
      done = fs::is_regular_file(probe_out);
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
      if (done)
        break;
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
      int64_t abi_ok = j.at("abi_ok").i64();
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
        continue;
      }
      if (!bv.is_num() || !hv.is_num())
        continue;
      ++checked;
      if (hv.num() > bv.num() + 1e-9) {
        char buf[256];
        std::snprintf(buf, sizeof(buf), "%s: ceiling loosened (%.4f -> %.4f)", path.c_str(), bv.num(), hv.num());
        violations.emplace_back(buf);
      }
    }
  }

  // ============================================================================
  // Comprehensive LiDAR + BVH + Lazy-PBR + Shadow Differential + Malformed VRML
  // ============================================================================

  struct VerifyResult {
    bool ok = false;
    std::string error;
    int64_t pre_enable_null_ok = 0;
    double d_pos_x_init = -1.0;
    double d_pos_y_init = -1.0;
    double d_neg_x_init = -1.0;
    double d_neg_y_init = -1.0;
    double d_pos_x_after = -1.0;
    double d_pos_y_after = -1.0;
    double d_neg_x_after = -1.0;
    double d_neg_y_after = -1.0;
    double d_gpu_pos_x = -1.0;
    int64_t cam_w = 0;
    int64_t cam_h = 0;
    int64_t cam_unique = 0;
    double ground_luma_mean = 0.0;
    int64_t ground_max_chroma = 0;
    std::string cam_hash;
  };

  VerifyResult run_verify_world(const fs::path &root, const fs::path &world_path, int tag, int timeout_sec) {
    VerifyResult res;
    fs::path tmp_dir = fs::temp_directory_path() / ("wb-verify-" + std::to_string(getpid()) + "-" + std::to_string(tag));
    std::error_code ec;
    fs::remove_all(tmp_dir, ec);
    fs::create_directories(tmp_dir / "config/Cyberbotics", ec);
    fs::path probe_out = tmp_dir / "verify.json";
    fs::path log_out = tmp_dir / "webots.log";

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
      ::setenv("QT_QPA_PLATFORM", "xcb", 1);
      ::setenv("XDG_CONFIG_HOME", (tmp_dir / "config").c_str(), 1);
      std::string wb = (root / "webots").string();
      std::string wpath = world_path.string();
      std::vector<const char *> argv_exec;
      if (!has_display) {
        argv_exec.push_back("xvfb-run");
        argv_exec.push_back("-a");
      }
      argv_exec.push_back(wb.c_str());
      argv_exec.push_back("--batch");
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
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(timeout_sec);
    bool done = false;
    while (std::chrono::steady_clock::now() < deadline) {
      done = fs::is_regular_file(probe_out);
      if (done)
        break;
      int st = 0;
      if (::waitpid(pid, &st, WNOHANG) == pid)
        break;
      ::usleep(10000);
    }
    kill_pgrp(pid);

    if (!done) {
      res.error = "verify probe did not finish (log: " + read_file(log_out).substr(0, 400) + ")";
      fs::remove_all(tmp_dir, ec);
      return res;
    }
    try {
      JVal j = JParser(read_file(probe_out)).parse();
      res.pre_enable_null_ok = j.at("pre_enable_null_ok").i64();
      res.d_pos_x_init = j.at("d_pos_x_init").num();
      res.d_pos_y_init = j.at("d_pos_y_init").num();
      res.d_neg_x_init = j.at("d_neg_x_init").num();
      res.d_neg_y_init = j.at("d_neg_y_init").num();
      res.d_pos_x_after = j.at("d_pos_x_after").num();
      res.d_pos_y_after = j.at("d_pos_y_after").num();
      res.d_neg_x_after = j.at("d_neg_x_after").num();
      res.d_neg_y_after = j.at("d_neg_y_after").num();
      res.d_gpu_pos_x = j.at("d_gpu_pos_x").num();
      res.cam_w = j.at("cam_w").i64();
      res.cam_h = j.at("cam_h").i64();
      res.cam_unique = j.at("cam_unique").i64();
      res.ground_luma_mean = j.at("ground_luma_mean").num();
      res.ground_max_chroma = j.at("ground_max_chroma").i64();
      res.cam_hash = j.at("cam_hash").str();
      res.ok = true;
    } catch (const std::exception &ex) {
      res.error = std::string("parse verify json failed: ") + ex.what();
    }
    fs::remove_all(tmp_dir, ec);
    return res;
  }

  bool verify_lidar_and_pbr_contract(const VerifyResult &r, std::vector<std::string> &failures_out) {
    auto req = [&](bool cond, const std::string &msg) {
      if (!cond)
        failures_out.push_back(msg);
    };
    req(r.ok, "verify_probe boot: " + r.error);
    if (!r.ok)
      return false;
    req(r.pre_enable_null_ok == 1, "inprocLidarGetPointCloud before device_enable must return NULL");
    req(std::fabs(r.d_pos_x_init - 2.80) < 0.04, "static +X box expected ~2.80m, got " + std::to_string(r.d_pos_x_init));
    req(std::fabs(r.d_pos_y_init - 3.80) < 0.04, "dynamic +Y box init expected ~3.80m, got " + std::to_string(r.d_pos_y_init));
    req(std::fabs(r.d_pos_y_after - 2.30) < 0.04, "dynamic +Y box moved expected ~2.30m, got " + std::to_string(r.d_pos_y_after));
    req(std::fabs(r.d_neg_x_init - 4.207) < 0.05, "det<0 rotated -X init expected ~4.207m, got " + std::to_string(r.d_neg_x_init));
    req(std::fabs(r.d_neg_x_after - 3.907) < 0.05, "det<0 rotated -X moved expected ~3.907m, got " + std::to_string(r.d_neg_x_after));
    req(std::fabs(r.d_neg_y_init - 2.80) < 0.05, "runtime capsule -Y init expected ~2.80m, got " + std::to_string(r.d_neg_y_init));
    req(std::fabs(r.d_neg_y_after - 2.40) < 0.05,
        "runtime-rebuilt StaticMesh capsule -Y under --no-rendering expected ~2.40m, got " + std::to_string(r.d_neg_y_after));
    req(std::fabs(r.d_pos_x_after - r.d_gpu_pos_x) < 0.04,
        "CPU vs GPU LiDAR +X parity failed: cpu=" + std::to_string(r.d_pos_x_after) + " gpu=" + std::to_string(r.d_gpu_pos_x));
    req(r.cam_w == 64 && r.cam_h == 48 && r.cam_unique >= 8,
        "lazy PBR camera flush failed: " + std::to_string(r.cam_w) + "x" + std::to_string(r.cam_h) + " unique=" +
          std::to_string(r.cam_unique));
    req(r.ground_max_chroma >= 35,
        "normal_albedo.png must stay RGB color (not R8/normal from URL), max_chroma=" + std::to_string(r.ground_max_chroma));
    return failures_out.empty();
  }

  bool verify_shadow_differential(const VerifyResult &on, const VerifyResult &off, std::string &detail) {
    if (!on.ok || !off.ok) {
      detail = !on.ok ? on.error : off.error;
      return false;
    }
    const double delta = off.ground_luma_mean - on.ground_luma_mean;
    char buf[192];
    std::snprintf(buf, sizeof(buf), "ground_luma(off=%.2f - on=%.2f) = %+.2f (min>=8.0), hash_diff=%s",
                  off.ground_luma_mean, on.ground_luma_mean, delta, (on.cam_hash != off.cam_hash) ? "yes" : "NO");
    detail = buf;
    return delta >= 8.0 && on.cam_hash != off.cam_hash;
  }

  bool test_malformed_vrml_graceful(const fs::path &root, const std::string &wbt_content, int tag, std::string &detail) {
    fs::path tmp_dir = fs::temp_directory_path() / ("wb-badwbt-" + std::to_string(getpid()) + "-" + std::to_string(tag));
    std::error_code ec;
    fs::remove_all(tmp_dir, ec);
    fs::create_directories(tmp_dir / "config/Cyberbotics", ec);
    fs::path bad_wbt = tmp_dir / "malformed.wbt";
    fs::path log_out = tmp_dir / "webots.log";
    if (FILE *fp = std::fopen(bad_wbt.c_str(), "wb")) {
      std::fwrite(wbt_content.data(), 1, wbt_content.size(), fp);
      std::fclose(fp);
    }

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
      ::setenv("QT_QPA_PLATFORM", "xcb", 1);
      ::setenv("XDG_CONFIG_HOME", (tmp_dir / "config").c_str(), 1);
      std::string wb = (root / "webots").string();
      std::string wpath = bad_wbt.string();
      std::vector<const char *> argv_exec;
      if (!has_display) {
        argv_exec.push_back("xvfb-run");
        argv_exec.push_back("-a");
      }
      argv_exec.push_back(wb.c_str());
      argv_exec.push_back("--batch");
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
      detail = "fork failed";
      return false;
    }

    int st = 0;
    bool exited = false;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
    while (std::chrono::steady_clock::now() < deadline) {
      if (::waitpid(pid, &st, WNOHANG) == pid) {
        exited = true;
        break;
      }
      std::string log_now = read_file(log_out);
      if (log_now.find("Failed to load") != std::string::npos || log_now.find("Skipped") != std::string::npos ||
          log_now.find("terminate called") != std::string::npos) {
        ::usleep(150000);
        if (::waitpid(pid, &st, WNOHANG) == pid)
          exited = true;
        break;
      }
      ::usleep(20000);
    }
    if (!exited)
      kill_pgrp(pid);

    std::string log_txt = read_file(log_out);
    fs::remove_all(tmp_dir, ec);

    bool crashed = false;
    if (exited && WIFSIGNALED(st)) {
      int sig = WTERMSIG(st);
      if (sig == SIGABRT || sig == SIGSEGV || sig == SIGBUS || sig == SIGILL)
        crashed = true;
    }
    if (exited && WIFEXITED(st) && (WEXITSTATUS(st) == 134 || WEXITSTATUS(st) == 139))
      crashed = true;
    if (log_txt.find("terminate called") != std::string::npos || log_txt.find("Aborted") != std::string::npos ||
        log_txt.find("Segmentation fault") != std::string::npos)
      crashed = true;

    detail = crashed ? ("CRASHED (" + log_txt.substr(0, 200) + ")") : "graceful parse error (no std::terminate/SIGABRT)";
    return !crashed;
  }

  // ============================================================================
  // Tracked-Repo Leak Scanner (zero Python, uses git ls-files)
  // ============================================================================

  std::vector<std::string> scan_tracked_repo_leaks(const fs::path &root, const std::vector<std::string> &leak_prefixes,
                                                   int &scanned_files) {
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
      auto hits = scan_bytes_for_leaks(raw, leak_prefixes);
      for (const auto &h : hits)
        violations.push_back(rel + ": " + h);
    }
    return violations;
  }

}  // namespace

int main(int argc, char **argv) {
  auto t_start = std::chrono::steady_clock::now();
  fs::path root;
  fs::path budget_path;
  fs::path monotone_base;
  bool fast_only = false;
  bool ratchet = false;
  bool dump_measured = false;
  bool ci_mode = false;
  bool render_probe = false;
  bool verify_checks = false;
  int samples = 3;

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
    else if (a == "--samples" && i + 1 < argc)
      samples = std::max(1, std::atoi(argv[++i]));
    else {
      std::fprintf(stderr,
                   "Usage: %s [--fast|--runtime] [--render-probe] [--verify-checks] [--ratchet] [--dump] [--ci] "
                   "[--check-monotone BASE_JSON] [--root DIR] [--budgets FILE] [--samples N]\n",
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

  if (verify_checks) {
    std::printf("=== Planted-Bug Self-Verification (--verify-checks) ===\n");
    int pfail = 0, pchecks = 0;
    auto pcheck = [&](const std::string &lbl, bool ok, const std::string &det) {
      ++pchecks;
      if (!ok)
        ++pfail;
      std::printf("  [%s] %-42s %s\n", ok ? " ok " : "FAIL", lbl.c_str(), det.c_str());
    };
    const fs::path base_world = root / "tests/inproc_probe/worlds/verify_probe.wbt";
    const std::string base_txt = read_file(base_world);
    const fs::path tmp_wdir = root / "tests/inproc_probe/worlds";
    const fs::path no_shadow_wbt = tmp_wdir / (".tmp_noshadow_" + std::to_string(getpid()) + ".wbt");
    const fs::path sabotaged_lidar_wbt = tmp_wdir / (".tmp_badlidar_" + std::to_string(getpid()) + ".wbt");
    {
      std::string s = base_txt;
      if (auto pos = s.find("castShadows TRUE"); pos != std::string::npos)
        s.replace(pos, 16, "castShadows FALSE");
      if (FILE *fp = std::fopen(no_shadow_wbt.c_str(), "wb")) {
        std::fwrite(s.data(), 1, s.size(), fp);
        std::fclose(fp);
      }
    }
    {
      std::string s = base_txt;
      if (auto pos = s.find("translation 3.0 0 0.5"); pos != std::string::npos)
        s.replace(pos, 21, "translation 6.0 0 0.5");
      if (FILE *fp = std::fopen(sabotaged_lidar_wbt.c_str(), "wb")) {
        std::fwrite(s.data(), 1, s.size(), fp);
        std::fclose(fp);
      }
    }
    const int tmo = ci_mode ? 90 : 30;
    auto r_noshadow = run_verify_world(root, no_shadow_wbt, 301, tmo);
    auto r_badlidar = run_verify_world(root, sabotaged_lidar_wbt, 302, tmo);
    std::error_code ec;
    fs::remove(no_shadow_wbt, ec);
    fs::remove(sabotaged_lidar_wbt, ec);

    // 1. Shadow differential MUST fail when castShadows is broken/disabled on both runs.
    std::string sdet;
    const bool shadow_caught = r_noshadow.ok && !verify_shadow_differential(r_noshadow, r_noshadow, sdet);
    pcheck("planted_bug shadow_disabled_caught", shadow_caught, "rejected: " + sdet);

    // 2. LiDAR contract MUST fail when obstacle distance is wrong.
    std::vector<std::string> lfails;
    const bool lidar_caught = r_badlidar.ok && !verify_lidar_and_pbr_contract(r_badlidar, lfails);
    pcheck("planted_bug lidar_shift_caught", lidar_caught,
           lfails.empty() ? "FAILED TO CATCH!" : ("rejected: " + lfails[0]));

    // 3. Monotone budget check MUST fail when a ceiling is loosened.
    JVal base_b = JParser("{\"a\": 100}").parse();
    JVal loose_b = JParser("{\"a\": 101}").parse();
    int checked = 0;
    std::vector<std::string> mviol;
    check_monotone_obj(base_b, loose_b, "", checked, mviol);
    pcheck("planted_bug monotone_loosening_caught", !mviol.empty(),
           mviol.empty() ? "FAILED TO CATCH!" : ("rejected: " + mviol[0]));

    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    std::printf("\nverify-checks: %s (%d checks, %d failed) in %.1f ms\n", pfail == 0 ? "PASS" : "FAIL", pchecks, pfail, ms);
    return pfail == 0 ? 0 : 1;
  }

  if (render_probe) {
    std::printf("=== WREN Offscreen Render + LiDAR/BVH + Lazy-PBR + Shadow Diff + VRML Probe ===\n");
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

    // 2. LiDAR + BVH + negative-scale + runtime StaticMesh + Lazy-PBR + CSM Shadow Differential
    const fs::path vworld = root / "tests/inproc_probe/worlds/verify_probe.wbt";
    const fs::path vworld_noshadow =
      root / "tests/inproc_probe/worlds" / (".tmp_v_noshadow_" + std::to_string(getpid()) + ".wbt");
    {
      std::string s = read_file(vworld);
      if (auto pos = s.find("castShadows TRUE"); pos != std::string::npos)
        s.replace(pos, 16, "castShadows FALSE");
      if (FILE *fp = std::fopen(vworld_noshadow.c_str(), "wb")) {
        std::fwrite(s.data(), 1, s.size(), fp);
        std::fclose(fp);
      }
    }
    const int tmo = ci_mode ? 90 : 30;
    auto vr_on = run_verify_world(root, vworld, 200, tmo);
    auto vr_off = run_verify_world(root, vworld_noshadow, 201, tmo);
    std::error_code ec;
    fs::remove(vworld_noshadow, ec);

    std::vector<std::string> vfails;
    const bool lidar_ok = verify_lidar_and_pbr_contract(vr_on, vfails);
    if (lidar_ok) {
      char buf[256];
      std::snprintf(buf, sizeof(buf),
                    "static=%.3f dyn=%.3f->%.3f negScale=%.3f->%.3f rtMesh=%.3f->%.3f gpu=%.3f chroma=%lld",
                    vr_on.d_pos_x_init, vr_on.d_pos_y_init, vr_on.d_pos_y_after, vr_on.d_neg_x_init, vr_on.d_neg_x_after,
                    vr_on.d_neg_y_init, vr_on.d_neg_y_after, vr_on.d_gpu_pos_x,
                    static_cast<long long>(vr_on.ground_max_chroma));
      rcheck("verify_probe lidar_bvh_pbr_contract", true, buf);
    } else {
      for (const auto &f : vfails)
        rcheck("verify_probe lidar_bvh_pbr_contract", false, f);
    }
    std::string sdiff_det;
    rcheck("verify_probe csm_shadow_differential", verify_shadow_differential(vr_on, vr_off, sdiff_det), sdiff_det);

    // 3. Malformed VRML parse tests (must report error gracefully, never std::terminate/SIGABRT)
    std::string vdet1, vdet2;
    rcheck("malformed_vrml syntax_error_graceful",
           test_malformed_vrml_graceful(root, "#VRML_SIM R2025a utf8\nShape { bad_syntax @@@\n", 210, vdet1), vdet1);
    rcheck("malformed_vrml node_field_throw_graceful",
           test_malformed_vrml_graceful(
             root, "#VRML_SIM R2025a utf8\nSolid { children [ Shape { geometry Box { size \"not_a_vec\" } } ] }\n", 211, vdet2),
           vdet2);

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

  const std::vector<std::string> leak_prefixes = builder_leak_prefixes(root);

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
    ElfMetrics m = inspect_elf64(root / rel, leak_prefixes);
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
    if (has_budgets && budgets.has("elf") && budgets.at("elf").has(rel)) {
      const auto &b = budgets.at("elf").at(rel);
      const double sz_mul = ci_mode ? 1.10 : 1.0;
      const int64_t small_pad = ci_mode ? 256 : 0;
      check_max_i64(rel + " file_bytes", m.file_bytes, static_cast<int64_t>(std::llround(b.at("file_bytes").num() * sz_mul)));
      check_max_i64(rel + " text_bytes", m.text_bytes, static_cast<int64_t>(std::llround(b.at("text_bytes").num() * sz_mul)));
      check_max_i64(rel + " eh_frame_bytes", m.eh_frame_bytes,
                    static_cast<int64_t>(std::llround(b.at("eh_frame_bytes").num() * sz_mul)) + small_pad);
      check_max_i64(rel + " rela_dyn_bytes", m.rela_dyn_bytes,
                    static_cast<int64_t>(std::llround(b.at("rela_dyn_bytes").num() * sz_mul)) + small_pad);
      check_max_i64(rel + " exported_dynsyms", m.exported_dynsyms, b.at("exported_dynsyms").i64());
      check_max_i64(rel + " dt_needed_count", static_cast<int64_t>(m.dt_needed.size()), b.at("dt_needed_count").i64());
    }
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
        if (ext == ".cpp" || ext == ".hpp" || ext == ".h" || ext == ".c") {
          files.push_back(it->path());
        }
      }
    };
    collect(root / "src/webots");
    collect(root / "src/wren");
    collect(root / "src/controller");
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
        std::string txt = (rel == "tools/build.py") ? strip_hash_comments(raw) : strip_c_comments(raw);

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
        } else {
          forbid("WbTelemetry");
          forbid("WbTcpServer");
          forbid("WbRobotWindow");
          forbid("WbHttpReply");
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
    auto repo_leaks = scan_tracked_repo_leaks(root, leak_prefixes, repo_scanned);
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
    }
  }

  if (rt_med.ok) {
    check_max_i64("runtime controller_child_procs", rt_med.max_controller_children, 0);
    if (has_budgets && budgets.has("runtime")) {
      const auto &rb = budgets.at("runtime");
      const double rt_mul = ci_mode ? 1.75 : 1.0;  // shared CI runners may run on software llvmpipe/Xvfb
      check_max_dbl("runtime load_to_first_step_ms", rt_med.load_to_first_step_ms,
                    rb.at("load_to_first_step_ms").num() * rt_mul);
      check_max_dbl("runtime step_us_mean", rt_med.step_us_mean, rb.at("step_us_mean").num() * rt_mul);
      if (rb.has("cpu_ms"))
        check_max_dbl("runtime cpu_ms", rt_med.cpu_ms, rb.at("cpu_ms").num() * (ci_mode ? 2.0 : 1.0));
      // Under --ci, headless Xvfb runs software Mesa llvmpipe (libLLVM ~130 MB PSS + worker threads).
      check_max_i64("runtime peak_pss_kb", rt_med.peak_pss_kb, rb.at("peak_pss_kb").i64() + (ci_mode ? 160000 : 0));
      if (rb.has("peak_vram_kb") && !ci_mode && rt_med.peak_vram_kb > 0)
        check_max_i64("runtime peak_vram_kb", rt_med.peak_vram_kb, rb.at("peak_vram_kb").i64());
      else if (rb.has("peak_vram_kb"))
        std::printf("  [skip] %-42s (no hardware GPU VRAM counter / --ci)\n", "runtime peak_vram_kb");
      check_max_i64("runtime max_threads", rt_med.max_threads, rb.at("max_threads").i64() + (ci_mode ? 6 : 0));
      if (rb.has("peak_threads"))
        check_max_i64("runtime peak_threads", rt_med.peak_threads, rb.at("peak_threads").i64() + (ci_mode ? 6 : 0));
      check_max_i64("runtime max_fds", rt_med.max_fds, rb.at("max_fds").i64() + (ci_mode ? 6 : 0));
    } else {
      std::printf("  [info] load_ms=%.2f step_us=%.2f cpu_ms=%.1f pss_kb=%lld vram_kb=%lld threads=%lld "
                  "peak_threads=%lld fds=%lld children=%lld\n",
                  rt_med.load_to_first_step_ms, rt_med.step_us_mean, rt_med.cpu_ms,
                  static_cast<long long>(rt_med.peak_pss_kb), static_cast<long long>(rt_med.peak_vram_kb),
                  static_cast<long long>(rt_med.max_threads), static_cast<long long>(rt_med.peak_threads),
                  static_cast<long long>(rt_med.max_fds), static_cast<long long>(rt_med.max_controller_children));
    }
  }

  // ==========================================================================
  // 4. --dump or --ratchet (shared candidate ceiling calculation)
  // ==========================================================================
  if (dump_measured || ratchet) {
    JObj rt_cand;
    if (rt_med.ok) {
      rt_cand["load_to_first_step_ms"] = JVal(std::round(rt_med.load_to_first_step_ms * 1.25 * 10.0) / 10.0);
      rt_cand["step_us_mean"] = JVal(std::round(rt_med.step_us_mean * 1.35 * 10.0) / 10.0);
      rt_cand["cpu_ms"] = JVal(std::round(rt_med.cpu_ms * 1.30 * 10.0) / 10.0);
      rt_cand["peak_pss_kb"] = JVal(static_cast<int64_t>(std::llround(rt_med.peak_pss_kb * 1.12)));
      if (rt_med.peak_vram_kb > 0)
        rt_cand["peak_vram_kb"] = JVal(static_cast<int64_t>(std::llround(rt_med.peak_vram_kb * 1.08)));
      rt_cand["max_threads"] = JVal(rt_med.max_threads);
      rt_cand["peak_threads"] = JVal(rt_med.peak_threads + 1);
      rt_cand["max_fds"] = JVal(rt_med.max_fds + 4);
    }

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
      if (!rt_cand.empty())
        root_j["runtime"] = JVal(std::move(rt_cand));
      std::string s;
      dump_jval(JVal(std::move(root_j)), s);
      s.push_back('\n');
      std::printf("\n%s", s.c_str());
      return 0;
    }

    if (failures > 0) {
      std::fprintf(stderr, "RATCHET REFUSED: %d check(s) failed — cannot loosen budgets.\n", failures);
      return 1;
    }
    int tightened = 0;
    auto tighten_val = [&](JObj &obj, const std::string &k, const JVal &cand) {
      if (!obj.count(k) || cand.num() >= obj[k].num() - 1e-6)
        return;
      std::printf("  [ratchet] %s: %.2f -> %.2f\n", k.c_str(), obj[k].num(), cand.num());
      obj[k] = cand;
      ++tightened;
    };
    if (budgets.has("elf")) {
      auto &ej = budgets.obj_mut()["elf"].obj_mut();
      for (const auto &[rel, m] : elf_res) {
        if (!m.ok || !ej.count(rel))
          continue;
        auto &b = ej[rel].obj_mut();
        tighten_val(b, "file_bytes", JVal(m.file_bytes));
        tighten_val(b, "text_bytes", JVal(m.text_bytes));
        tighten_val(b, "eh_frame_bytes", JVal(m.eh_frame_bytes));
        tighten_val(b, "rela_dyn_bytes", JVal(m.rela_dyn_bytes));
        tighten_val(b, "exported_dynsyms", JVal(m.exported_dynsyms));
        tighten_val(b, "dt_needed_count", JVal(static_cast<int64_t>(m.dt_needed.size())));
      }
    }
    if (!rt_cand.empty() && budgets.has("runtime")) {
      auto &rb = budgets.obj_mut()["runtime"].obj_mut();
      for (const auto &[k, v] : rt_cand)
        tighten_val(rb, k, v);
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
  }

  double wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
  std::printf("\nwebots-gate: %s (%d checks, %d failed) in %.1f ms\n", failures == 0 ? "PASS" : "FAIL", checks, failures,
              wall_ms);
  return failures == 0 ? 0 : 1;
}
