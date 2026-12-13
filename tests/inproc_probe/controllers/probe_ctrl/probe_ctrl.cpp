// Minimal zero-fork ABI v2 in-process probe plugin for ironlark-webots gate.
// Verifies ABI v2 loading, sensor reads, supervisor scene-graph access, per-step latency,
// and exact live /proc/self PSS, thread count, FD count, and child process count.

#include <dirent.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include <webots/inproc.h>

namespace {

  using SteadyClock = std::chrono::steady_clock;

  int64_t steady_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(SteadyClock::now().time_since_epoch()).count();
  }

  std::string read_small_file(const char *path) {
    FILE *fp = std::fopen(path, "rb");
    if (!fp)
      return {};
    char buf[8192];
    size_t n = std::fread(buf, 1, sizeof(buf) - 1, fp);
    std::fclose(fp);
    buf[n] = '\0';
    return std::string(buf, n);
  }

  int64_t parse_field_i64(const std::string &s, const char *key) {
    auto p = s.find(key);
    if (p == std::string::npos)
      return 0;
    return std::strtoll(s.c_str() + p + std::strlen(key), nullptr, 10);
  }

  int count_fds() {
    int n = 0;
    if (DIR *d = opendir("/proc/self/fd")) {
      while (auto *e = readdir(d)) {
        if (e->d_name[0] != '.')
          ++n;
      }
      closedir(d);
    }
    return n > 0 ? n - 1 : 0;  // subtract opendir's own fd
  }

  int count_children() {
    int me = static_cast<int>(getpid());
    int n = 0;
    if (DIR *d = opendir("/proc")) {
      while (auto *e = readdir(d)) {
        if (e->d_name[0] < '0' || e->d_name[0] > '9')
          continue;
        char pbuf[64];
        std::snprintf(pbuf, sizeof(pbuf), "/proc/%s/stat", e->d_name);
        std::string st = read_small_file(pbuf);
        auto rp = st.rfind(')');
        if (rp == std::string::npos)
          continue;
        char state = 0;
        int ppid = 0;
        if (std::sscanf(st.c_str() + rp + 2, "%c %d", &state, &ppid) == 2 && ppid == me)
          ++n;
      }
      closedir(d);
    }
    return n;
  }

  struct ProbeCtx {
    const WbInprocApi *api = nullptr;
    void *robot = nullptr;
    WbDeviceTag iu = 0, gyro = 0, acc = 0;
    void *self_node = nullptr;
    int target_steps = 500;
    int steps = 0;
    int64_t first_step_ns = 0;
    int64_t last_step_ns = 0;
    bool wrote_out = false;
    std::string out_path;
  };

}  // namespace

extern "C" {

__attribute__((visibility("default"))) void *wb_inproc_create(const WbInprocApi *api, void *robot) {
  if (!api || api->abi_version < 2 || !robot)
    return nullptr;
  auto *ctx = new ProbeCtx();
  ctx->api = api;
  ctx->robot = robot;
  const char *out_env = std::getenv("IRONLARK_PROBE_OUT");
  if (out_env)
    ctx->out_path = out_env;
  const char *steps_env = std::getenv("IRONLARK_PROBE_STEPS");
  if (steps_env && *steps_env)
    ctx->target_steps = std::max(10, std::atoi(steps_env));

  int dt = static_cast<int>(std::llround(api->get_basic_time_step(robot)));
  ctx->iu = api->get_device(robot, "iu");
  ctx->gyro = api->get_device(robot, "gyro");
  ctx->acc = api->get_device(robot, "acc");
  if (ctx->iu)
    api->device_enable(robot, ctx->iu, dt);
  if (ctx->gyro)
    api->device_enable(robot, ctx->gyro, dt);
  if (ctx->acc)
    api->device_enable(robot, ctx->acc, dt);
  ctx->self_node = api->sup_get_from_def(robot, "PROBE_BOT");
  api->sup_set_sim_mode(robot, 2);  // FAST
  return ctx;
}

__attribute__((visibility("default"))) int wb_inproc_step(void *vctx, int /*dt_ms*/) {
  auto *ctx = static_cast<ProbeCtx *>(vctx);
  if (!ctx || ctx->api->should_stop(ctx->robot))
    return -1;
  int64_t now_ns = steady_ns();
  if (ctx->steps == 0)
    ctx->first_step_ns = now_ns;
  ctx->last_step_ns = now_ns;

  double q[4] = {}, pos[3] = {}, vel[6] = {};
  if (ctx->iu)
    ctx->api->imu_get_quaternion(ctx->robot, ctx->iu, q);
  if (ctx->gyro)
    (void)ctx->api->gyro_get_values(ctx->robot, ctx->gyro);
  if (ctx->acc)
    (void)ctx->api->accel_get_values(ctx->robot, ctx->acc);
  if (ctx->self_node) {
    ctx->api->sup_node_get_position(ctx->self_node, pos);
    ctx->api->sup_node_get_velocity(ctx->self_node, vel);
  }

  ++ctx->steps;
  if (ctx->steps >= ctx->target_steps && !ctx->wrote_out) {
    ctx->wrote_out = true;
    double step_us = (ctx->steps > 1) ? static_cast<double>(ctx->last_step_ns - ctx->first_step_ns) /
                                          static_cast<double>((ctx->steps - 1) * 1000) :
                                        0.0;
    double sim_t = ctx->api->get_time(ctx->robot);
    std::string smaps = read_small_file("/proc/self/smaps_rollup");
    std::string status = read_small_file("/proc/self/status");
    int64_t pss_kb = parse_field_i64(smaps, "Pss:");
    int64_t rss_kb = parse_field_i64(smaps, "Rss:");
    int64_t threads = parse_field_i64(status, "Threads:");
    int fds = count_fds();
    int children = count_children();

    if (!ctx->out_path.empty()) {
      std::string tmp = ctx->out_path + ".tmp";
      if (FILE *fp = std::fopen(tmp.c_str(), "wb")) {
        std::fprintf(fp,
                     "{\"abi_version\":%d,\"steps\":%d,\"sim_time_s\":%.6f,"
                     "\"first_step_ns\":%lld,\"step_us_mean\":%.3f,"
                     "\"has_self_node\":%s,\"pos_z\":%.4f,\"imu_q_norm\":%.4f,"
                     "\"pss_kb\":%lld,\"rss_kb\":%lld,\"threads\":%lld,\"fds\":%d,\"children\":%d}\n",
                     ctx->api->abi_version, ctx->steps, sim_t, static_cast<long long>(ctx->first_step_ns), step_us,
                     ctx->self_node ? "true" : "false", pos[2],
                     std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), static_cast<long long>(pss_kb),
                     static_cast<long long>(rss_kb), static_cast<long long>(threads), fds, children);
        std::fclose(fp);
        std::rename(tmp.c_str(), ctx->out_path.c_str());
      }
    }
    return -1;
  }
  return 2;
}

__attribute__((visibility("default"))) void wb_inproc_destroy(void *vctx) {
  delete static_cast<ProbeCtx *>(vctx);
}

}  // extern "C"
