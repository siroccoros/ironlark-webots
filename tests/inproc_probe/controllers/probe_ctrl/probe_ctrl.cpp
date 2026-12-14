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

#include <webots/inproc.h>

namespace {

  using SteadyClock = std::chrono::steady_clock;

  int64_t steady_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(SteadyClock::now().time_since_epoch()).count();
  }

  size_t read_small_file(const char *path, char *buf, size_t cap) {
    FILE *fp = std::fopen(path, "rb");
    if (!fp) {
      buf[0] = '\0';
      return 0;
    }
    size_t n = std::fread(buf, 1, cap - 1, fp);
    std::fclose(fp);
    buf[n] = '\0';
    return n;
  }

  int64_t parse_field_i64(const char *s, const char *key) {
    const char *p = std::strstr(s, key);
    if (!p)
      return 0;
    return std::strtoll(p + std::strlen(key), nullptr, 10);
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
        char pbuf[64], st[512];
        std::snprintf(pbuf, sizeof(pbuf), "/proc/%s/stat", e->d_name);
        read_small_file(pbuf, st, sizeof(st));
        const char *rp = std::strrchr(st, ')');
        if (!rp)
          continue;
        char state = 0;
        int ppid = 0;
        if (std::sscanf(rp + 2, "%c %d", &state, &ppid) == 2 && ppid == me)
          ++n;
      }
      closedir(d);
    }
    return n;
  }

  struct ProbeCtx {
    const WbInprocApi *api = nullptr;
    void *robot = nullptr;
    WbDeviceTag iu = 0, gyro = 0, acc = 0, cam = 0;
    void *self_node = nullptr;
    int target_steps = 500;
    int steps = 0;
    int abi_checks_ok = 1;
    int64_t first_step_ns = 0;
    int64_t last_step_ns = 0;
    bool wrote_out = false;
    char out_path[512] = {};
  };

}  // namespace

extern "C" {

__attribute__((visibility("default"))) void *wb_inproc_create(const WbInprocApi *api, void *robot) {
  if (!api || api->abi_version < 2 || !robot)
    return nullptr;
  auto *ctx = static_cast<ProbeCtx *>(std::calloc(1, sizeof(ProbeCtx)));
  if (!ctx)
    return nullptr;
  ctx->target_steps = 500;
  ctx->abi_checks_ok = 1;
  ctx->api = api;
  ctx->robot = robot;
  if (const char *out_env = std::getenv("IRONLARK_PROBE_OUT"))
    std::snprintf(ctx->out_path, sizeof(ctx->out_path), "%s", out_env);
  const char *steps_env = std::getenv("IRONLARK_PROBE_STEPS");
  if (steps_env && *steps_env) {
    int st = std::atoi(steps_env);
    ctx->target_steps = st > 10 ? st : 10;
  }

  int dt = static_cast<int>(std::llround(api->get_basic_time_step(robot)));
  ctx->iu = api->get_device(robot, "iu");
  ctx->gyro = api->get_device(robot, "gyro");
  ctx->acc = api->get_device(robot, "acc");
  ctx->cam = api->get_device(robot, "cam");
  if (ctx->iu)
    api->device_enable(robot, ctx->iu, dt);
  if (ctx->gyro)
    api->device_enable(robot, ctx->gyro, dt);
  if (ctx->acc)
    api->device_enable(robot, ctx->acc, dt);
  if (ctx->cam)
    api->device_enable(robot, ctx->cam, 20);
  // ABI v2 negative/boundary contract checks (must never crash or return bogus handles)
  if (api->get_device(robot, "__nonexistent_dev__") != 0 || api->sup_get_from_def(robot, "__NO_SUCH_DEF__") != nullptr)
    ctx->abi_checks_ok = 0;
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
    if (ctx->steps == 10) {
      double pose[16] = {}, pts[12] = {};
      ctx->api->sup_node_get_pose(ctx->self_node, pose);
      (void)ctx->api->sup_node_get_contact_points(ctx->self_node, 1, pts, 4);
      (void)ctx->api->keyboard_get_key(ctx->robot);
      if (!std::isfinite(pose[0]) || !std::isfinite(pose[15]))
        ctx->abi_checks_ok = 0;
    }
  }

  ++ctx->steps;
  if (ctx->steps >= ctx->target_steps && !ctx->wrote_out) {
    ctx->wrote_out = true;
    int cam_w = 0, cam_h = 0, cam_uniq = 0, cam_min_l = 255, cam_max_l = 0;
    unsigned long long cam_hash = 14695981039346656037ULL;
    if (ctx->cam) {
      cam_w = ctx->api->camera_get_width(ctx->robot, ctx->cam);
      cam_h = ctx->api->camera_get_height(ctx->robot, ctx->cam);
      const unsigned char *img = ctx->api->camera_get_image(ctx->robot, ctx->cam);
      if (img && cam_w > 0 && cam_h > 0) {
        // Lightweight 4096-bit color bucket hash (quantized 4 bits/channel) — zero heap allocation!
        unsigned char seen[4096] = {};
        int npix = cam_w * cam_h;
        for (int i = 0; i < npix; ++i) {
          int b = img[i * 4 + 0], g = img[i * 4 + 1], r = img[i * 4 + 2];
          int lum = (r * 3 + g * 6 + b) / 10;
          if (lum < cam_min_l) cam_min_l = lum;
          if (lum > cam_max_l) cam_max_l = lum;
          int key = ((r >> 4) << 8) | ((g >> 4) << 4) | (b >> 4);
          if (!seen[key]) {
            seen[key] = 1;
            ++cam_uniq;
          }
          cam_hash ^= static_cast<unsigned long long>((r >> 3) ^ ((g >> 3) << 5) ^ ((b >> 3) << 10));
          cam_hash *= 1099511628211ULL;
        }
      }
    }
    double step_us = (ctx->steps > 1) ? static_cast<double>(ctx->last_step_ns - ctx->first_step_ns) /
                                          static_cast<double>((ctx->steps - 1) * 1000) :
                                        0.0;
    double sim_t = ctx->api->get_time(ctx->robot);
    char smaps[8192], status[8192];
    read_small_file("/proc/self/smaps_rollup", smaps, sizeof(smaps));
    read_small_file("/proc/self/status", status, sizeof(status));
    int64_t pss_kb = parse_field_i64(smaps, "Pss:");
    int64_t rss_kb = parse_field_i64(smaps, "Rss:");
    int64_t threads = parse_field_i64(status, "Threads:");
    int fds = count_fds();
    int children = count_children();

    if (ctx->out_path[0]) {
      char tmp[520];
      std::snprintf(tmp, sizeof(tmp), "%s.tmp", ctx->out_path);
      if (FILE *fp = std::fopen(tmp, "wb")) {
        std::fprintf(fp,
                     "{\"abi_version\":%d,\"abi_ok\":%d,\"steps\":%d,\"sim_time_s\":%.6f,"
                     "\"first_step_ns\":%lld,\"step_us_mean\":%.3f,"
                     "\"has_self_node\":%s,\"pos_z\":%.4f,\"imu_q_norm\":%.4f,"
                     "\"cam_w\":%d,\"cam_h\":%d,\"cam_unique\":%d,\"cam_min_luma\":%d,\"cam_max_luma\":%d,"
                     "\"cam_hash\":\"%016llx\","
                     "\"pss_kb\":%lld,\"rss_kb\":%lld,\"threads\":%lld,\"fds\":%d,\"children\":%d}\n",
                     ctx->api->abi_version, ctx->abi_checks_ok, ctx->steps, sim_t,
                     static_cast<long long>(ctx->first_step_ns), step_us, ctx->self_node ? "true" : "false", pos[2],
                     std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]), cam_w, cam_h, cam_uniq,
                     cam_min_l, cam_max_l, cam_hash, static_cast<long long>(pss_kb), static_cast<long long>(rss_kb),
                     static_cast<long long>(threads), fds, children);
        std::fclose(fp);
        std::rename(tmp, ctx->out_path);
      }
    }
    return -1;
  }
  return 2;
}

__attribute__((visibility("default"))) void wb_inproc_destroy(void *vctx) {
  std::free(vctx);
}

}  // extern "C"
