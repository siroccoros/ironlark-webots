#ifndef WB_IRONLARK_PROF_HPP
#define WB_IRONLARK_PROF_HPP

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <unistd.h>

struct WbIronlarkProf {
  bool enabled = false;
  uint64_t t_boot_ns = 0;
  uint64_t steps = 0;
  uint64_t pre_ns = 0;
  uint64_t ode_ns = 0;
  uint64_t post_ns = 0;
  uint64_t cam_step_ns = 0;
  uint64_t rgb_render_ns = 0;
  uint64_t rgb_renders = 0;
  uint64_t lidar_render_ns = 0;
  uint64_t lidar_renders = 0;
  uint64_t lidar_copy_ns = 0;
  uint64_t lidar_pc_ns = 0;
  uint64_t main_render_ns = 0;
  uint64_t main_swap_ns = 0;
  uint64_t main_frames = 0;
  uint64_t near_cb_calls = 0;
  uint64_t near_cb_static_skips = 0;
  uint64_t last_print_ns = 0;
  // Startup breakdown accumulators
  uint64_t load_tex_ns = 0;
  uint64_t load_tex_gl_ns = 0;
  uint64_t load_tex_pool_hits = 0;
  uint64_t load_tex_count = 0;
  uint64_t load_tex_bytes = 0;
  uint64_t load_mesh_ns = 0;
  uint64_t load_mesh_count = 0;
  uint64_t load_wren_mesh_ns = 0;
  uint64_t load_wren_mesh_count = 0;
  uint64_t load_bg_ns = 0;

  void phase(const char *name, uint64_t t0_ns) {
    if (!enabled)
      return;
    const uint64_t now = now_ns();
    fprintf(stderr, "[ironlark-boot] %-26s %7.1fms (t=%7.1fms, RSS=%6.1fMiB)\n",
            name, (now - t0_ns) * 1e-6, (now - t_boot_ns) * 1e-6, rss_mib());
    fflush(stderr);
  }

  static WbIronlarkProf &instance() {
    static WbIronlarkProf inst;
    return inst;
  }

  static inline uint64_t now_ns() {
    using namespace std::chrono;
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
  }

  static inline double rss_mib() {
    long pages = 0, rss = 0;
    std::ifstream f("/proc/self/statm");
    if (f >> pages >> rss)
      return (double)rss * (double)sysconf(_SC_PAGESIZE) / (1024.0 * 1024.0);
    return 0.0;
  }

  void maybe_report() {
    if (!enabled)
      return;
    ++steps;
    if (steps % 1000 != 0)
      return;
    uint64_t now = now_ns();
    double wall_ms = last_print_ns ? (now - last_print_ns) * 1e-6 : 0.0;
    last_print_ns = now;
    double d = 1e-6;  // ns -> ms
    fprintf(stderr,
            "[ironlark-prof] 1000steps(2.0s sim) wall=%.1fms (%.2fx RT) RSS=%.1fMiB | "
            "pre=%.1f ode=%.1f(cb=%lu/skip=%lu) post=%.1f cams=%.1f [rgb=%lu:%.1f lidar=%lu:%.1f lcopy=%.1f lpc=%.1f] "
            "main=%lu:%.1f(swap=%.1f)\n",
            wall_ms, wall_ms > 0 ? 2000.0 / wall_ms : 0.0, rss_mib(),
            pre_ns * d, ode_ns * d, (unsigned long)near_cb_calls, (unsigned long)near_cb_static_skips,
            post_ns * d, cam_step_ns * d,
            (unsigned long)rgb_renders, rgb_render_ns * d,
            (unsigned long)lidar_renders, lidar_render_ns * d,
            lidar_copy_ns * d, lidar_pc_ns * d,
            (unsigned long)main_frames, main_render_ns * d, main_swap_ns * d);
    fflush(stderr);
    pre_ns = ode_ns = post_ns = cam_step_ns = 0;
    rgb_render_ns = rgb_renders = lidar_render_ns = lidar_renders = 0;
    lidar_copy_ns = lidar_pc_ns = main_render_ns = main_swap_ns = main_frames = 0;
    near_cb_calls = near_cb_static_skips = 0;
  }

private:
  WbIronlarkProf() {
    const char *env = std::getenv("IRONLARK_PROF");
    enabled = env && env[0] == '1';
    t_boot_ns = now_ns();
    last_print_ns = t_boot_ns;
  }
};

#endif
