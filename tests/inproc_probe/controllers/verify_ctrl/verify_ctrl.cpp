// Comprehensive in-process verification probe for Ironlark-Webots:
// Tests CPU BVH LiDAR (static, moving dynamic, det<0 rotated Transform, runtime-modified StaticMesh
// under --no-rendering), CPU-vs-GPU LiDAR parity, pre-enable NULL point-cloud safety,
// lazy headless PBR PNG/JPEG + corrupt-PNG resilience, and CSM shadow ground-luma capture.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <webots/inproc.h>

namespace {

  struct VerifyCtx {
    const WbInprocApi *api = nullptr;
    void *robot = nullptr;
    WbDeviceTag lidar_cpu = 0;
    WbDeviceTag lidar_gpu = 0;
    WbDeviceTag cam = 0;
    int pre_enable_null_ok = 0;
    int steps = 0;
    bool wrote_out = false;
    char out_path[512] = {};

    double d_pos_x_init = -1.0;
    double d_pos_y_init = -1.0;
    double d_neg_x_init = -1.0;
    double d_neg_y_init = -1.0;

    double d_pos_x_after = -1.0;
    double d_pos_y_after = -1.0;
    double d_neg_x_after = -1.0;
    double d_neg_y_after = -1.0;
    double d_gpu_pos_x = -1.0;
  };

  double sample_cardinal_layer1(const WbLidarPoint *pts, int hres, double target_ang) {
    if (!pts || hres <= 0)
      return -1.0;
    const WbLidarPoint *row = pts + hres;  // layer 1 (phi = 0)
    double best_d = 1e9;
    double best_err = 1e9;
    for (int x = 0; x < hres; ++x) {
      if (!std::isfinite(row[x].x) || !std::isfinite(row[x].y))
        continue;
      double r = std::sqrt(row[x].x * row[x].x + row[x].y * row[x].y + row[x].z * row[x].z);
      if (r <= 0.01)
        continue;
      double ang = std::atan2(row[x].y, row[x].x);
      double err = std::fabs(ang - target_ang);
      if (err > 3.14159265358979323846)
        err = 6.28318530717958647692 - err;
      if (err < 0.035 && err < best_err) {  // within ~2 deg
        best_err = err;
        best_d = r;
      }
    }
    return best_d < 1e8 ? best_d : -1.0;
  }

}  // namespace

extern "C" {

__attribute__((visibility("default"))) void *wb_inproc_create(const WbInprocApi *api, void *robot) {
  if (!api || api->abi_version < 2 || !robot)
    return nullptr;
  auto *ctx = static_cast<VerifyCtx *>(std::calloc(1, sizeof(VerifyCtx)));
  if (!ctx)
    return nullptr;
  ctx->api = api;
  ctx->robot = robot;
  if (const char *out_env = std::getenv("IRONLARK_PROBE_OUT"))
    std::snprintf(ctx->out_path, sizeof(ctx->out_path), "%s", out_env);

  ctx->lidar_cpu = api->get_device(robot, "lidar_cpu");
  ctx->lidar_gpu = api->get_device(robot, "lidar_gpu");
  ctx->cam = api->get_device(robot, "cam");

  // Must return NULL safely BEFORE device_enable() (no NULL pointer arithmetic UB).
  if (ctx->lidar_cpu && api->lidar_get_point_cloud(robot, ctx->lidar_cpu) == nullptr)
    ctx->pre_enable_null_ok = 1;

  if (ctx->lidar_cpu) {
    api->device_enable(robot, ctx->lidar_cpu, 4);
    api->lidar_enable_point_cloud(robot, ctx->lidar_cpu);
  }
  api->sup_set_sim_mode(robot, 2);  // FAST
  return ctx;
}

__attribute__((visibility("default"))) int wb_inproc_step(void *vctx, int /*dt_ms*/) {
  auto *ctx = static_cast<VerifyCtx *>(vctx);
  if (!ctx || ctx->api->should_stop(ctx->robot))
    return -1;
  ++ctx->steps;

  constexpr double kPi = 3.14159265358979323846;
  const int hres = ctx->lidar_cpu ? ctx->api->lidar_get_horizontal_resolution(ctx->robot, ctx->lidar_cpu) : 0;

  if (ctx->steps == 4 && ctx->lidar_cpu) {
    const WbLidarPoint *pts = ctx->api->lidar_get_point_cloud(ctx->robot, ctx->lidar_cpu);
    ctx->d_pos_x_init = sample_cardinal_layer1(pts, hres, 0.0);
    ctx->d_pos_y_init = sample_cardinal_layer1(pts, hres, kPi * 0.5);
    ctx->d_neg_x_init = sample_cardinal_layer1(pts, hres, kPi);
    ctx->d_neg_y_init = sample_cardinal_layer1(pts, hres, -kPi * 0.5);
  }

  // Step 5: mutate dynamic box, det<0 rotated Transform (triggers dynamic AABB/BLAS path),
  // and Capsule radius (allocates a brand new StaticMesh under --no-rendering with zero GL calls!).
  if (ctx->steps == 5) {
    if (void *dyn = ctx->api->sup_get_from_def(ctx->robot, "DYN_BOX")) {
      if (void *tf = ctx->api->sup_node_get_field(dyn, "translation")) {
        const double p[3] = {0.0, 2.5, 0.5};
        ctx->api->sup_field_set_sf_vec3f(tf, p);
      }
    }
    if (void *neg = ctx->api->sup_get_from_def(ctx->robot, "NEG_SCALE_BOX")) {
      if (void *tf = ctx->api->sup_node_get_field(neg, "translation")) {
        const double p[3] = {-3.2, 0.0, 0.5};
        ctx->api->sup_field_set_sf_vec3f(tf, p);
      }
    }
    if (void *cap = ctx->api->sup_get_from_def(ctx->robot, "CAP_GEOM")) {
      if (void *rf = ctx->api->sup_node_get_field(cap, "radius"))
        ctx->api->sup_field_set_sf_float(rf, 0.6);
    }
  }

  // Step 10: read CPU BVH LiDAR AFTER runtime mutations (still zero cameras enabled, pure --no-rendering!).
  if (ctx->steps == 10 && ctx->lidar_cpu) {
    const WbLidarPoint *pts = ctx->api->lidar_get_point_cloud(ctx->robot, ctx->lidar_cpu);
    ctx->d_pos_x_after = sample_cardinal_layer1(pts, hres, 0.0);
    ctx->d_pos_y_after = sample_cardinal_layer1(pts, hres, kPi * 0.5);
    ctx->d_neg_x_after = sample_cardinal_layer1(pts, hres, kPi);
    ctx->d_neg_y_after = sample_cardinal_layer1(pts, hres, -kPi * 0.5);

    // Now enable GPU reference planar LiDAR and RGB Camera (triggers deferred PBR flush + BRDF bake + CSM shadows).
    if (ctx->lidar_gpu) {
      ctx->api->device_enable(ctx->robot, ctx->lidar_gpu, 4);
      ctx->api->lidar_enable_point_cloud(ctx->robot, ctx->lidar_gpu);
    }
    if (ctx->cam)
      ctx->api->device_enable(ctx->robot, ctx->cam, 4);
  }

  if (ctx->steps >= 16 && !ctx->wrote_out) {
    ctx->wrote_out = true;
    if (ctx->lidar_gpu) {
      const int gw = ctx->api->lidar_get_horizontal_resolution(ctx->robot, ctx->lidar_gpu);
      const WbLidarPoint *gpts = ctx->api->lidar_get_point_cloud(ctx->robot, ctx->lidar_gpu);
      if (gpts && gw > 0) {
        const WbLidarPoint &c = gpts[gw / 2];
        if (std::isfinite(c.x) && std::isfinite(c.y) && std::isfinite(c.z))
          ctx->d_gpu_pos_x = std::sqrt(c.x * c.x + c.y * c.y + c.z * c.z);
      }
    }

    int cam_w = 0, cam_h = 0;
    double ground_luma_mean = 0.0;
    int ground_max_chroma = 0;
    int cam_unique = 0;
    unsigned long long cam_hash = 14695981039346656037ULL;
    if (ctx->cam) {
      cam_w = ctx->api->camera_get_width(ctx->robot, ctx->cam);
      cam_h = ctx->api->camera_get_height(ctx->robot, ctx->cam);
      const unsigned char *img = ctx->api->camera_get_image(ctx->robot, ctx->cam);
      if (img && cam_w > 0 && cam_h > 0) {
        unsigned char seen[4096] = {};
        double gsum = 0.0;
        int gcnt = 0;
        for (int y = 0; y < cam_h; ++y) {
          for (int x = 0; x < cam_w; ++x) {
            const int i = y * cam_w + x;
            const int b = img[i * 4 + 0], g = img[i * 4 + 1], r = img[i * 4 + 2];
            const int lum = (r * 3 + g * 6 + b) / 10;
            const int key = ((r >> 4) << 8) | ((g >> 4) << 4) | (b >> 4);
            if (!seen[key]) {
              seen[key] = 1;
              ++cam_unique;
            }
            cam_hash ^= static_cast<unsigned long long>((r >> 3) ^ ((g >> 3) << 5) ^ ((b >> 3) << 10));
            cam_hash *= 1099511628211ULL;
            // Lower-center region covers the textured ground where shadow_pillar casts its CSM shadow.
            if (y >= (cam_h * 5) / 8 && y < (cam_h * 15) / 16 && x >= cam_w / 4 && x < (cam_w * 3) / 4) {
              gsum += lum;
              ++gcnt;
              const int ch = std::abs(r - g) + std::abs(r - b);
              if (ch > ground_max_chroma)
                ground_max_chroma = ch;
            }
          }
        }
        if (gcnt > 0)
          ground_luma_mean = gsum / gcnt;
      }
    }

    if (ctx->out_path[0]) {
      char tmp[520];
      std::snprintf(tmp, sizeof(tmp), "%s.tmp", ctx->out_path);
      if (FILE *fp = std::fopen(tmp, "wb")) {
        std::fprintf(fp,
                     "{\"pre_enable_null_ok\":%d,"
                     "\"d_pos_x_init\":%.4f,\"d_pos_y_init\":%.4f,\"d_neg_x_init\":%.4f,\"d_neg_y_init\":%.4f,"
                     "\"d_pos_x_after\":%.4f,\"d_pos_y_after\":%.4f,\"d_neg_x_after\":%.4f,\"d_neg_y_after\":%.4f,"
                     "\"d_gpu_pos_x\":%.4f,"
                     "\"cam_w\":%d,\"cam_h\":%d,\"cam_unique\":%d,"
                     "\"ground_luma_mean\":%.3f,\"ground_max_chroma\":%d,\"cam_hash\":\"%016llx\"}\n",
                     ctx->pre_enable_null_ok, ctx->d_pos_x_init, ctx->d_pos_y_init, ctx->d_neg_x_init, ctx->d_neg_y_init,
                     ctx->d_pos_x_after, ctx->d_pos_y_after, ctx->d_neg_x_after, ctx->d_neg_y_after, ctx->d_gpu_pos_x,
                     cam_w, cam_h, cam_unique, ground_luma_mean, ground_max_chroma, cam_hash);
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
