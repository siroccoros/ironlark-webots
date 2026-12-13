/*
 * Zero-fork in-process native controller plugin ABI for Ironlark-Webots.
 *
 * If <controller_dir>/<controller_name>.wbplugin.so exists, WbController loads
 * it via dlopen() and drives wb_inproc_step() directly after each robot step,
 * avoiding QProcess fork/exec, Unix socket IPC, and cross-process copies.
 */

#ifndef WB_INPROC_H
#define WB_INPROC_H

#include <webots/lidar_point.h>
#include <webots/types.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WB_INPROC_ABI_VERSION 2

typedef struct WbInprocApi {
  int abi_version;
  double (*get_basic_time_step)(void *robot);
  double (*get_time)(void *robot);
  const char *(*get_project_path)(void *robot);
  int (*should_stop)(void *robot);

  WbDeviceTag (*get_device)(void *robot, const char *name);
  void (*device_enable)(void *robot, WbDeviceTag tag, int sampling_period_ms);

  const double *(*accel_get_values)(void *robot, WbDeviceTag tag);
  const double *(*gyro_get_values)(void *robot, WbDeviceTag tag);
  const double *(*imu_get_quaternion)(void *robot, WbDeviceTag tag, double out_xyzw[4]);
  const double *(*imu_get_rpy)(void *robot, WbDeviceTag tag, double out_rpy[3]);
  const double *(*gps_get_values)(void *robot, WbDeviceTag tag);
  const double *(*gps_get_speed_vector)(void *robot, WbDeviceTag tag);

  void (*lidar_enable_point_cloud)(void *robot, WbDeviceTag tag);
  int (*lidar_get_horizontal_resolution)(void *robot, WbDeviceTag tag);
  int (*lidar_get_number_of_points)(void *robot, WbDeviceTag tag);
  const WbLidarPoint *(*lidar_get_point_cloud)(void *robot, WbDeviceTag tag);

  int (*camera_get_width)(void *robot, WbDeviceTag tag);
  int (*camera_get_height)(void *robot, WbDeviceTag tag);
  const unsigned char *(*camera_get_image)(void *robot, WbDeviceTag tag);

  void (*motor_set_position)(void *robot, WbDeviceTag tag, double position);
  void (*motor_set_velocity)(void *robot, WbDeviceTag tag, double velocity);
  double (*motor_get_max_velocity)(void *robot, WbDeviceTag tag);

  /* ABI v2: keyboard, mouse, and direct supervisor scene-graph access (zero IPC). */
  void (*keyboard_enable)(void *robot, int sampling_period_ms);
  int (*keyboard_get_key)(void *robot);
  void (*mouse_enable)(void *robot, int sampling_period_ms);
  void (*mouse_get_state)(void *robot, int *left, int *middle, int *right, double *u, double *v, double *x, double *y,
                          double *z);

  void *(*sup_get_root)(void *robot);
  void *(*sup_get_from_def)(void *robot, const char *def_name);
  const char *(*sup_node_get_def)(void *node);
  const char *(*sup_node_get_type_name)(void *node);
  const char *(*sup_node_get_base_type_name)(void *node);
  int (*sup_node_is_proto)(void *node);
  void *(*sup_node_get_field)(void *node, const char *name);
  void *(*sup_node_get_base_node_field)(void *node, const char *name);

  int (*sup_field_get_count)(void *field);
  int (*sup_field_get_sf_int32)(void *field);
  double (*sup_field_get_sf_float)(void *field);
  const char *(*sup_field_get_sf_string)(void *field);
  const double *(*sup_field_get_sf_vec3f)(void *field, double out[3]);
  const double *(*sup_field_get_sf_rotation)(void *field, double out[4]);
  void *(*sup_field_get_sf_node)(void *field);
  double (*sup_field_get_mf_float)(void *field, int index);
  void *(*sup_field_get_mf_node)(void *field, int index);

  void (*sup_field_set_sf_float)(void *field, double value);
  void (*sup_field_set_sf_vec3f)(void *field, const double value[3]);
  void (*sup_field_set_sf_rotation)(void *field, const double value[4]);

  const double *(*sup_node_get_position)(void *node, double out[3]);
  const double *(*sup_node_get_orientation)(void *node, double out[9]);
  const double *(*sup_node_get_pose)(void *node, double out[16]);
  const double *(*sup_node_get_velocity)(void *node, double out[6]);
  int (*sup_node_get_contact_points)(void *node, int include_descendants, double *out_xyz, int max_points);

  void (*sup_set_sim_mode)(void *robot, int mode);
  void (*sup_set_label)(void *robot, int id, const char *text, double x, double y, double size, int color, double transparency,
                        const char *font);
  void (*sup_movie_start)(void *robot, const char *filename, int width, int height, int codec, int quality, int acceleration,
                          int caption);
  void (*sup_movie_stop)(void *robot);
  int (*sup_movie_get_status)(void *robot);
} WbInprocApi;

typedef void *(*WbInprocCreateFn)(const WbInprocApi *api, void *robot);
typedef int (*WbInprocStepFn)(void *ctx, int dt_ms);
typedef void (*WbInprocDestroyFn)(void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* WB_INPROC_H */
