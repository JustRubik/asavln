#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>
#include <signal.h>

#include <webots/robot.h>
#include <webots/device.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/lidar.h>
#include <webots/supervisor.h>
#include <webots/display.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ---------- Tên thiết bị ---------- */
#define LEFT_MOTOR_NAME   "left wheel motor"
#define RIGHT_MOTOR_NAME  "right wheel motor"
#define LEFT_ENC_NAME     "left wheel sensor"
#define RIGHT_ENC_NAME    "right wheel sensor"
#define LIDAR_NAME        "LDS-01"
#define DISPLAY_NAME      "display"

/* ---------- Thông số robot ---------- */
#define R_WHEEL     0.033
#define AXLE        0.160
#define MAX_WHEEL   6.67

/* ---------- Cấu hình ---------- */
#define LIDAR_LEFT_SIGN   -1.0  /* -1.0 vì Webots quét từ trái (+fov/2) sang phải (-fov/2) */
#define LIDAR_YAW_OFFSET  0.0   /* góc bù gắn LiDAR (rad): dương = lệch trái, âm = lệch phải */
#define USE_GROUND_TRUTH  1     /* 1: dùng ground truth nếu có Supervisor; 0: dùng odometry */

/* ---------- Bản đồ ---------- */
#define GRID_N      240
#define CELL        0.03
#define L_OCC       0.70
#define L_FREE     -0.25
#define L_MAX       5.0
#define OCC_THRESH  0.5
#define MAP_MAX_R   3.0

/* ---------- Điều khiển bám tường trái & thoát góc ---------- */
#define V_CRUISE        0.14      /* m/s khi đi thẳng */
#define V_SLOW          0.08      /* m/s khi đi chậm */
#define V_BACK          0.10      /* m/s khi lùi */
#define WALL_DIST       0.25      /* khoảng cách mong muốn tới tường trái (m) */
#define LEFT_OPEN       0.80      /* xa hơn mức này coi như mất tường trái (m) */
#define KW              2.0       /* hệ số bám tường */
#define MAX_W           1.2       /* rad/s khi bám tường */
#define ROT_SPEED       1.35      /* rad/s khi bẻ lái / quay cưỡng bức */
#define SEARCH_W        0.0       /* 0.0: đi thẳng qua chỗ trống, không bo trái vòng lại */
#define FRONT_SLOW      0.36      /* bắt đầu giảm tốc và bẻ lái (m) */
#define FRONT_STOP      0.18      /* mức bẻ lái cực đại (m) */
#define TOO_CLOSE       0.16      /* quá sát đầu/góc tường: lùi sớm hơn (m) */
#define BACK_TIME       0.80      /* thời gian lùi tách góc (s) */
#define STUCK_WINDOW    4.0       /* chu kỳ kiểm tra quẩn vùng / kẹt góc (s) */
#define STUCK_RADIUS    0.55      /* bán kính nhỏ hơn mức này sau STUCK_WINDOW coi là bị kẹt/quẩn (m) */
#define FORCE_TIME      3.8       /* thời gian quay cưỡng bức đủ góc (s) */
#define ESCAPE_RUN_TIME 1.2       /* thời gian chạy thẳng thoát khỏi góc sau khi quay cưỡng bức (s) */

/* ---------- Vùng quét LiDAR ---------- */
#define FRONT_HALF    0.50
#define DIAG_MAX_A    0.55
#define LEFT_MIN_A    1.00
#define LEFT_MAX_A    1.60

typedef enum { M_FOLLOW, M_BACK, M_FORCE } Mode;
static const char *MODE_NAMES[] = { "FOLLOW", "BACK", "FORCE" };

static WbDeviceTag left_motor, right_motor;
static WbDeviceTag left_enc, right_enc;
static WbDeviceTag lidar, display_dev;
static WbNodeRef self_node = NULL;
static bool use_gt = false;
static int time_step = 32;

static double prev_l = 0.0, prev_r = 0.0;
static double odo_x = 0.0, odo_y = 0.0, odo_th = 0.0;
static double odo_d = 0.0, odo_dth = 0.0;
static double pose_x = 0.0, pose_y = 0.0, pose_th = 0.0;
static double gt_x = 0.0, gt_y = 0.0, gt_th = 0.0;
static double map_origin_x = 0.0, map_origin_y = 0.0;

static double front_min = 0.0, left_min = 0.0, right_min = 0.0, diag_min = 0.0;
static double left_avg = 0.0, right_avg = 0.0;

static float logodds[GRID_N][GRID_N];
static unsigned char trail[GRID_N][GRID_N];

static unsigned char *disp_buf = NULL;
static int disp_w = 0, disp_h = 0;

static Mode mode = M_FOLLOW;
static double mode_start = 0.0;
static bool forced = false;
static int escape_dir = 1;            /* +1: quay trái, -1: quay phải */
static int back_steer_dir = 0;        /* hướng nghiêng nhẹ khi lùi */
static int force_count = 0;
static double escape_run_until = -1.0;
static double ref_x = 0.0, ref_y = 0.0, ref_time = -1.0;

static FILE *pose_log = NULL;
static FILE *scan_log = NULL;
static bool cleaned_up = false;

static void save_map(void);

static double clampd(double v, double lo, double hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static double normalize_angle(double a) {
  while (a > M_PI)  a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

static void cleanup_resources(void) {
  if (cleaned_up) return;
  cleaned_up = true;

  save_map();

  if (pose_log) {
    fflush(pose_log);
    fclose(pose_log);
    pose_log = NULL;
  }
  if (scan_log) {
    fflush(scan_log);
    fclose(scan_log);
    scan_log = NULL;
  }
  if (disp_buf) {
    free(disp_buf);
    disp_buf = NULL;
  }

  wb_robot_cleanup();
}

static void handle_signal(int sig) {
  (void)sig;
  cleanup_resources();
  _exit(EXIT_SUCCESS);
}

static void step_sim(void) {
  if (wb_robot_step(time_step) == -1) {
    cleanup_resources();
    exit(EXIT_SUCCESS);
  }
}

static void print_devices(void) {
  int n = wb_robot_get_number_of_devices();
  printf("Danh sach thiet bi (%d):\n", n);
  for (int i = 0; i < n; i++) {
    WbDeviceTag tag = wb_robot_get_device_by_index(i);
    printf("  - %s\n", wb_device_get_name(tag));
  }
}

static void read_ground_truth(void) {
  if (!use_gt || self_node == NULL) return;
  const double *pos = wb_supervisor_node_get_position(self_node);
  const double *rot = wb_supervisor_node_get_orientation(self_node);
  if (!pos || !rot) return;
  gt_x = pos[0];
  gt_y = -pos[2];
  gt_th = normalize_angle(atan2(-rot[6], rot[0]));
}

static void init_display_buffer(void) {
  if (display_dev == 0) return;
  disp_w = wb_display_get_width(display_dev);
  disp_h = wb_display_get_height(display_dev);
  if (disp_w > 0 && disp_h > 0) {
    disp_buf = (unsigned char *)calloc((size_t)disp_w * (size_t)disp_h * 3, 1);
  }
}

static void init_devices(void) {
  time_step = (int)wb_robot_get_basic_time_step();
  if (time_step <= 0) time_step = 32;

  left_motor  = wb_robot_get_device(LEFT_MOTOR_NAME);
  right_motor = wb_robot_get_device(RIGHT_MOTOR_NAME);
  left_enc    = wb_robot_get_device(LEFT_ENC_NAME);
  right_enc   = wb_robot_get_device(RIGHT_ENC_NAME);
  lidar       = wb_robot_get_device(LIDAR_NAME);
  display_dev = wb_robot_get_device(DISPLAY_NAME);

  if (left_motor == 0 || right_motor == 0 || left_enc == 0 ||
      right_enc == 0 || lidar == 0) {
    printf("LOI: khong tim thay mot hoac nhieu thiet bi.\n");
    print_devices();
    cleanup_resources();
    exit(EXIT_FAILURE);
  }
  if (display_dev == 0)
    printf("Canh bao: khong co Display '%s', se khong hien thi ban do.\n", DISPLAY_NAME);

  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  wb_position_sensor_enable(left_enc, time_step);
  wb_position_sensor_enable(right_enc, time_step);
  wb_lidar_enable(lidar, time_step);

  self_node = wb_supervisor_node_get_self();
  if (USE_GROUND_TRUTH) {
    if (self_node != NULL) {
      use_gt = true;
    } else {
      printf("Canh bao: self_node NULL (Robot chua bat supervisor TRUE). Tu dong dung odometry.\n");
      use_gt = false;
    }
  } else {
    use_gt = false;
  }

  init_display_buffer();

  step_sim();
  prev_l = wb_position_sensor_get_value(left_enc);
  prev_r = wb_position_sensor_get_value(right_enc);

  if (use_gt) {
    read_ground_truth();
    odo_x = gt_x;
    odo_y = gt_y;
    odo_th = gt_th;
    pose_x = gt_x;
    pose_y = gt_y;
    pose_th = gt_th;
  } else {
    odo_x = 0.0;
    odo_y = 0.0;
    odo_th = 0.0;
    pose_x = odo_x;
    pose_y = odo_y;
    pose_th = odo_th;
  }

  map_origin_x = pose_x;
  map_origin_y = pose_y;
}

static void update_pose(void) {
  double l = wb_position_sensor_get_value(left_enc);
  double r = wb_position_sensor_get_value(right_enc);
  double dl = (l - prev_l) * R_WHEEL;
  double dr = (r - prev_r) * R_WHEEL;
  prev_l = l;
  prev_r = r;

  odo_d = (dl + dr) / 2.0;
  odo_dth = (dr - dl) / AXLE;
  double mid = odo_th + 0.5 * odo_dth;
  odo_x += odo_d * cos(mid);
  odo_y += odo_d * sin(mid);
  odo_th = normalize_angle(odo_th + odo_dth);

  if (use_gt) {
    read_ground_truth();
    pose_x = gt_x;
    pose_y = gt_y;
    pose_th = gt_th;
  } else {
    pose_x = odo_x;
    pose_y = odo_y;
    pose_th = odo_th;
  }
}

static double beam_angle(int i, int res, double fov) {
  double base = (res > 1) ? (-fov / 2.0 + i * fov / (res - 1)) : 0.0;
  return normalize_angle(LIDAR_LEFT_SIGN * base + LIDAR_YAW_OFFSET);
}

static void analyze_lidar(void) {
  int res = wb_lidar_get_horizontal_resolution(lidar);
  double fov = wb_lidar_get_fov(lidar);
  double max_range = wb_lidar_get_max_range(lidar);
  const float *ranges = wb_lidar_get_range_image(lidar);

  front_min = max_range;
  diag_min = max_range;
  left_min = max_range;
  right_min = max_range;

  double sum_l = 0.0, sum_r = 0.0;
  int n_l = 0, n_r = 0;

  for (int i = 0; i < res; i++) {
    double a = beam_angle(i, res, fov);
    double r = ranges[i];
    if (is