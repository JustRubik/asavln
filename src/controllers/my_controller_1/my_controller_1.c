/*
 * TurtleBot3 Burger - bám tường trái, xây occupancy grid, ghi log cho SLAM.
 * World dùng hệ tọa độ ENU (Webots R2025a): x hướng đông, y hướng bắc, z hướng lên.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>

#include <webots/robot.h>
#include <webots/device.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/lidar.h>
#include <webots/supervisor.h>
#include <webots/display.h>

/* ---------- Tên thiết bị ---------- */
#define LEFT_MOTOR_NAME   "left wheel motor"
#define RIGHT_MOTOR_NAME  "right wheel motor"
#define LEFT_ENC_NAME     "left wheel sensor"
#define RIGHT_ENC_NAME    "right wheel sensor"
#define LIDAR_NAME        "LDS-01"
#define DISPLAY_NAME      "display"

/* ---------- Thông số robot (TurtleBot3 Burger) ---------- */
#define R_WHEEL     0.033
#define AXLE        0.160
#define MAX_WHEEL   6.67
#define LIDAR_X    -0.03        /* LiDAR đặt lùi 3 cm so với trục bánh xe */
#define LIDAR_MIN   0.12        /* minRange của LDS-01: gần hơn mức này Webots trả về inf */

/* ---------- Cấu hình ---------- */
#define LIDAR_SIGN        1.0   /* 1.0: tia 0 ở phía trái (theo tài liệu Webots). Đổi -1.0 nếu bản đồ bị lật */
#define INF_MEANS_BLOCKED 1     /* arena kín nên inf nghĩa là vật cản gần hơn minRange */
#define USE_GROUND_TRUTH  1     /* 1: bản đồ và điều hướng dùng vị trí thật; 0: dùng odometry */
#define NAV_MODE          0     /* 0: đi theo lộ trình điểm đường (khuyến nghị); 1: bám tường trái (thử nghiệm) */

/* ---------- Bản đồ ---------- */
#define GRID_N      200
#define CELL        0.012       /* 200 ô x 0.012 m = 2.4 m, đủ cho arena 2 m */
#define L_OCC       0.85
#define L_FREE     -0.40
#define L_MAX       5.0
#define OCC_THRESH  0.5

/* ---------- Điều khiển bám tường trái ---------- */
#define V_CRUISE      0.12      /* m/s */
#define V_SLOW        0.07      /* m/s khi mất tường */
#define WALL_DIST     0.20      /* khoảng cách mong muốn tới tường trái, đo từ LiDAR (m) */
#define LEFT_OPEN     0.36      /* xa hơn mức này coi như mất tường trái (m) */
#define KP            3.0       /* hệ số tỉ lệ theo sai số khoảng cách */
#define KD            6.0       /* hệ số vi phân, làm giảm dao động */
#define MAX_W         1.0       /* rad/s khi bám tường */
#define ROT_SPEED     1.0       /* rad/s khi bẻ phải gấp */
#define SEARCH_W      0.8       /* rad/s khi quay trái quanh đầu tường */
#define ARC_FRONT_MIN 0.19      /* m: phía trước sát hơn mức này thì không bo trái nữa */
#define LOST_FWD      0.05      /* m: tiến thẳng thêm sau khi mất tường để thân robot qua khỏi đầu tường */
#define ACQUIRE_DIST  0.30      /* m: bắt lại tường trái khi khoảng cách nhỏ hơn mức này */
#define LOST_TURN_MAX 4.0       /* s: quay trái tìm tường tối đa */
#define FRONT_HALF    0.35      /* nửa góc phía trước (rad) */
#define FRONT_SLOW    0.38      /* bắt đầu giảm tốc và bẻ phải (m) */
#define FRONT_STOP    0.26      /* bẻ phải hết cỡ (m) */
#define TOO_CLOSE     0.15      /* quá sát: lùi (m) */
#define LEFT_MIN_A    1.10      /* vùng đo khoảng cách tới tường trái (rad) */
#define LEFT_MAX_A    1.90
#define BACK_TIME     0.8       /* s */
#define STUCK_WINDOW  6.0       /* s */
#define STUCK_RADIUS  0.10      /* m */
#define FORCE_TIME    2.0       /* s */

/* ---------- Lộ trình đi theo điểm đường (m), đi dọc tâm các hành lang của world đã sửa ---------- */
static const double ROUTE[][2] = {
  /* nhánh vào bên trong hộp chữ C (đi từ trong ra ngoài, lối vào ở phía đông, x = 0.25) */
  { 0.00,  0.28}, {-0.28,  0.28}, {-0.30,  0.05}, {-0.22, -0.15}, { 0.05, -0.15}, { 0.30, -0.15},
  /* vòng ngoài */
  { 0.50, -0.13}, { 0.72, -0.15}, { 0.82, -0.30}, { 0.82, -0.55}, { 0.72, -0.72},
  { 0.55, -0.80}, { 0.30, -0.80}, { 0.00, -0.80}, {-0.30, -0.80}, {-0.58, -0.80},
  {-0.76, -0.76}, {-0.82, -0.58}, {-0.82, -0.30}, {-0.82,  0.00}, {-0.82,  0.30},
  {-0.82,  0.58}, {-0.76,  0.76}, {-0.58,  0.80}, {-0.30,  0.80}, { 0.00,  0.80},
  { 0.30,  0.80}, { 0.52,  0.78}, { 0.70,  0.68}, { 0.72,  0.50}
};
#define ROUTE_N     30
#define LOOKAHEAD   0.15        /* m: tới gần điểm đường trong phạm vi này thì chuyển sang điểm kế tiếp */
#define KH          1.6         /* hệ số bẻ lái theo sai lệch hướng */

typedef enum { M_FOLLOW, M_BACK, M_FORCE, M_LOST_FWD, M_LOST_TURN, M_SEEK } Mode;
static const char *MODE_NAMES[] = { "FOLLOW", "BACK", "FORCE", "LOST_FWD", "LOST_TURN", "SEEK" };

static WbDeviceTag left_motor, right_motor;
static WbDeviceTag left_enc, right_enc;
static WbDeviceTag lidar, display_dev;
static WbNodeRef self_node;
static int time_step;

static double prev_l = 0.0, prev_r = 0.0;
static double odo_x = 0.0, odo_y = 0.0, odo_th = 0.0;
static double pose_x = 0.0, pose_y = 0.0, pose_th = 0.0;
static double gt_x = 0.0, gt_y = 0.0, gt_th = 0.0;

static double front_min = 0.0, left_min = 0.0;
static double left_avg = 0.0, right_avg = 0.0;

static float logodds[GRID_N][GRID_N];
static unsigned char trail[GRID_N][GRID_N];

static Mode mode = M_FOLLOW;
static double mode_start = 0.0;
static bool forced = false;
static int escape_dir = 1;            /* +1: quay trái, -1: quay phải */
static double ref_x = 0.0, ref_y = 0.0, ref_th = 0.0, ref_time = -1.0;
static double prev_left = 0.0, ed_f = 0.0;
static bool have_prev = false;
static int wp = -1, wp_dir = 1;
static double mode_x = 0.0, mode_y = 0.0;

static unsigned char *img = NULL;     /* ảnh BGRA đưa lên Display */
static unsigned char *pts = NULL;     /* lớp điểm LiDAR chạm tường (0/1), mỗi phần tử là một pixel */
static unsigned char *trl = NULL;     /* lớp quỹ đạo robot (0/1) */
static int img_w = 0, img_h = 0;
static int last_px = -1, last_py = -1;

static double clampd(double v, double lo, double hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static void step_sim(void) {
  if (wb_robot_step(time_step) == -1) {
    wb_robot_cleanup();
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

/* World ENU: mặt phẳng chuyển động là x-y, hướng robot lấy từ cột đầu của ma trận xoay */
static void read_ground_truth(void) {
  const double *pos = wb_supervisor_node_get_position(self_node);
  const double *rot = wb_supervisor_node_get_orientation(self_node);
  gt_x = pos[0];
  gt_y = pos[1];
  gt_th = atan2(rot[3], rot[0]);
}

static void init_devices(void) {
  time_step = (int)wb_robot_get_basic_time_step();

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

  step_sim();
  prev_l = wb_position_sensor_get_value(left_enc);
  prev_r = wb_position_sensor_get_value(right_enc);

  read_ground_truth();
  odo_x = gt_x;
  odo_y = gt_y;
  odo_th = gt_th;
}

static void update_pose(void) {
  double l = wb_position_sensor_get_value(left_enc);
  double r = wb_position_sensor_get_value(right_enc);
  double dl = (l - prev_l) * R_WHEEL;
  double dr = (r - prev_r) * R_WHEEL;
  prev_l = l;
  prev_r = r;

  double d = (dl + dr) / 2.0;
  double dth = (dr - dl) / AXLE;
  double mid = odo_th + 0.5 * dth;
  odo_x += d * cos(mid);
  odo_y += d * sin(mid);
  odo_th += dth;

  read_ground_truth();
  if (USE_GROUND_TRUTH) {
    pose_x = gt_x; pose_y = gt_y; pose_th = gt_th;
  } else {
    pose_x = odo_x; pose_y = odo_y; pose_th = odo_th;
  }
}

/* Webots: dữ liệu sắp xếp từ trái sang phải, tia 0 ở bên trái ngoài cùng (góc dương) */
static double beam_angle(int i, int res, double fov) {
  return LIDAR_SIGN * (fov / 2.0 - (i + 0.5) * fov / res);
}

static bool beam_invalid(double r) {
  return isnan(r) || isinf(r) || r <= 0.0;
}

static double nav_range(double r, double max_range) {
  if (beam_invalid(r))
    return INF_MEANS_BLOCKED ? 0.9 * LIDAR_MIN : max_range;
  return (r > max_range) ? max_range : r;
}

static void analyze_lidar(void) {
  int res = wb_lidar_get_horizontal_resolution(lidar);
  double fov = wb_lidar_get_fov(lidar);
  double max_range = wb_lidar_get_max_range(lidar);
  const float *ranges = wb_lidar_get_range_image(lidar);
  if (ranges == NULL) {
    front_min = left_min = left_avg = right_avg = max_range;
    return;
  }

  front_min = max_range;
  left_min = max_range;
  double sum_l = 0.0, sum_r = 0.0;
  int n_l = 0, n_r = 0;

  for (int i = 0; i < res; i++) {
    double a = beam_angle(i, res, fov);
    double r = nav_range(ranges[i], max_range);

    if (fabs(a) < FRONT_HALF && r < front_min)
      front_min = r;
    if (a >= LEFT_MIN_A && a <= LEFT_MAX_A && r < left_min)
      left_min = r;

    if (a >= 0.3 && a <= 2.5) { sum_l += r; n_l++; }
    else if (a <= -0.3 && a >= -2.5) { sum_r += r; n_r++; }
  }

  left_avg  = (n_l > 0) ? sum_l / n_l : max_range;
  right_avg = (n_r > 0) ? sum_r / n_r : max_range;
}

static int to_cell(double v) {
  return (int)floor(v / CELL) + GRID_N / 2;
}

static bool in_map(int ix, int iy) {
  return ix >= 0 && ix < GRID_N && iy >= 0 && iy < GRID_N;
}

static void add_logodds(int ix, int iy, double d) {
  if (!in_map(ix, iy)) return;
  logodds[ix][iy] = (float)clampd(logodds[ix][iy] + d, -L_MAX, L_MAX);
}

#define MAP_HALF (GRID_N * CELL / 2.0)    /* nửa cạnh vùng bản đồ (m) */
#define POINT_SIZE 2                      /* kích thước mỗi chấm LiDAR trên Display (pixel) */

/* Cấp phát các lớp vẽ theo đúng kích thước Display */
static void ensure_layers(void) {
  if (display_dev == 0) return;
  int dw = wb_display_get_width(display_dev);
  int dh = wb_display_get_height(display_dev);
  if (pts != NULL && dw == img_w && dh == img_h) return;

  free(img); free(pts); free(trl);
  img = (unsigned char *)malloc((size_t)dw * dh * 4);
  pts = (unsigned char *)calloc((size_t)dw * dh, 1);
  trl = (unsigned char *)calloc((size_t)dw * dh, 1);
  last_px = last_py = -1;
  if (!img || !pts || !trl) {
    free(img); free(pts); free(trl);
    img = pts = trl = NULL;
    img_w = img_h = 0;
    return;
  }
  img_w = dw;
  img_h = dh;
}

/* Tọa độ thế giới (m) -> pixel trên Display, phía bắc nằm trên màn hình */
static bool world_to_px(double x, double y, int *px, int *py) {
  int ix = (int)floor((x + MAP_HALF) / (2.0 * MAP_HALF) * img_w);
  int iy = (int)floor((y + MAP_HALF) / (2.0 * MAP_HALF) * img_h);
  if (ix < 0 || ix >= img_w || iy < 0 || iy >= img_h) return false;
  *px = ix;
  *py = img_h - 1 - iy;
  return true;
}

/* Vẽ đường quỹ đạo: nối pixel trước với pixel hiện tại bằng đường thẳng (Bresenham) */
static void plot_trail(void) {
  int px, py;
  if (trl == NULL || !world_to_px(pose_x, pose_y, &px, &py)) return;
  if (last_px < 0) {
    trl[py * img_w + px] = 1;
  } else {
    int x0 = last_px, y0 = last_py;
    int dx = abs(px - x0), sx = (x0 < px) ? 1 : -1;
    int dy = -abs(py - y0), sy = (y0 < py) ? 1 : -1;
    int err = dx + dy;
    while (true) {
      trl[y0 * img_w + x0] = 1;
      if (x0 == px && y0 == py) break;
      int e2 = 2 * err;
      if (e2 >= dy) { err += dy; x0 += sx; }
      if (e2 <= dx) { err += dx; y0 += sy; }
    }
  }
  last_px = px;
  last_py = py;
}

static void update_map(void) {
  int res = wb_lidar_get_horizontal_resolution(lidar);
  double fov = wb_lidar_get_fov(lidar);
  double max_range = wb_lidar_get_max_range(lidar);
  const float *ranges = wb_lidar_get_range_image(lidar);
  if (ranges == NULL) return;

  ensure_layers();
  plot_trail();

  int rx = to_cell(pose_x), ry = to_cell(pose_y);
  if (in_map(rx, ry)) trail[rx][ry] = 1;

  /* Gốc tia là vị trí LiDAR, lùi 3 cm so với trục bánh xe */
  double ox = pose_x + LIDAR_X * cos(pose_th);
  double oy = pose_y + LIDAR_X * sin(pose_th);

  for (int i = 0; i < res; i++) {
    double a = beam_angle(i, res, fov);
    double r = ranges[i];
    bool hit = !beam_invalid(r) && r < max_range;
    double len = hit ? r : 0.9 * LIDAR_MIN;   /* tia không hợp lệ: chỉ đánh dấu trống đoạn rất gần */
    double beam = pose_th + a;
    double c = cos(beam), s = sin(beam);

    for (double d = 0.0; d < len; d += CELL * 0.9)
      add_logodds(to_cell(ox + d * c), to_cell(oy + d * s), L_FREE);

    if (hit) {
      add_logodds(to_cell(ox + r * c), to_cell(oy + r * s), L_OCC);

      int px, py;                              /* điểm chạm tường -> một chấm trắng POINT_SIZE x POINT_SIZE pixel */
      if (pts != NULL && world_to_px(ox + r * c, oy + r * s, &px, &py)) {
        for (int j = 0; j < POINT_SIZE; j++)
          for (int k2 = 0; k2 < POINT_SIZE; k2++)
            if (px + k2 < img_w && py + j < img_h)
              pts[(py + j) * img_w + (px + k2)] = 1;
      }
    }
  }
}

static void compose_image(void) {
  for (int i = 0; i < img_w * img_h; i++) {
    unsigned char *p = img + (size_t)i * 4;
    if (trl[i])      { p[0] = 0;   p[1] = 200; p[2] = 0;   }   /* quỹ đạo: xanh lá */
    else if (pts[i]) { p[0] = 255; p[1] = 255; p[2] = 255; }   /* điểm LiDAR: trắng */
    else             { p[0] = 0;   p[1] = 0;   p[2] = 0;   }   /* nền đen */
    p[3] = 255;
  }
}

static void draw_map(void) {
  if (display_dev == 0) return;
  ensure_layers();
  if (img == NULL) return;

  compose_image();
  WbImageRef ref = wb_display_image_new(display_dev, img_w, img_h, img, WB_IMAGE_BGRA);
  wb_display_image_paste(display_dev, ref, 0, 0, false);
  wb_display_image_delete(display_dev, ref);
}

/* Lưu đúng ảnh đang hiện trên Display ra file BMP để chụp/đưa vào báo cáo */
static void put_le32(unsigned char *p, unsigned v) {
  p[0] = (unsigned char)(v & 255);
  p[1] = (unsigned char)((v >> 8) & 255);
  p[2] = (unsigned char)((v >> 16) & 255);
  p[3] = (unsigned char)((v >> 24) & 255);
}

static void save_points_bmp(void) {
  if (img == NULL) return;
  compose_image();
  FILE *f = fopen("map_points.bmp", "wb");
  if (!f) return;

  int row = (img_w * 3 + 3) & ~3;
  unsigned char hdr[54] = {0};
  hdr[0] = 'B'; hdr[1] = 'M';
  put_le32(hdr + 2, (unsigned)(54 + row * img_h));
  put_le32(hdr + 10, 54);
  put_le32(hdr + 14, 40);
  put_le32(hdr + 18, (unsigned)img_w);
  put_le32(hdr + 22, (unsigned)img_h);
  hdr[26] = 1;
  hdr[28] = 24;
  fwrite(hdr, 1, 54, f);

  unsigned char *line = (unsigned char *)calloc((size_t)row, 1);
  if (line) {
    for (int y = img_h - 1; y >= 0; y--) {
      for (int x = 0; x < img_w; x++) {
        const unsigned char *p = img + ((size_t)y * img_w + x) * 4;
        line[x * 3 + 0] = p[0];
        line[x * 3 + 1] = p[1];
        line[x * 3 + 2] = p[2];
      }
      fwrite(line, 1, (size_t)row, f);
    }
    free(line);
  }
  fclose(f);
}

static void save_map(void) {
  FILE *f = fopen("map.pgm", "w");
  if (!f) return;
  fprintf(f, "P2\n%d %d\n255\n", GRID_N, GRID_N);
  for (int iy = GRID_N - 1; iy >= 0; iy--) {
    for (int ix = 0; ix < GRID_N; ix++) {
      int v;
      if (logodds[ix][iy] > OCC_THRESH) v = 0;          /* vật cản: đen */
      else if (logodds[ix][iy] < -OCC_THRESH) v = 254;  /* trống: trắng */
      else v = 205;                                     /* chưa biết: xám */
      fprintf(f, "%d ", v);
    }
    fprintf(f, "\n");
  }
  fclose(f);
}

static void drive(double v, double w) {
  double vl = v - w * AXLE / 2.0;
  double vr = v + w * AXLE / 2.0;
  double wl = clampd(vl / R_WHEEL, -MAX_WHEEL, MAX_WHEEL);
  double wr = clampd(vr / R_WHEEL, -MAX_WHEEL, MAX_WHEEL);
  wb_motor_set_velocity(left_motor, wl);
  wb_motor_set_velocity(right_motor, wr);
}

/* ---------- Điều hướng ---------- */
static void set_mode(Mode m, double now) {
  mode = m;
  mode_start = now;
  mode_x = pose_x;
  mode_y = pose_y;
  have_prev = false;
}

static void reset_ref(double now) {
  ref_x = pose_x;
  ref_y = pose_y;
  ref_th = pose_th;
  ref_time = now;
}

/* Đi theo lộ trình: hướng về điểm đường hiện tại, tới gần thì chuyển điểm kế tiếp, hết đường thì quay đầu */
static void follow_route(double *v, double *w) {
  if (wp < 0) {                                   /* lần đầu: chọn điểm đường gần nhất */
    double best = 1e9;
    for (int i = 0; i < ROUTE_N; i++) {
      double d = hypot(ROUTE[i][0] - pose_x, ROUTE[i][1] - pose_y);
      if (d < best) { best = d; wp = i; }
    }
    wp_dir = 1;
  }

  double dx = ROUTE[wp][0] - pose_x;
  double dy = ROUTE[wp][1] - pose_y;
  if (hypot(dx, dy) < LOOKAHEAD) {
    wp += wp_dir;
    if (wp >= ROUTE_N) { wp_dir = -1; wp = ROUTE_N - 2; }
    if (wp < 0)        { wp_dir = 1;  wp = 1; }
    dx = ROUTE[wp][0] - pose_x;
    dy = ROUTE[wp][1] - pose_y;
  }

  double alpha = atan2(dy, dx) - pose_th;
  while (alpha >  M_PI) alpha -= 2.0 * M_PI;
  while (alpha < -M_PI) alpha += 2.0 * M_PI;

  if (fabs(alpha) > 1.2) {                        /* lệch hướng nhiều (đầu/cuối lộ trình): quay tại chỗ */
    *v = 0.0;
    *w = (alpha > 0.0) ? ROT_SPEED : -ROT_SPEED;
    return;
  }

  *w = clampd(KH * alpha, -MAX_W, MAX_W);
  *v = V_CRUISE * (1.0 - 0.75 * clampd(fabs(alpha) / 1.0, 0.0, 1.0));

  /* Lớp an toàn bằng LiDAR: giảm tốc khi phía trước gần */
  if (front_min < FRONT_SLOW)
    *v *= clampd((front_min - TOO_CLOSE) / (FRONT_SLOW - TOO_CLOSE), 0.2, 1.0);
}

static void navigate(double now, double dt, double *v, double *w) {
  *v = 0.0;
  *w = 0.0;

  if (ref_time < 0.0)
    reset_ref(now);

  if (mode == M_BACK) {
    if (now - mode_start < BACK_TIME) {
      *v = -0.08;
      return;
    }
    if (forced) {
      forced = false;
      set_mode(M_FORCE, now);
    } else {
      reset_ref(now);
      set_mode(M_FOLLOW, now);
    }
    return;
  }

  if (mode == M_FORCE) {
    if (now - mode_start > FORCE_TIME || front_min > FRONT_SLOW + 0.10) {
      reset_ref(now);
      set_mode(M_FOLLOW, now);
      return;
    }
    *w = escape_dir * ROT_SPEED;
    return;
  }

  /* Kiểm tra kẹt bằng độ dịch chuyển thực */
  if (now - ref_time >= STUCK_WINDOW) {
    double dx = pose_x - ref_x;
    double dy = pose_y - ref_y;
    double disp = sqrt(dx * dx + dy * dy);
    double dth = fabs(atan2(sin(pose_th - ref_th), cos(pose_th - ref_th)));
    reset_ref(now);
    if (disp < STUCK_RADIUS && dth < 0.5) {      /* không dịch chuyển và cũng không xoay */
      printf("KET: dich chuyen %.3f m trong %.0f s (t=%.1f)\n", disp, STUCK_WINDOW, now);
      escape_dir = (left_avg >= right_avg) ? 1 : -1;
      forced = true;
      set_mode(M_BACK, now);
      return;
    }
  }

  /* Quá sát tường phía trước: lùi một đoạn */
  if (front_min < TOO_CLOSE) {
    forced = false;
    set_mode(M_BACK, now);
    return;
  }

  if (NAV_MODE == 0) {
    follow_route(v, w);
    return;
  }

  /* ---- NAV_MODE 1: bám tường trái ---- */
  /* Vòng qua đầu tường: tiến thẳng một đoạn ngắn, rồi quay trái cho tới khi bắt lại tường */
  if (mode == M_LOST_FWD) {
    double dx = pose_x - mode_x, dy = pose_y - mode_y;
    if (sqrt(dx * dx + dy * dy) >= LOST_FWD || front_min < FRONT_STOP) {
      set_mode(M_LOST_TURN, now);
      return;
    }
    *v = V_SLOW;
    return;
  }
  if (mode == M_LOST_TURN) {
    if (left_min < ACQUIRE_DIST) {
      set_mode(M_FOLLOW, now);
      return;
    }
    if (now - mode_start > LOST_TURN_MAX) {
      set_mode(M_SEEK, now);
      return;
    }
    *v = 0.04;
    *w = SEARCH_W;
    return;
  }
  if (mode == M_SEEK) {            /* không thấy tường: đi thẳng cho tới khi gặp tường */
    if (left_min < ACQUIRE_DIST || front_min < FRONT_SLOW) {
      set_mode(M_FOLLOW, now);
      return;
    }
    *v = V_CRUISE;
    return;
  }

  /* ----- M_FOLLOW ----- */

  /* Mất tường bên trái (đầu tường) */
  if (left_min > LEFT_OPEN && front_min > ARC_FRONT_MIN) {
    set_mode(M_LOST_FWD, now);
    *v = V_SLOW;
    return;
  }

  /* Vật cản phía trước: giảm tốc và bẻ phải liên tục */
  if (front_min < FRONT_SLOW) {
    double g = clampd((FRONT_SLOW - front_min) / (FRONT_SLOW - FRONT_STOP), 0.0, 1.0);
    *v = V_CRUISE * (1.0 - 0.85 * g);
    *w = -ROT_SPEED * g;
    have_prev = false;
    return;
  }

  /* Bám tường trái bằng bộ điều khiển PD theo khoảng cách */
  double e = left_min - WALL_DIST;
  if (have_prev && dt > 0.0) {
    double ed = (left_min - prev_left) / dt;
    ed_f = 0.7 * ed_f + 0.3 * ed;
  } else {
    ed_f = 0.0;
  }
  prev_left = left_min;
  have_prev = true;

  *w = clampd(KP * e + KD * ed_f, -MAX_W, MAX_W);
  *v = V_CRUISE;
}

int main(void) {
  wb_robot_init();
  printf("Wall-follow mapping controller started...\n");

  init_devices();

  int res = wb_lidar_get_horizontal_resolution(lidar);

  FILE *pose_log = fopen("pose.csv", "w");
  FILE *scan_log = fopen("scan.csv", "w");
  if (pose_log)
    fprintf(pose_log, "t,odo_x,odo_y,odo_th,gt_x,gt_y,gt_th\n");
  if (scan_log) {
    fprintf(scan_log, "t");
    for (int i = 0; i < res; i++)
      fprintf(scan_log, ",range_%d", i);
    fprintf(scan_log, "\n");
  }

  set_mode(M_FOLLOW, wb_robot_get_time());
  double dt = time_step / 1000.0;

  int k = 0;
  while (true) {
    double now = wb_robot_get_time();

    update_pose();
    analyze_lidar();
    if (k % 2 == 0)
      update_map();

    double v, w;
    navigate(now, dt, &v, &w);
    drive(v, w);

    k++;

    if (k % 25 == 0)
      printf("t=%.2f %-9s front=%.3f left=%.3f v=%.2f w=%.2f pos=(%.2f,%.2f) yaw=%.0f\n",
             now, MODE_NAMES[mode], front_min, left_min, v, w,
             pose_x, pose_y, pose_th * 180.0 / M_PI);

    if (k % 10 == 0)
      draw_map();

    if (k % 300 == 0) {
      save_map();
      save_points_bmp();
    }

    if (pose_log)
      fprintf(pose_log, "%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",
              now, odo_x, odo_y, odo_th, gt_x, gt_y, gt_th);

    if (scan_log && k % 5 == 0) {
      const float *ranges = wb_lidar_get_range_image(lidar);
      if (ranges) {
        fprintf(scan_log, "%.3f", now);
        for (int i = 0; i < res; i++)
          fprintf(scan_log, ",%.4f", ranges[i]);
        fprintf(scan_log, "\n");
      }
    }

    if (k % 10 == 0) {
      if (pose_log) fflush(pose_log);
      if (scan_log) fflush(scan_log);
      fflush(stdout);
    }

    step_sim();
  }

  if (pose_log) fclose(pose_log);
  if (scan_log) fclose(scan_log);
  wb_robot_cleanup();
  return EXIT_SUCCESS;
}
