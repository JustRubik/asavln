/*
 * my_controller_1.c — TurtleBot3 Burger + LDS-01 (Webots R2025a, world ENU)
 *
 * Không dùng lộ trình viết sẵn: robot tự khám phá môi trường bất kỳ.
 * Lập bản đồ occupancy grid (log-odds) + khám phá biên (frontier exploration):
 *   1. Quay 1 vòng tại chỗ để có bản đồ ban đầu.
 *   2. Tìm "frontier" gần nhất (ô trống nằm sát vùng chưa biết) bằng Dijkstra
 *      trên lưới, có phạt chi phí gần tường để đường đi tránh xa tường.
 *   3. Bám đường bằng pure pursuit, giảm tốc / dừng khi phía trước sát vật cản.
 *   4. Phát hiện kẹt (không tiến được, quẩn tại chỗ, quá thời gian tới goal)
 *      -> lùi, quay về hướng thoáng nhất, chạy ngắn, đưa goal vào blacklist.
 *   5. Hết frontier -> quay về điểm xuất phát (tuỳ chọn), lưu map.pgm.
 *
 * Yêu cầu: Robot node để supervisor TRUE nếu muốn dùng ground truth
 * (USE_GROUND_TRUTH 1). Nếu không, controller tự chuyển sang odometry.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>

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
#define ROBOT_R     0.105     /* bán kính thân robot (m) */

/* ---------- LiDAR ----------
 * Webots trả range image từ trái (+fov/2) sang phải (-fov/2).
 * LIDAR_SIGN chỉ là giá trị khởi đầu: lúc bắt đầu, controller tự kiểm tra chiều quét
 * bằng cách so 2 lần quét trước/sau khi quay ~35 độ, sai thì tự đảo dấu.          */
#define LIDAR_SIGN        1.0
#define CALIB_ANGLE       0.6       /* rad quay để tự kiểm tra (chiều LiDAR + ground truth) */
#define LIDAR_YAW_OFFSET  0.0
#define LIDAR_MIN_VALID   0.12      /* minRange LDS-01: gần hơn mức này Webots trả về inf */
#define LIDAR_X          -0.03      /* LiDAR lùi 3 cm so với tâm robot (lấy theo code cũ của bạn) */

#define USE_GROUND_TRUTH  1       /* 1: ground truth nếu có supervisor; 0: odometry */
#define RETURN_HOME       1       /* 1: khám phá xong thì quay về điểm đích HOME_X, HOME_Y */
#define HOME_X            0.0     /* toạ độ world (m) robot phải về sau khi khám phá xong */
#define HOME_Y            0.0
#define HOME_TH           0.0     /* góc cuối (rad), rotation 0 0 1 0 */
#define HOME_SOFT_W       0.3     /* đường về: giảm phạt gần tường để ưu tiên ngắn (vẫn giữ R_LETHAL) */
#define SMOOTH_CLEAR      (R_LETHAL + 0.05)  /* khoảng cách tối thiểu tới vật cản khi kéo căng đường */
#define COVERAGE_MODE     1       /* 1: lập bản đồ xong thì đi phủ kín mọi vùng thân robot chưa đi qua */
#define COVER_R           0.22    /* ô cách quỹ đạo tâm robot < COVER_R coi là "đã đi qua" (m) */
#define COVER_MIN_AREA    0.04    /* chỉ đi tới vùng chưa qua có diện tích >= mức này (m2); dải mỏng ven tường bỏ qua */

/* ---------- Bản đồ ---------- */
#define GRID_N      480           /* 480 x 0.025 = 12 m mỗi chiều (±6 m quanh điểm xuất phát). Map lớn hơn thì tăng */
#define CELL        0.025
#define L_OCC       0.85
#define L_FREE     -0.40
#define L_MAX       4.0
#define L_OCC_TH    0.6           /* L > ngưỡng này: có vật cản */
#define L_WALL      1.6           /* L > ngưỡng này: tường đã chắc chắn -> không bao giờ bị xoá, tia dừng tại đây */
#define L_FREE_TH  -0.3           /* L < ngưỡng này: trống */
#define MAP_MAX_R   2.5           /* chỉ tin tia trong bán kính này (m) */
#define MAP_FILE    "map.pgm"

/* ---------- Lập kế hoạch ---------- */
#define R_LETHAL      0.13        /* tâm robot không được gần vật cản hơn (m) */
#define R_TIGHT       (ROBOT_R + 0.01)   /* chế độ khe hẹp: chỉ dùng khi không còn đường nào khác */
#define R_SOFT        0.30        /* trong khoảng này bị phạt chi phí, đi giữa lối */
#define SOFT_COST     8.0
#define UNKNOWN_COST  3.0
#define ESCAPE_R      0.30        /* quanh vị trí hiện tại cho phép đi qua vùng lethal để thoát */
#define REPLAN_PERIOD 1.0
#define GOAL_REACHED  0.15
#define HOME_TOL      0.03        /* sai số cho phép khi về đích cuối (m) */
#define MIN_GOAL_DIST 0.25
#define BLACKLIST_R   0.25
#define MAX_BLACKLIST 512
#define MAX_PATH      4096
#define MIN_FRONTIER_LEN 0.20     /* cụm frontier ngắn hơn (m) bị bỏ qua: thường là hốc không thể nhìn thấy */
#define HEADING_BIAS  0.15        /* ưu tiên frontier phía trước (m chi phí / rad lệch hướng): đỡ quay đầu qua lại */
#define GOAL_CLEARANCE 0.16       /* goal phải cách vật cản ít nhất (m) */

/* ---------- Chuyển động ---------- */
#define V_MAX          0.15
#define W_MAX          1.6
#define W_TURN         1.2        /* tốc độ quay tại chỗ */
#define K_W            2.2
#define LOOKAHEAD      0.25
#define TURN_IN_PLACE  0.9        /* sai lệch hướng > ngưỡng: quay tại chỗ */
#define FRONT_SLOW     0.20       /* khoảng hở phía trước (thân robot tới vật cản) bắt đầu giảm tốc */
#define FRONT_STOP     0.04       /* khoảng hở nhỏ hơn mức này thì không tiến nữa */
#define FRONT_PANIC    0.12       /* có điểm nào phía trước gần tâm hơn mức này: recovery ngay */
#define BODY_R         (ROBOT_R + 0.005)   /* bán kính dùng để tính va chạm khi đi thẳng */

/* ---------- Phát hiện kẹt & thoát ---------- */
#define STUCK_WINDOW   3.0        /* có lệnh tiến mà 3 s đi chưa được STUCK_DIST */
#define STUCK_DIST     0.06
#define IDLE_WINDOW    8.0        /* 8 s không dịch chuyển (kể cả quay qua lại) */
#define IDLE_DIST      0.10
#define BACK_TIME      0.8
#define V_BACK         0.08
#define RTURN_TIME     3.0
#define RFWD_TIME      0.8
#define V_RFWD         0.10
#define MAX_RECOVER_PER_GOAL 2

/* =================================================================== */

typedef enum { S_SPIN, S_EXPLORE, S_R_BACK, S_R_TURN, S_R_FWD, S_HOME, S_ALIGN, S_DONE } State;
static const char *STATE_NAMES[] = { "SPIN", "EXPLORE", "R_BACK", "R_TURN", "R_FWD", "HOME", "ALIGN", "DONE" };

static WbDeviceTag left_motor, right_motor, left_enc, right_enc, lidar, display_dev;
static WbNodeRef self_node = NULL;
static bool use_gt = false, gt_enu = true;
static double lidar_sign = LIDAR_SIGN;

/* tự kiểm tra lúc khởi động */
static bool   calib_done = false;
static float *calib_scan = NULL;
static double calib_odo_th0, calib_gt_th0, calib_odo_acc = 0.0, calib_odo_prev;
static int time_step = 32;

/* pose */
static double prev_l, prev_r;
static double odo_x, odo_y, odo_th;
static double pose_x, pose_y, pose_th;
static double home_x, home_y;
static double map_origin_x, map_origin_y;
static double last_w_cmd = 0.0;

/* lidar */
static int    lid_res;
static double lid_fov, lid_max;
static const float *ranges;
static double front_clear, back_clear, front_near;
static int    front_block_side = 0;   /* +1: điểm chặn phía trước nằm bên trái, -1: bên phải */

/* bản đồ & planner */
static float  logodds[GRID_N * GRID_N];
static float  obs_dist[GRID_N * GRID_N];     /* khoảng cách tới vật cản (m) */
static float  gcost[GRID_N * GRID_N];
static int    parent[GRID_N * GRID_N];
static unsigned char cls[GRID_N * GRID_N];   /* 0 chưa biết, 1 trống, 2 vật cản */
static int    fr_label[GRID_N * GRID_N];     /* nhãn cụm frontier, -1 nếu không phải frontier */
static int    fr_size[GRID_N * GRID_N];      /* số ô của từng cụm */

typedef struct { float c; int i; } HeapItem;
static HeapItem *heap = NULL;
static int heap_n = 0, heap_cap = 0;

static double path_x[MAX_PATH], path_y[MAX_PATH];
static int path_n = 0, path_idx = 0;
static int goal_cell = -1;
static int goal_kind = 0;
static double lethal_r = R_LETHAL;      /* R_LETHAL bình thường, R_TIGHT khi phải lách khe hẹp */
static double goal_tol = GOAL_REACHED;               /* 0: frontier (lập bản đồ), 1: điểm phủ kín */
static unsigned char covered[GRID_N * GRID_N];
static double goal_set_time = 0.0, goal_timeout = 0.0;
static int recover_count = 0;

static double bl_x[MAX_BLACKLIST], bl_y[MAX_BLACKLIST];
static int bl_n = 0;

/* trạng thái */
static State state = S_SPIN;
static double state_start = 0.0;
static double spin_acc = 0.0, spin_prev_th = 0.0;
static double recover_heading = 0.0;
static bool force_replan = true;
static State resume_state = S_EXPLORE;   /* recovery xong thì quay lại trạng thái này */
static double next_plan = 0.0, next_disp = 0.0, next_save = 30.0, next_log = 0.0;

/* phát hiện kẹt */
static double stuck_ref_x, stuck_ref_y, stuck_ref_t, stuck_cmdv_acc;
static int    stuck_cmdv_n;
static double idle_ref_x, idle_ref_y, idle_ref_t;

/* thống kê & log */
static unsigned char visits[GRID_N * GRID_N];   /* số lần robot đi vào mỗi ô (bão hoà 255) */
static int    last_cell = -1;
static double travel = 0.0, last_tx, last_ty;
static double explore_done_t = -1.0, map_done_t = -1.0;
static int    home_fail = 0;
static double home_plan_len = -1.0, home_line_len = 0.0, home_travel0 = 0.0, home_done_t = -1.0;
static int    home_replans = 0;
static FILE  *pose_log = NULL, *scan_log = NULL;

/* display */
static unsigned char *disp_buf = NULL;
static int disp_w = 0, disp_h = 0;

/* =================================================================== */

static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

static double norm_ang(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

static double now(void) { return wb_robot_get_time(); }

static void set_state(State s) {
  if (s != state) printf("[%7.1fs] %s -> %s\n", now(), STATE_NAMES[state], STATE_NAMES[s]);
  state = s;
  state_start = now();
}

/* ---------- lưới ---------- */
static inline int cell_ix(double x) { return (int)floor((x - map_origin_x) / CELL) + GRID_N / 2; }
static inline int cell_iy(double y) { return (int)floor((y - map_origin_y) / CELL) + GRID_N / 2; }
static inline bool in_grid(int gx, int gy) { return gx >= 0 && gy >= 0 && gx < GRID_N && gy < GRID_N; }
static inline int  IDX(int gx, int gy) { return gy * GRID_N + gx; }
static inline double cell_wx(int gx) { return map_origin_x + (gx - GRID_N / 2 + 0.5) * CELL; }
static inline double cell_wy(int gy) { return map_origin_y + (gy - GRID_N / 2 + 0.5) * CELL; }

static inline unsigned char classify(float l) {
  if (l > L_OCC_TH) return 2;
  if (l < L_FREE_TH) return 1;
  return 0;
}

/* ---------- lưu bản đồ ---------- */
/* khung bao vùng đã biết (thêm lề) */
static void known_bbox(int *x0, int *y0, int *x1, int *y1, int margin) {
  *x0 = GRID_N; *y0 = GRID_N; *x1 = -1; *y1 = -1;
  for (int y = 0; y < GRID_N; y++)
    for (int x = 0; x < GRID_N; x++)
      if (classify(logodds[IDX(x, y)])) {
        if (x < *x0) *x0 = x;
        if (x > *x1) *x1 = x;
        if (y < *y0) *y0 = y;
        if (y > *y1) *y1 = y;
      }
  if (*x1 < 0) { *x0 = *y0 = GRID_N / 2 - 20; *x1 = *y1 = GRID_N / 2 + 20; }
  *x0 = *x0 - margin < 0 ? 0 : *x0 - margin;
  *y0 = *y0 - margin < 0 ? 0 : *y0 - margin;
  *x1 = *x1 + margin >= GRID_N ? GRID_N - 1 : *x1 + margin;
  *y1 = *y1 + margin >= GRID_N ? GRID_N - 1 : *y1 + margin;
}

/* map.pgm (P2): 0 vật cản, 254 trống, 205 chưa biết; chỉ lưu vùng đã biết */
static void save_map(void) {
  int x0, y0, x1, y1;
  known_bbox(&x0, &y0, &x1, &y1, 4);
  FILE *f = fopen(MAP_FILE, "w");
  if (!f) { printf("Khong ghi duoc %s\n", MAP_FILE); return; }
  fprintf(f, "P2\n# resolution=%.3f origin_x=%.3f origin_y=%.3f (goc duoi-trai, m)\n%d %d\n255\n",
          CELL, cell_wx(x0) - CELL / 2, cell_wy(y0) - CELL / 2, x1 - x0 + 1, y1 - y0 + 1);
  for (int gy = y1; gy >= y0; gy--) {
    for (int gx = x0; gx <= x1; gx++) {
      unsigned char c = classify(logodds[IDX(gx, gy)]);
      fprintf(f, "%d ", c == 2 ? 0 : (c == 1 ? 254 : 205));
    }
    fprintf(f, "\n");
  }
  fclose(f);
}

/* ---------- pose ---------- */
static bool read_ground_truth(double *x, double *y, double *th) {
  if (!self_node) return false;
  const double *p = wb_supervisor_node_get_position(self_node);
  const double *R = wb_supervisor_node_get_orientation(self_node);
  if (!p || !R) return false;
  if (gt_enu) {             /* Webots >= R2022a: Z hướng lên */
    *x = p[0]; *y = p[1];
    *th = atan2(R[3], R[0]);
  } else {                  /* NUE cũ: Y hướng lên */
    *x = p[0]; *y = -p[2];
    *th = atan2(-R[6], R[0]);
  }
  *th = norm_ang(*th);
  return true;
}

static void update_pose(void) {
  double l = wb_position_sensor_get_value(left_enc);
  double r = wb_position_sensor_get_value(right_enc);
  double dl = (l - prev_l) * R_WHEEL, dr = (r - prev_r) * R_WHEEL;
  prev_l = l; prev_r = r;
  double d = 0.5 * (dl + dr), dth = (dr - dl) / AXLE;
  double mid = odo_th + 0.5 * dth;
  odo_x += d * cos(mid);
  odo_y += d * sin(mid);
  odo_th = norm_ang(odo_th + dth);

  double gx, gy, gth;
  if (use_gt && read_ground_truth(&gx, &gy, &gth)) {
    pose_x = gx; pose_y = gy; pose_th = gth;
  } else {
    pose_x = odo_x; pose_y = odo_y; pose_th = odo_th;
  }
}

/* ---------- lidar ---------- */
static double beam_angle(int i) {
  return norm_ang(lidar_sign * (lid_fov / 2.0 - (i + 0.5) * lid_fov / lid_res) + LIDAR_YAW_OFFSET);
}

static bool beam_valid(float r) { return !isnan(r) && !isinf(r) && r >= LIDAR_MIN_VALID && r < lid_max * 0.995; }

/* tia inf là "vật quá sát (< minRange)" chỉ khi tia hợp lệ gần nhất ở CẢ HAI phía đều ngắn.
 * Tia đi lọt qua mép vật cản ra khoảng trống xa (inf) chỉ có tia ngắn ở một phía. */
static bool near_close_beam(int i) {
  for (int dir = -1; dir <= 1; dir += 2) {
    bool close = false;
    for (int k = 1; k <= 60; k++) {
      float r = ranges[((i + dir * k) % lid_res + lid_res) % lid_res];
      if (beam_valid(r)) { close = r < 0.25; break; }
    }
    if (!close) return false;
  }
  return true;
}

static void analyze_lidar(void) {
  ranges = wb_lidar_get_range_image(lidar);
  front_clear = back_clear = front_near = lid_max;
  if (!ranges) return;
  for (int i = 0; i < lid_res; i++) {
    float r = ranges[i];
    if (!beam_valid(r)) {
      /* inf cạnh các tia rất gần = vật cản gần hơn minRange (robot đang dí sát tường) */
      if (!isinf(r) || !near_close_beam(i)) continue;
      r = 0.9f * LIDAR_MIN_VALID;
    }
    double a = beam_angle(i);
    double px = LIDAR_X + r * cos(a), py = r * sin(a);   /* toạ độ so với tâm robot */
    double d = hypot(px, py);
    if (px > 0.0 && fabs(atan2(py, px)) < 1.0 && d < front_near) front_near = d;
    if (fabs(py) < BODY_R) {
      /* đi thẳng thêm bao xa thì thân robot (hình tròn) chạm điểm này */
      double gap = fabs(px) - sqrt(BODY_R * BODY_R - py * py);
      if (gap < 0) gap = 0;
      if (px > 0 && gap < front_clear) { front_clear = gap; front_block_side = py >= 0 ? 1 : -1; }
      if (px < 0 && gap < back_clear) back_clear = gap;
    }
  }
}

/* nếu robot (hình tròn BODY_R) đi thẳng theo hướng rel (rad, so với đầu robot) thì đi được bao xa trước khi chạm */
static double dir_gap(double rel) {
  double g = lid_max;
  if (!ranges) return g;
  double c = cos(rel), sn = sin(rel);
  for (int i = 0; i < lid_res; i++) {
    float r = ranges[i];
    if (!beam_valid(r)) {
      if (!isinf(r) || !near_close_beam(i)) continue;
      r = 0.9f * LIDAR_MIN_VALID;
    }
    double a = beam_angle(i);
    double px = LIDAR_X + r * cos(a), py = r * sin(a);
    double fx = px * c + py * sn, fy = -px * sn + py * c;   /* toạ độ theo hướng rel */
    if (fx <= 0 || fabs(fy) >= BODY_R) continue;
    double gap = fx - sqrt(BODY_R * BODY_R - fy * fy);
    if (gap < g) g = gap < 0 ? 0 : gap;
  }
  return g;
}

/* hướng thoáng nhất (góc tuyệt đối), trung bình trượt ±12 tia */
static double best_open_heading(void) {
  double best = -1.0, best_a = pose_th + M_PI;
  if (!ranges) return best_a;
  for (int i = 0; i < lid_res; i += 2) {
    double s = 0.0, mn = 1e9;
    for (int k = -12; k <= 12; k++) {
      float r = ranges[(i + k + lid_res) % lid_res];
      double v = beam_valid(r) ? r : (isinf(r) && !near_close_beam(i) ? lid_max : 0.1);
      s += v;
      if (v < mn) mn = v;
    }
    double score = s / 25.0 + 2.0 * mn;
    /* tránh chọn đúng hướng vừa đâm vào */
    double a = beam_angle(i);
    if (fabs(a) < 0.5) score *= 0.6;
    if (score > best) { best = score; best_a = pose_th + a; }
  }
  return norm_ang(best_a);
}

/* ---------- cập nhật bản đồ ---------- */
static void add_l(int gx, int gy, float d) {
  if (!in_grid(gx, gy)) return;
  float *p = &logodds[IDX(gx, gy)];
  /* tường đã chắc chắn thì không bị xoá; mới thấy 1-2 lần thì khó xoá (tránh "ăn mòn" tường) */
  if (d < 0 && *p > L_WALL) return;
  if (d < 0 && *p > L_OCC_TH) d *= 0.2f;
  *p = (float)clampd(*p + d, -L_MAX, L_MAX);
}

static void trace_ray(int x0, int y0, int x1, int y1, bool hit) {
  int dx = abs(x1 - x0), dy = -abs(y1 - y0);
  int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  int x = x0, y = y0;
  while (!(x == x1 && y == y1)) {
    /* gặp tường đã biết chắc thì dừng: tia lọt qua khe nối / tia inf không được vẽ trống xuyên tường */
    if (!(x == x0 && y == y0) && in_grid(x, y) && logodds[IDX(x, y)] > L_WALL) return;
    add_l(x, y, L_FREE);
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x += sx; }
    if (e2 <= dx) { err += dx; y += sy; }
    if (!in_grid(x, y) && !in_grid(x1, y1)) break;
  }
  add_l(x1, y1, hit ? L_OCC : L_FREE);
}

static void update_map(void) {
  if (!ranges) return;
  /* với odometry, quay nhanh làm scan bị méo -> bỏ qua */
  if (!use_gt && fabs(last_w_cmd) > 1.0) return;

  double ox = pose_x + LIDAR_X * cos(pose_th), oy = pose_y + LIDAR_X * sin(pose_th);
  int rx = cell_ix(ox), ry = cell_iy(oy);
  if (!in_grid(rx, ry)) return;

  for (int i = 0; i < lid_res; i++) {
    float rr = ranges[i];
    double r;
    bool hit = true;
    if (isnan(rr)) continue;
    if (isinf(rr) || rr >= lid_max * 0.995) {
      if (near_close_beam(i)) continue;
      r = MAP_MAX_R; hit = false;
    } else if (rr < LIDAR_MIN_VALID) {
      continue;
    } else {
      r = rr;
    }
    if (r > MAP_MAX_R) { r = MAP_MAX_R; hit = false; }
    double a = pose_th + beam_angle(i);
    double ca = cos(a), sa = sin(a);
    if (hit) {
      /* vùng trống chỉ tới trước điểm chạm 1 ô, ô chứa điểm chạm là vật cản */
      double rf = r - CELL;
      if (rf > 0) trace_ray(rx, ry, cell_ix(ox + rf * ca), cell_iy(oy + rf * sa), false);
      add_l(cell_ix(ox + r * ca), cell_iy(oy + r * sa), L_OCC);
    } else {
      trace_ray(rx, ry, cell_ix(ox + r * ca), cell_iy(oy + r * sa), false);
    }
  }

  /* chỗ robot đang đứng chắc chắn trống (chỉ các ô nằm trọn trong thân robot) */
  rx = cell_ix(pose_x); ry = cell_iy(pose_y);
  double clear_r = ROBOT_R - 0.75 * CELL;
  int rc = (int)ceil(ROBOT_R / CELL);
  for (int dy = -rc; dy <= rc; dy++)
    for (int dx = -rc; dx <= rc; dx++) {
      int gx = rx + dx, gy = ry + dy;
      if (!in_grid(gx, gy)) continue;
      if (hypot(cell_wx(gx) - pose_x, cell_wy(gy) - pose_y) > clear_r) continue;
      if (logodds[IDX(gx, gy)] > -1.0f) logodds[IDX(gx, gy)] = -1.0f;
    }
}

/* ---------- heap cho Dijkstra ---------- */
static void heap_push(float c, int i) {
  if (heap_n >= heap_cap) {
    heap_cap = heap_cap ? heap_cap * 2 : 65536;
    heap = (HeapItem *)realloc(heap, sizeof(HeapItem) * heap_cap);
  }
  int k = heap_n++;
  while (k > 0) {
    int p = (k - 1) / 2;
    if (heap[p].c <= c) break;
    heap[k] = heap[p];
    k = p;
  }
  heap[k].c = c; heap[k].i = i;
}

static HeapItem heap_pop(void) {
  HeapItem top = heap[0], last = heap[--heap_n];
  int k = 0;
  for (;;) {
    int l = 2 * k + 1, r = l + 1, m = k;
    float mc = last.c;
    if (l < heap_n && heap[l].c < mc) { m = l; mc = heap[l].c; }
    if (r < heap_n && heap[r].c < mc) { m = r; }
    if (m == k) break;
    heap[k] = heap[m];
    k = m;
  }
  if (heap_n > 0) heap[k] = last;
  return top;
}

/* ---------- distance transform (chamfer 3-4) ---------- */
static void compute_obstacle_distance(void) {
  static int dt[GRID_N * GRID_N];
  const int INF = 1 << 28;
  for (int i = 0; i < GRID_N * GRID_N; i++) {
    cls[i] = classify(logodds[i]);
    dt[i] = cls[i] == 2 ? 0 : INF;
  }
  for (int y = 0; y < GRID_N; y++)
    for (int x = 0; x < GRID_N; x++) {
      int i = IDX(x, y), v = dt[i];
      if (x > 0 && dt[i - 1] + 3 < v) v = dt[i - 1] + 3;
      if (y > 0) {
        if (dt[i - GRID_N] + 3 < v) v = dt[i - GRID_N] + 3;
        if (x > 0 && dt[i - GRID_N - 1] + 4 < v) v = dt[i - GRID_N - 1] + 4;
        if (x < GRID_N - 1 && dt[i - GRID_N + 1] + 4 < v) v = dt[i - GRID_N + 1] + 4;
      }
      dt[i] = v;
    }
  for (int y = GRID_N - 1; y >= 0; y--)
    for (int x = GRID_N - 1; x >= 0; x--) {
      int i = IDX(x, y), v = dt[i];
      if (x < GRID_N - 1 && dt[i + 1] + 3 < v) v = dt[i + 1] + 3;
      if (y < GRID_N - 1) {
        if (dt[i + GRID_N] + 3 < v) v = dt[i + GRID_N] + 3;
        if (x < GRID_N - 1 && dt[i + GRID_N + 1] + 4 < v) v = dt[i + GRID_N + 1] + 4;
        if (x > 0 && dt[i + GRID_N - 1] + 4 < v) v = dt[i + GRID_N - 1] + 4;
      }
      dt[i] = v;
    }
  for (int i = 0; i < GRID_N * GRID_N; i++)
    obs_dist[i] = dt[i] >= INF ? 99.0f : (float)(dt[i] / 3.0 * CELL);
}

static bool is_blacklisted(double x, double y) {
  for (int k = 0; k < bl_n; k++) {
    double dx = x - bl_x[k], dy = y - bl_y[k];
    if (dx * dx + dy * dy < BLACKLIST_R * BLACKLIST_R) return true;
  }
  return false;
}

static void blacklist_add(double x, double y) {
  if (bl_n < MAX_BLACKLIST) { bl_x[bl_n] = x; bl_y[bl_n] = y; bl_n++; }
  else { memmove(bl_x, bl_x + 1, sizeof(double) * (MAX_BLACKLIST - 1));
         memmove(bl_y, bl_y + 1, sizeof(double) * (MAX_BLACKLIST - 1));
         bl_x[MAX_BLACKLIST - 1] = x; bl_y[MAX_BLACKLIST - 1] = y; }
  printf("[%7.1fs] blacklist goal (%.2f, %.2f), tong %d\n", now(), x, y, bl_n);
  /* bỏ luôn mảng xung quanh khỏi danh sách cần phủ kín */
  int cx = cell_ix(x), cy = cell_iy(y), rc = (int)(BLACKLIST_R / CELL) + 1;
  for (int dy = -rc; dy <= rc; dy++)
    for (int dx = -rc; dx <= rc; dx++)
      if (in_grid(cx + dx, cy + dy) && (dx * dx + dy * dy) * CELL * CELL <= BLACKLIST_R * BLACKLIST_R)
        covered[IDX(cx + dx, cy + dy)] = 1;
}

static int count_unknown8(int i) {
  int x = i % GRID_N, y = i / GRID_N, n = 0;
  for (int dy = -1; dy <= 1; dy++)
    for (int dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      int nx = x + dx, ny = y + dy;
      if (in_grid(nx, ny) && cls[IDX(nx, ny)] == 0) n++;
    }
  return n;
}

/* frontier: ô trống kề ít nhất 2 ô chưa biết thuộc một vùng chưa biết thật sự
 * (không tính các vệt chưa biết mảnh 1 ô nằm giữa hai tia LiDAR ở xa) */
static bool is_frontier(int i) {
  if (cls[i] != 1) return false;
  int x = i % GRID_N, y = i / GRID_N, big = 0;
  for (int dy = -1; dy <= 1; dy++)
    for (int dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      int nx = x + dx, ny = y + dy;
      if (!in_grid(nx, ny)) continue;
      int n = IDX(nx, ny);
      if (cls[n] == 0 && count_unknown8(n) >= 4) big++;
    }
  return big >= 2;
}

/* gán nhãn các cụm frontier liên thông (8 hướng) */
static void label_frontiers(void) {
  static int stack[GRID_N * GRID_N];
  int nlab = 0;
  for (int i = 0; i < GRID_N * GRID_N; i++) fr_label[i] = is_frontier(i) ? -2 : -1;
  for (int i = 0; i < GRID_N * GRID_N; i++) {
    if (fr_label[i] != -2) continue;
    int sp = 0, size = 0;
    stack[sp++] = i;
    fr_label[i] = nlab;
    while (sp > 0) {
      int c = stack[--sp];
      size++;
      int x = c % GRID_N, y = c / GRID_N;
      for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
          int nx = x + dx, ny = y + dy;
          if (!in_grid(nx, ny)) continue;
          int n = IDX(nx, ny);
          if (fr_label[n] == -2) { fr_label[n] = nlab; stack[sp++] = n; }
        }
    }
    fr_size[nlab++] = size;
  }
}

static bool goal_ok(int i) {
  if (fr_label[i] < 0 || fr_size[fr_label[i]] * CELL < MIN_FRONTIER_LEN) return false;
  if (obs_dist[i] < lethal_r + 0.015) return false;      /* chỉ cần đủ chỗ cho robot đứng */
  double gx = cell_wx(i % GRID_N), gy = cell_wy(i / GRID_N);
  if (hypot(gx - pose_x, gy - pose_y) < MIN_GOAL_DIST) return false;
  return !is_blacklisted(gx, gy);
}

/* Tìm đường trên lưới từ vị trí robot.
 *   goal < 0 : Dijkstra trên toàn lưới (dùng để chọn frontier / vùng phủ gần nhất)
 *   goal >= 0: A* tới goal, heuristic octile (chấp nhận được vì chi phí mỗi bước >= độ dài bước)
 * soft_w: hệ số phạt khi đi gần tường (1 = an toàn, nhỏ hơn = ưu tiên ngắn). */
static bool grid_search(int goal, float soft_w) {
  int sx = cell_ix(pose_x), sy = cell_iy(pose_y);
  if (!in_grid(sx, sy)) return false;
  for (int i = 0; i < GRID_N * GRID_N; i++) { gcost[i] = 1e30f; parent[i] = -1; }
  heap_n = 0;
  int s = IDX(sx, sy);
  int gx = goal >= 0 ? goal % GRID_N : 0, gy = goal >= 0 ? goal / GRID_N : 0;
  gcost[s] = 0.0f;
  heap_push(0.0f, s);

  static const int DX[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
  static const int DY[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
  static const float DC[8] = { 1, 1, 1, 1, 1.41421f, 1.41421f, 1.41421f, 1.41421f };

  while (heap_n > 0) {
    HeapItem it = heap_pop();
    int x = it.i % GRID_N, y = it.i / GRID_N;
    if (goal >= 0) {
      if (it.i == goal) return true;
      int hx = abs(x - gx), hy = abs(y - gy);
      float h = (float)(hx > hy ? hx + 0.41421 * hy : hy + 0.41421 * hx);
      if (it.c - h > gcost[it.i] + 1e-3f) continue;
    } else if (it.c > gcost[it.i]) continue;
    for (int k = 0; k < 8; k++) {
      int nx = x + DX[k], ny = y + DY[k];
      if (!in_grid(nx, ny)) continue;
      int n = IDX(nx, ny);
      if (cls[n] == 2) continue;
      float d = obs_dist[n];
      float extra = 0.0f;
      if (d < lethal_r) {
        /* chỉ cho phép đi trong vùng lethal khi ở gần robot (để thoát khỏi tường):
         * không được đi sâu hơn chỗ robot đang đứng, hoặc phải đi ra xa dần */
        double ex = (nx - sx) * CELL, ey = (ny - sy) * CELL;
        if (ex * ex + ey * ey > ESCAPE_R * ESCAPE_R) continue;
        if (d < obs_dist[s] - 0.01f && d < obs_dist[it.i] - 1e-4f) continue;
        extra = 20.0f + 200.0f * (float)((lethal_r - d) / lethal_r);
      } else if (d < R_LETHAL) {
        extra = 30.0f;                    /* khe hẹp: được đi nhưng rất đắt, chỉ dùng khi không còn cách khác */
      } else if (d < R_SOFT) {
        extra = soft_w * (float)(SOFT_COST * (R_SOFT - d) / (R_SOFT - R_LETHAL));
      }
      if (cls[n] == 0) extra += UNKNOWN_COST;
      float g = gcost[it.i] + DC[k] * (1.0f + extra);
      if (g < gcost[n]) {
        gcost[n] = g;
        parent[n] = it.i;
        float f = g;
        if (goal >= 0) {
          int hx = abs(nx - gx), hy = abs(ny - gy);
          f += (float)(hx > hy ? hx + 0.41421 * hy : hy + 0.41421 * hx);
        }
        heap_push(f, n);
      }
    }
  }
  return goal < 0;
}

static bool run_dijkstra(void) { return grid_search(-1, 1.0f); }

/* đoạn thẳng có cách vật cản >= SMOOTH_CLEAR không (cho phép đoạn đầu ra khỏi vùng sát tường) */
static bool segment_ok(double x0, double y0, double x1, double y1, bool from_robot) {
  double L = hypot(x1 - x0, y1 - y0);
  int n = (int)(L / (CELL * 0.5)) + 1;
  int c0 = in_grid(cell_ix(x0), cell_iy(y0)) ? IDX(cell_ix(x0), cell_iy(y0)) : -1;
  float prev = c0 >= 0 ? obs_dist[c0] : 0.0f;
  for (int k = 1; k <= n; k++) {
    double u = (double)k / n;
    int gx = cell_ix(x0 + u * (x1 - x0)), gy = cell_iy(y0 + u * (y1 - y0));
    if (!in_grid(gx, gy)) return false;
    int i = IDX(gx, gy);
    if (cls[i] == 2) return false;
    if (obs_dist[i] < SMOOTH_CLEAR) {
      /* robot đang sát tường: đoạn đầu chỉ được đi RA xa tường, không được men theo tường */
      if (!from_robot || u * L > ESCAPE_R || obs_dist[i] < prev - 1e-4f) return false;
    }
    prev = obs_dist[i];
  }
  return true;
}

/* Lấy đường từ parent[], rồi "kéo căng": bỏ các bậc thang của lưới, nối thẳng các điểm
 * nhìn thấy nhau mà vẫn cách tường >= SMOOTH_CLEAR -> gần với đường ngắn nhất thực. */
static bool path_smoothed = false;   /* đường hiện tại đã kéo căng (đường về tối ưu) */
static bool build_path_ex(int goal, bool smooth);
static bool build_path(int goal) { return build_path_ex(goal, false); }

static bool build_path_ex(int goal, bool smooth) {
  static int tmp[GRID_N * GRID_N];
  static double rx[GRID_N * 4], ry[GRID_N * 4];
  int n = 0;
  for (int c = goal; c >= 0 && n < GRID_N * GRID_N; c = parent[c]) tmp[n++] = c;
  if (n == 0) return false;
  /* đường thô từ robot -> goal, lấy thưa cho gọn */
  int stride = n / (GRID_N * 4) + 1, m = 0;
  for (int k = n - 1; k >= 0; k -= stride) { rx[m] = cell_wx(tmp[k] % GRID_N); ry[m] = cell_wy(tmp[k] / GRID_N); m++; }
  rx[0] = pose_x; ry[0] = pose_y;
  rx[m - 1] = cell_wx(goal % GRID_N); ry[m - 1] = cell_wy(goal / GRID_N);

  /* kéo căng (chỉ cho đường tối ưu; lúc khám phá giữ đường đi giữa lối cho an toàn) */
  static double kx[GRID_N * 4], ky[GRID_N * 4];
  int kn = 0, i = 0;
  path_smoothed = smooth;
  if (!smooth) {
    for (int k = 0; k < m; k++) { kx[k] = rx[k]; ky[k] = ry[k]; }
    kn = m;
    i = m - 1;
  } else { kx[kn] = rx[0]; ky[kn] = ry[0]; kn++; }
  while (i < m - 1) {
    int j = i + 160 < m - 1 ? i + 160 : m - 1;      /* nhìn xa tối đa ~4 m */
    while (j > i + 1 && !segment_ok(rx[i], ry[i], rx[j], ry[j], i == 0)) j--;
    kx[kn] = rx[j]; ky[kn] = ry[j]; kn++;
    i = j;
  }
  /* rải điểm dày (mỗi ô) cho bộ bám đường */
  path_n = 0;
  for (int k = 0; k + 1 < kn && path_n < MAX_PATH - 1; k++) {
    double L = hypot(kx[k + 1] - kx[k], ky[k + 1] - ky[k]);
    int steps = (int)(L / CELL) + 1;
    for (int q = 0; q < steps && path_n < MAX_PATH - 1; q++) {
      double u = (double)q / steps;
      path_x[path_n] = kx[k] + u * (kx[k + 1] - kx[k]);
      path_y[path_n] = ky[k] + u * (ky[k + 1] - ky[k]);
      path_n++;
    }
  }
  path_x[path_n] = kx[kn - 1]; path_y[path_n] = ky[kn - 1]; path_n++;
  path_idx = 0;
  return true;
}

static double path_length(void) {
  double s = 0.0;
  for (int k = 1; k < path_n; k++) s += hypot(path_x[k] - path_x[k - 1], path_y[k] - path_y[k - 1]);
  return s;
}

static void set_new_goal(int g) {
  if (g != goal_cell) {
    goal_cell = g;
    recover_count = 0;
    goal_set_time = now();
    goal_timeout = 25.0 + 4.0 * path_length() / V_MAX;
  }
}

/* Lập kế hoạch tới frontier. Trả về false nếu không còn frontier nào đi được. */
static bool plan_explore(void) {
  compute_obstacle_distance();
  label_frontiers();
  if (!run_dijkstra()) return false;

  /* giữ goal cũ nếu vẫn hợp lệ (tránh nhảy goal liên tục) */
  if (goal_cell >= 0 && goal_kind == 0 && goal_ok(goal_cell) && gcost[goal_cell] < 1e29f) {
    build_path(goal_cell);
    return true;
  }

  int best = -1;
  double best_c = 1e30;
  for (int i = 0; i < GRID_N * GRID_N; i++) {
    if (gcost[i] >= 1e29f || gcost[i] * CELL >= best_c) continue;
    if (!goal_ok(i)) continue;
    /* chi phí = độ dài đường (có phạt gần tường) + phạt nếu phải quay đầu */
    double ang = fabs(norm_ang(atan2(cell_wy(i / GRID_N) - pose_y, cell_wx(i % GRID_N) - pose_x) - pose_th));
    double c = gcost[i] * CELL + HEADING_BIAS * ang;
    if (obs_dist[i] < GOAL_CLEARANCE) c += 1.0;            /* goal sát tường: chỉ chọn khi không còn chỗ rộng hơn */
    if (c < best_c) { best_c = c; best = i; }
  }
  if (best < 0) { if (goal_kind == 0) { goal_cell = -1; path_n = 0; } return false; }
  build_path(best);
  set_new_goal(best);
  goal_kind = 0;
  printf("[%7.1fs] goal moi (%.2f, %.2f), duong dai %.2f m\n", now(),
         cell_wx(best % GRID_N), cell_wy(best / GRID_N), path_length());
  return true;
}

/* ô trống, đủ xa tường, thân robot chưa đi qua, tới được */
static inline bool cover_cell(int i) {
  return cls[i] == 1 && !covered[i] && obs_dist[i] >= lethal_r + 0.015 && gcost[i] < 1e29f;
}

static int cv_label[GRID_N * GRID_N];

/* pha phủ kín: tìm các vùng chưa đi qua đủ lớn, tới vùng gần nhất */
static bool plan_cover(void) {
  static int stack[GRID_N * GRID_N];
  static int cv_size[GRID_N * GRID_N];
  if (map_done_t < 0) {
    map_done_t = now();
    printf("[%7.1fs] Ban do da day du (het frontier). Bat dau di phu kin.\n", map_done_t);
    save_map();
  }
  /* gán nhãn vùng liên thông (4 hướng) */
  int nlab = 0;
  for (int i = 0; i < GRID_N * GRID_N; i++) cv_label[i] = cover_cell(i) ? -2 : -1;
  for (int i = 0; i < GRID_N * GRID_N; i++) {
    if (cv_label[i] != -2) continue;
    int sp = 0, size = 0;
    stack[sp++] = i;
    cv_label[i] = nlab;
    while (sp > 0) {
      int c = stack[--sp];
      size++;
      int x = c % GRID_N, y = c / GRID_N;
      const int nb[4][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 } };
      for (int k = 0; k < 4; k++) {
        int nx = x + nb[k][0], ny = y + nb[k][1];
        if (!in_grid(nx, ny)) continue;
        int n = IDX(nx, ny);
        if (cv_label[n] == -2) { cv_label[n] = nlab; stack[sp++] = n; }
      }
    }
    cv_size[nlab++] = size;
  }
  const int min_cells = (int)(COVER_MIN_AREA / (CELL * CELL));

  /* đã chọn goal thì phải tới nơi (goal chưa được đi qua, vẫn tới được) */
  if (goal_cell >= 0 && goal_kind == 1 && cv_label[goal_cell] >= 0 &&
      !is_blacklisted(cell_wx(goal_cell % GRID_N), cell_wy(goal_cell / GRID_N))) {
    build_path(goal_cell);
    return true;
  }
  int best = -1;
  double best_c = 1e30;
  for (int i = 0; i < GRID_N * GRID_N; i++) {
    if (cv_label[i] < 0 || cv_size[cv_label[i]] < min_cells) continue;
    if (gcost[i] * CELL >= best_c) continue;
    double gx = cell_wx(i % GRID_N), gy = cell_wy(i / GRID_N);
    if (is_blacklisted(gx, gy)) continue;
    double ang = fabs(norm_ang(atan2(gy - pose_y, gx - pose_x) - pose_th));
    double c = gcost[i] * CELL + HEADING_BIAS * ang;
    if (c < best_c) { best_c = c; best = i; }
  }
  if (best < 0) { goal_cell = -1; path_n = 0; return false; }
  /* đi sâu vào vùng thay vì dừng ở mép: chọn ô xa mép nhất trong bán kính COVER_R quanh điểm gần nhất */
  {
    int bx = best % GRID_N, by = best / GRID_N, rc = (int)(COVER_R / CELL), lab = cv_label[best];
    double far = -1;
    int deep = best;
    for (int dy = -rc; dy <= rc; dy++)
      for (int dx = -rc; dx <= rc; dx++) {
        int gx = bx + dx, gy = by + dy;
        if (!in_grid(gx, gy)) continue;
        int i = IDX(gx, gy);
        if (cv_label[i] != lab || dx * dx + dy * dy > rc * rc) continue;
        if (is_blacklisted(cell_wx(gx), cell_wy(gy))) continue;
        double d = hypot(cell_wx(gx) - pose_x, cell_wy(gy) - pose_y);
        if (d > far) { far = d; deep = i; }
      }
    best = deep;
  }
  build_path(best);
  set_new_goal(best);
  goal_kind = 1;
  printf("[%7.1fs] phu kin -> (%.2f, %.2f), vung %.2f m2, duong dai %.2f m\n", now(),
         cell_wx(best % GRID_N), cell_wy(best / GRID_N), cv_size[cv_label[best]] * CELL * CELL, path_length());
  return true;
}

/* ưu tiên frontier; hết frontier thì (nếu bật) đi phủ kín */
static bool plan_next_r(void) {
  if (plan_explore()) return true;
  return COVERAGE_MODE && plan_cover();
}

/* thử với khoảng cách an toàn bình thường; không có đường thì thử lách khe hẹp */
static bool plan_next(void) {
  lethal_r = R_LETHAL;
  if (plan_next_r()) return true;
  lethal_r = R_TIGHT;
  if (plan_next_r()) { printf("[%7.1fs] Chi con duong qua khe hep -> di cham\n", now()); return true; }
  lethal_r = R_LETHAL;
  return false;
}

static bool plan_home_r(void);
/* Đường về (HOME_X, HOME_Y): A* trên bản đồ đã dựng + kéo căng; không có đường thì thử khe hẹp. */
static bool plan_home(void) {
  lethal_r = R_LETHAL;
  if (plan_home_r()) return true;
  lethal_r = R_TIGHT;
  if (plan_home_r()) { printf("[%7.1fs] Duong ve phai qua khe hep -> di cham\n", now()); return true; }
  lethal_r = R_LETHAL;
  return false;
}

static bool plan_home_r(void) {
  compute_obstacle_distance();
  int hx = cell_ix(home_x), hy = cell_iy(home_y);
  if (!in_grid(hx, hy)) return false;
  /* nếu điểm đích nằm sát vật cản: lấy ô trống gần nó nhất (trong 0.6 m) */
  int goal = -1;
  double bd = 0.6;
  int rr = (int)(bd / CELL) + 1;
  for (int dy = -rr; dy <= rr; dy++)
    for (int dx = -rr; dx <= rr; dx++) {
      int gx = hx + dx, gy = hy + dy;
      if (!in_grid(gx, gy)) continue;
      int i = IDX(gx, gy);
      if (cls[i] != 1 || obs_dist[i] < lethal_r + 0.015) continue;
      double d = hypot(dx, dy) * CELL;
      if (d < bd) { bd = d; goal = i; }
    }
  if (goal < 0) return false;
  if (!grid_search(goal, HOME_SOFT_W)) return false;
  if (!build_path_ex(goal, true)) return false;
  /* đoạn cuối: đi thẳng vào đúng (HOME_X, HOME_Y) nếu ở đó đủ chỗ cho thân robot */
  int h = IDX(hx, hy);
  if (goal == h) {
    path_x[path_n - 1] = home_x; path_y[path_n - 1] = home_y;
  } else if (cls[h] != 2 && obs_dist[h] >= BODY_R + 0.01 && path_n < MAX_PATH - 1) {
    double gx = path_x[path_n - 1], gy = path_y[path_n - 1];
    int steps = (int)(hypot(home_x - gx, home_y - gy) / CELL) + 1;
    for (int q = 1; q <= steps && path_n < MAX_PATH; q++) {
      path_x[path_n] = gx + (home_x - gx) * q / steps;
      path_y[path_n] = gy + (home_y - gy) * q / steps;
      path_n++;
    }
  }
  return true;
}

/* đường phía trước (~1.5 m) có bị vật cản mới chắn không */
static bool path_blocked(void) {
  int rc = (int)((lethal_r - 0.02) / CELL);
  int lim = path_idx + 60 < path_n ? path_idx + 60 : path_n;
  for (int k = path_idx + 2; k < lim; k++) {
    if (hypot(path_x[k] - pose_x, path_y[k] - pose_y) < ESCAPE_R) continue;   /* đoạn sát robot do check_stuck lo */
    int cx = cell_ix(path_x[k]), cy = cell_iy(path_y[k]);
    for (int dy = -rc; dy <= rc; dy++)
      for (int dx = -rc; dx <= rc; dx++) {
        int gx = cx + dx, gy = cy + dy;
        if (dx * dx + dy * dy > rc * rc || !in_grid(gx, gy)) continue;
        if (logodds[IDX(gx, gy)] > L_OCC_TH) return true;
      }
  }
  return false;
}

static void start_home(void) {
  if (RETURN_HOME && plan_home()) {
    home_plan_len = path_length();
    home_line_len = hypot(home_x - pose_x, home_y - pose_y);
    home_travel0 = travel;
    printf("[%7.1fs] Ve (%.2f, %.2f): duong toi uu %.2f m (chim bay %.2f m)\n", now(), home_x, home_y,
           home_plan_len, home_line_len);
    recover_count = 0;
    next_plan = now() + REPLAN_PERIOD;
    goal_tol = HOME_TOL;
    set_state(S_HOME);
  } else if (RETURN_HOME && ++home_fail <= 3) {
    /* có thể robot đang kẹt sát vật cản nên chưa tìm được đường: thoát ra rồi thử lại */
    printf("[%7.1fs] Chua tim duoc duong ve, thoat ra roi thu lai (%d/3)\n", now(), home_fail);
    resume_state = S_SPIN;
    spin_acc = 0.0; spin_prev_th = pose_th;
    recover_heading = best_open_heading();
    set_state(S_R_BACK);
  } else {
    if (RETURN_HOME) printf("[%7.1fs] Khong tim duoc duong ve (%.2f, %.2f)\n", now(), home_x, home_y);
    set_state(S_DONE);
  }
}

/* ---------- điều khiển ---------- */
static void drive(double v, double w) {
  last_w_cmd = w;
  double wl = (v - w * AXLE / 2.0) / R_WHEEL;
  double wr = (v + w * AXLE / 2.0) / R_WHEEL;
  double m = fmax(fabs(wl), fabs(wr));
  if (m > MAX_WHEEL) { wl *= MAX_WHEEL / m; wr *= MAX_WHEEL / m; }
  wb_motor_set_velocity(left_motor, wl);
  wb_motor_set_velocity(right_motor, wr);

  stuck_cmdv_acc += v;
  stuck_cmdv_n++;
}

/* đoạn thẳng có giữ đủ khoảng cách R_LETHAL với vật cản không (dùng obs_dist của lần plan gần nhất) */
static bool segment_clear(double x0, double y0, double x1, double y1) {
  double L = hypot(x1 - x0, y1 - y0);
  int n = (int)(L / (CELL * 0.5)) + 1;
  int c0x = cell_ix(x0), c0y = cell_iy(y0);
  float d0 = in_grid(c0x, c0y) ? obs_dist[IDX(c0x, c0y)] : 0.0f;   /* robot đang cách vật cản bao xa */
  for (int k = 1; k <= n; k++) {
    double u = (double)k / n;
    int gx = cell_ix(x0 + u * (x1 - x0)), gy = cell_iy(y0 + u * (y1 - y0));
    if (!in_grid(gx, gy)) return false;
    int i = IDX(gx, gy);
    if (classify(logodds[i]) == 2 || obs_dist[i] < ((path_smoothed && lethal_r >= R_LETHAL) ? SMOOTH_CLEAR - 0.02 : lethal_r + 0.015)) {
      /* chỉ cho phép khi robot đang sát tường và đoạn này KHÔNG đưa robot lại gần vật cản hơn */
      if (classify(logodds[i]) == 2 || u * L > ESCAPE_R || obs_dist[i] < d0 - 0.01f) return false;
    }
  }
  return true;
}

/* pure pursuit; trả về true khi tới cuối đường */
static bool follow_path(double *v, double *w) {
  *v = 0.0; *w = 0.0;
  if (path_n == 0) return true;

  /* điểm gần nhất (chỉ tiến về phía trước) */
  double bd = 1e9;
  int lim = path_idx + 60 < path_n ? path_idx + 60 : path_n;
  for (int k = path_idx; k < lim; k++) {
    double d = hypot(path_x[k] - pose_x, path_y[k] - pose_y);
    if (d < bd) { bd = d; path_idx = k; }
  }
  double gd = hypot(path_x[path_n - 1] - pose_x, path_y[path_n - 1] - pose_y);
  if (gd < goal_tol) return true;

  int t = path_n - 1;
  for (int k = path_idx; k < path_n; k++)
    if (hypot(path_x[k] - pose_x, path_y[k] - pose_y) >= LOOKAHEAD) { t = k; break; }
  /* không cắt góc: lùi điểm đích tạm cho tới khi đoạn thẳng robot -> điểm đó không sượt vật cản */
  while (t > path_idx + 3 && !segment_clear(pose_x, pose_y, path_x[t], path_y[t])) t--;
  if (t > path_n - 1) t = path_n - 1;

  double err = norm_ang(atan2(path_y[t] - pose_y, path_x[t] - pose_x) - pose_th);

  if (fabs(err) > TURN_IN_PLACE) {
    *v = 0.0;
    *w = err > 0 ? W_TURN : -W_TURN;
    return false;
  }
  *v = (lethal_r < R_LETHAL ? 0.5 * V_MAX : V_MAX) * cos(err);
  *w = clampd(K_W * err, -W_MAX, W_MAX);

  /* giảm tốc theo khoảng trống phía trước */
  double k = clampd((front_clear - FRONT_STOP) / (FRONT_SLOW - FRONT_STOP), 0.0, 1.0);
  *v *= 0.25 + 0.75 * k;
  if (gd < 0.5) *v = fmin(*v, 0.10);
  if (goal_tol < GOAL_REACHED) *v = fmin(*v, fmax(0.025, 0.5 * gd));   /* về đích: chậm dần cho chính xác */
  static bool blocked = false;
  if (front_clear < FRONT_STOP) blocked = true;
  else if (front_clear > FRONT_STOP + 0.03) blocked = false;
  if (blocked) {
    /* phía trước bị chặn: hướng tới đích có thoáng không? */
    *v = 0.0;
    if (dir_gap(err) > FRONT_STOP + 0.03) {
      *w = err >= 0 ? 0.8 : -0.8;            /* thoáng: xoay tại chỗ về phía đích rồi đi */
      if (fabs(err) < 0.05) *w = -0.8 * front_block_side;
    } else {
      *w = 0.0;                              /* cả hướng đích cũng chặn: lùi thẳng ra rồi tìm đường lại */
      if (back_clear > 0.04) *v = -0.05;
      force_replan = true;
    }
  }
  return false;
}

static void reset_stuck(void) {
  stuck_ref_x = idle_ref_x = pose_x;
  stuck_ref_y = idle_ref_y = pose_y;
  stuck_ref_t = idle_ref_t = now();
  stuck_cmdv_acc = 0.0;
  stuck_cmdv_n = 0;
}

static void start_recovery(const char *why) {
  printf("[%7.1fs] KET (%s) tai (%.2f, %.2f) -> thoat\n", now(), why, pose_x, pose_y);
  recover_count++;
  resume_state = (state == S_HOME) ? S_HOME : S_EXPLORE;
  if (resume_state == S_HOME && recover_count > 5) {
    printf("[%7.1fs] Khong ve duoc (%.2f, %.2f) sau 5 lan thoat ket, dung lai.\n", now(), home_x, home_y);
    set_state(S_DONE);
    return;
  }
  if (resume_state == S_EXPLORE && goal_cell >= 0 && recover_count > MAX_RECOVER_PER_GOAL) {
    blacklist_add(cell_wx(goal_cell % GRID_N), cell_wy(goal_cell / GRID_N));
    goal_cell = -1;
  }
  path_n = 0;
  set_state(S_R_BACK);
}

/* kiểm tra kẹt; trả về true nếu đã chuyển sang recovery */
static bool check_stuck(void) {
  double t = now();
  if (front_near < FRONT_PANIC) { start_recovery("qua sat vat can"); return true; }

  if (t - stuck_ref_t >= STUCK_WINDOW) {
    double moved = hypot(pose_x - stuck_ref_x, pose_y - stuck_ref_y);
    double avg_v = stuck_cmdv_n ? stuck_cmdv_acc / stuck_cmdv_n : 0.0;
    stuck_ref_x = pose_x; stuck_ref_y = pose_y; stuck_ref_t = t;
    stuck_cmdv_acc = 0.0; stuck_cmdv_n = 0;
    if (avg_v > 0.04 && moved < STUCK_DIST) { start_recovery("co lenh tien nhung khong di"); return true; }
  }
  if (t - idle_ref_t >= IDLE_WINDOW) {
    double moved = hypot(pose_x - idle_ref_x, pose_y - idle_ref_y);
    idle_ref_x = pose_x; idle_ref_y = pose_y; idle_ref_t = t;
    if (moved < IDLE_DIST) { start_recovery("quan tai cho"); return true; }
  }
  if (state == S_EXPLORE && goal_cell >= 0 && t - goal_set_time > goal_timeout) {
    printf("[%7.1fs] qua thoi gian toi goal\n", t);
    blacklist_add(cell_wx(goal_cell % GRID_N), cell_wy(goal_cell / GRID_N));
    goal_cell = -1;
    force_replan = true;
  }
  return false;
}

/* ---------- display ---------- */
static int dv_x0, dv_y0;      /* góc dưới-trái (ô) của vùng đang hiển thị */
static double dv_s;           /* pixel / ô */

static void put_px(int x, int y, unsigned char r, unsigned char g, unsigned char b) {
  if (x < 0 || y < 0 || x >= disp_w || y >= disp_h) return;
  unsigned char *p = disp_buf + 3 * (y * disp_w + x);
  p[0] = r; p[1] = g; p[2] = b;
}

static void world_to_disp(double wx, double wy, int *px, int *py) {
  double gx = (wx - map_origin_x) / CELL + GRID_N / 2 - dv_x0;
  double gy = (wy - map_origin_y) / CELL + GRID_N / 2 - dv_y0;
  *px = (int)(gx * dv_s);
  *py = disp_h - 1 - (int)(gy * dv_s);
}

static void draw_display(void) {
  if (!display_dev || !disp_buf) return;
  int x0, y0, x1, y1;
  known_bbox(&x0, &y0, &x1, &y1, 6);
  int span = (x1 - x0 > y1 - y0 ? x1 - x0 : y1 - y0) + 1;
  dv_s = (double)(disp_w < disp_h ? disp_w : disp_h) / span;
  dv_x0 = (x0 + x1) / 2 - span / 2;
  dv_y0 = (y0 + y1) / 2 - span / 2;

  for (int py = 0; py < disp_h; py++)
    for (int px = 0; px < disp_w; px++) {
      int gx = dv_x0 + (int)(px / dv_s), gy = dv_y0 + (int)((disp_h - 1 - py) / dv_s);
      unsigned char r = 60, g = 60, b = 60;
      if (in_grid(gx, gy)) {
        int i = IDX(gx, gy);
        unsigned char k = classify(logodds[i]);
        if (k == 2) r = g = b = 0;
        else if (visits[i]) { r = 120; g = 220; b = 120; }       /* quỹ đạo: xanh lá */
        else if (k == 1) r = g = b = 245;
        else r = g = b = 128;
      }
      put_px(px, py, r, g, b);
    }
  for (int k = 0; k < path_n; k++) {
    int px, py;
    world_to_disp(path_x[k], path_y[k], &px, &py);
    put_px(px, py, 0, 120, 255);
  }
  if (goal_cell >= 0) {
    int px, py;
    world_to_disp(cell_wx(goal_cell % GRID_N), cell_wy(goal_cell / GRID_N), &px, &py);
    for (int d = -3; d <= 3; d++) { put_px(px + d, py, 230, 0, 230); put_px(px, py + d, 230, 0, 230); }
  }
  int rx, ry;
  world_to_disp(pose_x, pose_y, &rx, &ry);
  int rr = (int)(ROBOT_R / CELL * dv_s);
  for (int dy = -rr; dy <= rr; dy++)
    for (int dx = -rr; dx <= rr; dx++)
      if (dx * dx + dy * dy <= rr * rr) put_px(rx + dx, ry + dy, 255, 60, 60);
  for (int k = 0; k <= 2 * rr; k++) put_px(rx + (int)(k * cos(pose_th)), ry - (int)(k * sin(pose_th)), 120, 0, 0);

  WbImageRef img = wb_display_image_new(display_dev, disp_w, disp_h, disp_buf, WB_IMAGE_RGB);
  wb_display_image_paste(display_dev, img, 0, 0, false);
  wb_display_image_delete(display_dev, img);
}

/* ---------- thống kê ---------- */
static void track_stats(void) {
  /* đánh dấu vùng thân robot đã quét qua */
  {
    int cx = cell_ix(pose_x), cy = cell_iy(pose_y), rc = (int)(COVER_R / CELL) + 1;
    for (int dy = -rc; dy <= rc; dy++)
      for (int dx = -rc; dx <= rc; dx++) {
        int gx = cx + dx, gy = cy + dy;
        if (in_grid(gx, gy) && hypot(cell_wx(gx) - pose_x, cell_wy(gy) - pose_y) < COVER_R) covered[IDX(gx, gy)] = 1;
      }
  }
  travel += hypot(pose_x - last_tx, pose_y - last_ty);
  last_tx = pose_x; last_ty = pose_y;
  int gx = cell_ix(pose_x), gy = cell_iy(pose_y);
  if (!in_grid(gx, gy)) return;
  int c = IDX(gx, gy);
  if (c != last_cell && visits[c] < 255) visits[c]++;
  last_cell = c;
}

static void print_summary(void) {
  int known = 0, free_c = 0, visited = 0, revisit = 0;
  for (int i = 0; i < GRID_N * GRID_N; i++) {
    unsigned char k = classify(logodds[i]);
    if (k) known++;
    if (k == 1) free_c++;
    if (visits[i]) { visited++; if (visits[i] > 2) revisit++; }
  }
  printf("===== TONG KET =====\n");
  if (map_done_t >= 0)     printf("Thoi gian lap ban do: %.1f s\n", map_done_t);
  if (explore_done_t >= 0) printf("Thoi gian kham pha : %.1f s\n", explore_done_t);
  printf("Quang duong        : %.2f m\n", travel);
  printf("Dien tich da biet  : %.2f m2 (trong %.2f m2)\n", known * CELL * CELL, free_c * CELL * CELL);
  printf("O robot da di qua  : %d, trong do %d o (%.1f%%) di qua > 2 lan\n",
         visited, revisit, visited ? 100.0 * revisit / visited : 0.0);
  if (home_plan_len >= 0) {
    printf("--- Duong ve (%.2f, %.2f) bang A* + keo cang ---\n", HOME_X, HOME_Y);
    printf("Khoang cach chim bay   : %.2f m\n", home_line_len);
    printf("Duong toi uu luc dau   : %.2f m\n", home_plan_len);
    if (home_done_t >= 0) {
      printf("Quang duong thuc chay  : %.2f m (lap lai duong %d lan do gap vat can moi)\n",
             travel - home_travel0, home_replans);
      printf("Thoi gian ve           : %.1f s\n", home_done_t - explore_done_t);
    }
  }
}

/* ---------- khởi tạo ---------- */
static void step_or_exit(void);

static void cleanup_and_exit(int code) {
  save_map();
  print_summary();
  if (pose_log) fclose(pose_log);
  if (scan_log) fclose(scan_log);
  printf("Da luu %s\n", MAP_FILE);
  free(disp_buf);
  free(heap);
  wb_robot_cleanup();
  exit(code);
}

static void step_or_exit(void) {
  if (wb_robot_step(time_step) == -1) cleanup_and_exit(EXIT_SUCCESS);
}

static void print_lidar_check(void) {
  if (!ranges) return;
  const char *names[4] = { "truoc", "trai", "sau", "phai" };
  const double targets[4] = { 0.0, M_PI / 2, M_PI, -M_PI / 2 };
  printf("Kiem tra LiDAR (dat robot gan tuong de doi chieu):\n");
  for (int k = 0; k < 4; k++) {
    int bi = 0; double bd = 1e9;
    for (int i = 0; i < lid_res; i++) {
      double d = fabs(norm_ang(beam_angle(i) - targets[k]));
      if (d < bd) { bd = d; bi = i; }
    }
    printf("  %-5s: %.2f m (tia %d)\n", names[k], ranges[bi], bi);
  }
}

/* đọc WorldInfo.coordinateSystem; không có field này (hoặc không đọc được) thì mặc định ENU */
static bool world_is_enu(void) {
  WbNodeRef root = wb_supervisor_node_get_root();
  if (!root) return true;
  WbFieldRef children = wb_supervisor_node_get_field(root, "children");
  if (!children) return true;
  int n = wb_supervisor_field_get_count(children);
  for (int i = 0; i < n; i++) {
    WbNodeRef node = wb_supervisor_field_get_mf_node(children, i);
    if (!node) continue;
    const char *type = wb_supervisor_node_get_type_name(node);
    if (!type || strcmp(type, "WorldInfo") != 0) continue;
    WbFieldRef cs = wb_supervisor_node_get_field(node, "coordinateSystem");
    if (!cs) return true;
    const char *v = wb_supervisor_field_get_sf_string(cs);
    return !(v && strcmp(v, "NUE") == 0);
  }
  return true;
}

/* so 2 lần quét lệch nhau dth (rad): sai số trung bình nếu chiều quét là sign */
static double scan_match_err(const float *A, const float *B, double dth, double sign) {
  int shift = (int)lround(sign * dth / (lid_fov / lid_res));
  double sum = 0.0;
  int n = 0;
  for (int i = 0; i < lid_res; i++) {
    int j = i + shift;
    if (j < 0 || j >= lid_res) {
      if (lid_fov < 2.0 * M_PI - 0.01) continue;
      j = ((j % lid_res) + lid_res) % lid_res;
    }
    float a = A[i], b = B[j];
    if (!beam_valid(a) || !beam_valid(b)) continue;
    sum += fabs(a - b);
    n++;
  }
  return n > lid_res / 10 ? sum / n : 1e9;
}

/* gọi mỗi bước trong lúc tự kiểm tra; trả về true khi xong */
static bool run_calibration(void) {
  double t = now();
  if (!calib_scan) {
    calib_scan = (float *)malloc(sizeof(float) * lid_res);
    memcpy(calib_scan, ranges, sizeof(float) * lid_res);
    calib_odo_th0 = calib_odo_prev = odo_th;
    calib_gt_th0 = pose_th;
    calib_odo_acc = 0.0;
    return false;
  }
  calib_odo_acc += norm_ang(odo_th - calib_odo_prev);
  calib_odo_prev = odo_th;
  if (fabs(calib_odo_acc) < CALIB_ANGLE && t - state_start < 6.0) return false;

  double d_odo = calib_odo_acc;
  if (fabs(d_odo) < 0.2) {
    printf("Tu kiem tra: robot khong quay duoc, giu cau hinh mac dinh.\n");
    return true;
  }
  /* 1) ground truth có đổi theo bánh xe không */
  if (use_gt) {
    double d_gt = norm_ang(pose_th - calib_gt_th0);
    if (d_gt * d_odo <= 0 || fabs(d_gt) < 0.3 * fabs(d_odo)) {
      printf("CANH BAO: ground truth khong doi khi robot quay (odo %.2f rad, gt %.2f rad) -> chuyen sang odometry\n",
             d_odo, d_gt);
      use_gt = false;
      pose_x = odo_x; pose_y = odo_y; pose_th = odo_th;
    } else {
      printf("Tu kiem tra: ground truth OK (odo %.2f rad, gt %.2f rad)\n", d_odo, d_gt);
    }
  }
  /* 2) chiều quét LiDAR */
  double dth = use_gt ? norm_ang(pose_th - calib_gt_th0) : d_odo;
  double e_pos = scan_match_err(calib_scan, ranges, dth, 1.0);
  double e_neg = scan_match_err(calib_scan, ranges, dth, -1.0);
  double want = lidar_sign;
  if (e_pos < 0.7 * e_neg) want = 1.0;
  else if (e_neg < 0.7 * e_pos) want = -1.0;
  printf("Tu kiem tra LiDAR: sai so dau(+)=%.3f m, dau(-)=%.3f m -> LIDAR_SIGN = %+.0f%s\n",
         e_pos, e_neg, want, want != lidar_sign ? " (DA DAO)" : "");
  lidar_sign = want;
  free(calib_scan);
  calib_scan = NULL;
  return true;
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

  if (!left_motor || !right_motor || !left_enc || !right_enc || !lidar) {
    printf("LOI: thieu thiet bi. Danh sach:\n");
    for (int i = 0; i < wb_robot_get_number_of_devices(); i++)
      printf("  - %s\n", wb_device_get_name(wb_robot_get_device_by_index(i)));
    wb_robot_cleanup();
    exit(EXIT_FAILURE);
  }

  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);
  wb_position_sensor_enable(left_enc, time_step);
  wb_position_sensor_enable(right_enc, time_step);
  wb_lidar_enable(lidar, time_step);

  lid_res = wb_lidar_get_horizontal_resolution(lidar);
  lid_fov = wb_lidar_get_fov(lidar);
  lid_max = wb_lidar_get_max_range(lidar);
  printf("LiDAR: %d tia, fov %.2f rad, max %.2f m\n", lid_res, lid_fov, lid_max);

  if (USE_GROUND_TRUTH) {
    self_node = wb_supervisor_node_get_self();
    if (self_node) use_gt = true;
    else printf("Canh bao: Robot chua bat supervisor TRUE -> dung odometry.\n");
  }

  if (display_dev) {
    disp_w = wb_display_get_width(display_dev);
    disp_h = wb_display_get_height(display_dev);
    if (disp_w > 0 && disp_h > 0) disp_buf = (unsigned char *)calloc((size_t)disp_w * disp_h * 3, 1);
  }

  step_or_exit();
  if (use_gt) {
    gt_enu = world_is_enu();
    printf("Dung ground truth, he toa do %s (doc tu WorldInfo)\n", gt_enu ? "ENU (Z-up)" : "NUE (Y-up)");
  }
  prev_l = wb_position_sensor_get_value(left_enc);
  prev_r = wb_position_sensor_get_value(right_enc);

  double gx = 0, gy = 0, gth = 0;
  if (use_gt && read_ground_truth(&gx, &gy, &gth)) { odo_x = gx; odo_y = gy; odo_th = gth; }
  pose_x = odo_x; pose_y = odo_y; pose_th = odo_th;
  map_origin_x = pose_x;
  map_origin_y = pose_y;
  home_x = HOME_X;
  home_y = HOME_Y;
  printf("Diem ve sau khi kham pha: (%.2f, %.2f)%s\n", home_x, home_y,
         use_gt ? "" : " theo odometry (= diem xuat phat vi khong co ground truth)");

  for (int i = 0; i < GRID_N * GRID_N; i++) logodds[i] = 0.0f;
  last_tx = pose_x; last_ty = pose_y;

  /* log cho SLAM offline (giữ định dạng của code cũ) */
  pose_log = fopen("pose.csv", "w");
  scan_log = fopen("scan.csv", "w");
  if (pose_log) fprintf(pose_log, "t,odo_x,odo_y,odo_th,gt_x,gt_y,gt_th\n");
  if (scan_log) {
    fprintf(scan_log, "t");
    for (int i = 0; i < lid_res; i++) fprintf(scan_log, ",range_%d", i);
    fprintf(scan_log, "\n");
  }

  analyze_lidar();
}

/* =================================================================== */

int main(void) {
  wb_robot_init();
  init_devices();

  set_state(S_SPIN);
  spin_acc = 0.0;
  spin_prev_th = pose_th;
  reset_stuck();

  for (;;) {
    step_or_exit();
    double t = now();

    update_pose();
    analyze_lidar();
    if (!calib_done && ranges) {
      /* chưa vẽ bản đồ khi chưa chắc chiều LiDAR / ground truth */
      if (run_calibration()) {
        calib_done = true;
        for (int i = 0; i < GRID_N * GRID_N; i++) logodds[i] = 0.0f;
        spin_acc = 0.0; spin_prev_th = pose_th;
        state_start = now();
        print_lidar_check();
      }
      drive(0.0, 1.0);
      continue;
    }
    update_map();
    track_stats();

    double v = 0.0, w = 0.0;

    switch (state) {
    case S_SPIN: {
      spin_acc += fabs(norm_ang(pose_th - spin_prev_th));
      spin_prev_th = pose_th;
      w = 1.0;
      if (spin_acc > 2.0 * M_PI || t - state_start > 10.0) {
        force_replan = true;
        if (!plan_next()) {
          printf("[%7.1fs] Khong con frontier%s. Kham pha xong!\n", t, COVERAGE_MODE ? " va vung chua di qua" : "");
          explore_done_t = t;
          print_summary();
          save_map();
          start_home();
        } else {
          set_state(S_EXPLORE);
        }
        reset_stuck();
      }
      break;
    }

    case S_EXPLORE: {
      if (check_stuck()) break;

      {
        static double last_block = -10.0;
        if (path_n > 0 && t - last_block > 0.3 && path_blocked()) {
          last_block = t;
          printf("[%7.1fs] Vat can moi chan duong -> tim duong lai\n", t);
          force_replan = true;
        }
      }
      if (force_replan || t >= next_plan) {
        force_replan = false;
        next_plan = t + REPLAN_PERIOD;
        if (!plan_next()) {
          /* không còn frontier: quay thêm 1 vòng để chắc chắn, SPIN sẽ kết luận */
          set_state(S_SPIN);
          spin_acc = 0.0; spin_prev_th = pose_th;
          break;
        }
      }
      if (follow_path(&v, &w)) {   /* tới goal */
        /* đã đứng tại goal: nếu chỗ đó vẫn còn là frontier thì không bao giờ xoá được -> bỏ */
        if (goal_cell >= 0 && goal_kind == 0) blacklist_add(cell_wx(goal_cell % GRID_N), cell_wy(goal_cell / GRID_N));
        goal_cell = -1;
        force_replan = true;
        v = w = 0.0;
      }
      break;
    }

    case S_R_BACK:
      if (back_clear > 0.04) v = -V_BACK;
      if (t - state_start > BACK_TIME || back_clear <= 0.04) {
        recover_heading = best_open_heading();
        set_state(S_R_TURN);
      }
      break;

    case S_R_TURN: {
      double err = norm_ang(recover_heading - pose_th);
      w = clampd(2.0 * err, -W_TURN, W_TURN);
      if (fabs(w) < 0.4) w = err >= 0 ? 0.4 : -0.4;
      if (fabs(err) < 0.15 || t - state_start > RTURN_TIME) set_state(S_R_FWD);
      break;
    }

    case S_R_FWD:
      if (front_clear > FRONT_STOP + 0.05) v = V_RFWD;
      if (t - state_start > RFWD_TIME || front_clear <= FRONT_STOP + 0.05) {
        force_replan = true;
        next_plan = 0.0;
        reset_stuck();
        set_state(resume_state);
      }
      break;

    case S_HOME: {
      if (check_stuck()) break;
      static double last_block = -10.0;
      bool blocked = path_n > 0 && t - last_block > 0.3 && path_blocked();
      if (blocked) { last_block = t; home_replans++; printf("[%7.1fs] Vat can moi tren duong ve -> tim duong lai\n", t); }
      if (blocked || force_replan || t >= next_plan) {
        force_replan = false;
        next_plan = t + REPLAN_PERIOD;
        if (!plan_home()) { printf("[%7.1fs] Khong con duong ve!\n", t); set_state(S_DONE); break; }
      }
      if (follow_path(&v, &w)) {
        home_done_t = t;
        printf("[%7.1fs] Da ve (%.2f, %.2f), sai lech %.3f m.\n", t, home_x, home_y, hypot(pose_x - home_x, pose_y - home_y));
        set_state(S_ALIGN);
        v = w = 0.0;
      }
      break;
    }

    case S_ALIGN: {
      double err = norm_ang(HOME_TH - pose_th);
      w = clampd(2.0 * err, -W_TURN, W_TURN);
      if (fabs(w) < 0.25) w = err >= 0 ? 0.25 : -0.25;
      if (fabs(err) < 0.03 || t - state_start > 8.0) {
        w = 0.0;
        printf("[%7.1fs] Hoan tat: pose (%.3f, %.3f, %.1f deg)\n", t, pose_x, pose_y, pose_th * 180.0 / M_PI);
        save_map();
        print_summary();
        set_state(S_DONE);
      }
      break;
    }

    case S_DONE:
      v = w = 0.0;
      break;
    }

    drive(v, w);

    if (t >= next_disp) { next_disp = t + 0.5; draw_display(); }
    if (t >= next_save) { next_save = t + 30.0; save_map(); }
    /* log pose mỗi bước, scan mỗi 5 bước */
    static int k_log = 0;
    if (pose_log) {
      double gx = pose_x, gy = pose_y, gth = pose_th;
      if (use_gt) read_ground_truth(&gx, &gy, &gth);
      fprintf(pose_log, "%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n", t, odo_x, odo_y, odo_th, gx, gy, gth);
    }
    if (scan_log && ranges && k_log % 5 == 0) {
      fprintf(scan_log, "%.3f", t);
      for (int i = 0; i < lid_res; i++) fprintf(scan_log, ",%.4f", ranges[i]);
      fprintf(scan_log, "\n");
    }
    if (++k_log % 30 == 0) {
      if (pose_log) fflush(pose_log);
      if (scan_log) fflush(scan_log);
      fflush(stdout);
    }

    if (t >= next_log) {
      next_log = t + 5.0;
      int known = 0;
      for (int i = 0; i < GRID_N * GRID_N; i++) if (classify(logodds[i])) known++;
      printf("[%7.1fs] %-7s pose (%.2f, %.2f, %4.0f deg) front %.2f  da biet %.1f m2\n",
             t, STATE_NAMES[state], pose_x, pose_y, pose_th * 180.0 / M_PI, front_clear,
             known * CELL * CELL);
    }
  }
  return 0;
}
