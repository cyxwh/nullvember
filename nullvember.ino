/*
 * Nullvember 2.0 —— mBot 基础框架
 *
 * 硬件：mCore + 两个电机 + 超声波 + 巡线传感器（只有基础套件）
 * 库：  Makeblock (MeMCore.h)
 *
 * 用法：
 *   1. 改下面的 MODE 选测试开关，上传
 *   2. 按板载按键开始
 *   3. 运行中再按一下按键 = 急停（正式跑时人碰车也算 reset，急停只是兜底）
 *
 * 正式跑（MODE_RUN）怎么选起点：
 *   按 1 下 = 从起点出发；按 2 下 = 从检查点 1 出发；按 3 下 = 从检查点 2 出发 ...
 *   最后一次按完 1.5 秒没再按，就确认选择：响 N 声，1 秒后出发。
 *   这样用 reset 把车放回某个检查点后，程序也能从对应的那一步接着跑。
 *
 * 场地（实测）：右侧直道宽 41 cm（顶部 35 cm）；中间墙墙头到顶墙的缺口 24 cm
 */
#include <MeMCore.h>

// ======================================================================
// 1. 测试开关
// ======================================================================
#define MODE_RUN       0  // 正式跑 ROUTE
#define MODE_SENSORS   1  // 只用串口打印传感器读数（9600），电机不转
#define MODE_STRAIGHT  2  // 直走 TEST_STRAIGHT_MS：看跑偏调 TRIM，量走了多远算 CM_PER_SEC
#define MODE_TURN      3  // 左转 4×90°，停一下，再右转 4×90° -> 调 TURN_90_MS
#define MODE_WALL      4  // 超声波朝左：沿左墙走到横线；朝前：直走到前墙
#define MODE_LINE      5  // 巡线，碰到横线（或线到头）停 -> 调巡线参数
#define MODE_STEPS     6  // 只跑 ROUTE[TEST_FROM] 到 ROUTE[TEST_TO]，单独调一段路线
#define MODE_SPIN      7  // 挑战 1：车放在横线前 -> 走到线 -> 原地转 1080° -> 看最后是否朝正前方
#define MODE_ARC       8  // 空地上测圆弧：左转 180° -> 调 ARC_180_MS，看转弯半径
#define MODE_UTURN     9  // 挑战 2：车放在右侧直道顶部横线前 -> 沿墙到线 -> 前进 -> 绕墙头掉头

#ifndef MODE
#define MODE          MODE_RUN  // <<< 在这里切换模式
#endif
#define SERIAL_DEBUG  1          // 1 = 串口输出调试信息
#define MOTORS_ON     1          // 0 = 电机不转（放桌上调逻辑用）

#define TEST_STRAIGHT_MS 3000
#define TEST_FROM 0
#define TEST_TO   3

// 超声波装在哪边
//   1 = 朝左装（推荐）：沿左边的中间墙走，车不会跑偏，U-turn 的转弯半径也有保证
//   0 = 朝前装：沿墙走的步骤自动变成直走，只能靠 TRIM 保持直线
#define US_ON_LEFT 1

// ======================================================================
// 2. 接线（mBot 出厂默认：超声波 Port 3，巡线 Port 2）
// ======================================================================
MeDCMotor          leftMotor(M1);
MeDCMotor          rightMotor(M2);
MeUltrasonicSensor ultra(PORT_3);
MeLineFollower     lineSensor(PORT_2);
MeRGBLed           led(0, 30);
MeBuzzer           buzzer;

// ======================================================================
// 3. 尺寸（单位 cm，用尺子量）
// ======================================================================
// 车：轮轴到车头 13，车宽 13（两轮外侧），超声波朝左、探头正面离中线约 3
constexpr float SENSOR_TO_AXLE_CM  = 9.5;   // 巡线探头 到 轮轴（两个驱动轮中心连线）的前后距离（实测）
constexpr float LINE_TO_WALLEND_CM = 17.5;  // 右侧直道顶部横线 到 中间墙墙头 的距离（实测 17-18）
constexpr float UTURN_EARLY_CM     = 5.0;   // 轮轴比墙头提前多少开始掉头（越大离顶墙越远，但内侧越容易刮墙头）

// ======================================================================
// 4. 标定参数（一定要在比赛场地的地面上实测）
// ======================================================================
const int   SPEED_FWD    = 200;   // 直走速度 (0-255)
const float CM_PER_SEC   = 29.0;  // SPEED_FWD 下每秒走几 cm：MODE_STRAIGHT 走 3 秒，量出距离 ÷ 3（实测 87 cm）
const int   SPEED_TURN   = 160;   // 原地转弯速度
const float LEFT_TRIM    = 1.00;  // 车往右偏 -> 调小 LEFT_TRIM
const float RIGHT_TRIM   = 0.82;  // 车往左偏 -> 调小 RIGHT_TRIM
const int   TURN_90_MS   = 550;   // 以 SPEED_TURN 原地转 90° 要多少 ms（用 MODE_TURN 测）
const int   SETTLE_MS    = 150;   // 每个动作做完停一下，减少惯性

// 沿左墙走（US_ON_LEFT = 1）
// 车中线到墙的距离 = 超声波读数 + 3 cm（探头到中线），掉头前这个距离要等于 U-turn 的转弯半径
const int   SPEED_WALL     = 180;
const int   WALL_DIST_CM   = 13;    // 默认目标读数：车中线离墙 16 cm，车身左侧离墙约 9.5 cm（10 太贴墙）
const int   LANE1_WALL_CM  = 17;    // 第一段直道的目标读数：车中线离墙 20 cm，正好在 41 cm 宽直道中间，转 1080° 不会碰墙
const int   WALL_LOST_CM   = 30;    // 读数比这个大 = 旁边没墙，直走
const float WALL_SLEW_CM   = 0.6;   // 每次读数最多变化多少 cm（过滤墙脚的纸板支脚和墙板接缝造成的跳变）
const float WALL_KP        = 8.0;   // 偏离 1 cm，两轮速度差多少
const float WALL_KD        = 30.0;  // 抑制左右摆（摆得厉害就加大，反应太慢就减小）
const int   WALL_MAX_STEER = 70;
const unsigned long WALL_TIMEOUT_MS = 15000;

// 超声波朝前（US_ON_LEFT = 0）
const int   WALL_STOP_CM = 8;     // FWD_WALL 默认在离墙多少 cm 时停
const int   GUARD_CM     = 4;     // 直走或巡线时前方小于这个距离就强制停（防撞）
const int   US_MAX_CM    = 150;   // 超声波最大量程（越小每次读得越快）

// 巡线
const bool  LINE_IS_THIN = false; // 场地胶带比两个探头间距宽（细线模式会把整条线当成 T 提前停）。车放正、探头中间对准黑线：两个探头都是白 = true，都是黑 = false
const bool  LINE_SWAP    = false; // 巡线时左右修正反了，就改成 true
const int   LINE_FAST    = 140;   // 巡线外侧轮速度（慢一点才跟得上急弯）
const int   LINE_SLOW    = -40;   // 巡线内侧轮速度：负数 = 内侧轮倒转，转得更急（跟不上弯就再减，比如 -70）
const int   LINE_MIN_MS  = 300;   // 动作开始后这么多 ms 内不判横线（防止起步就压在线上）
const int   LINE_END_MS  = 400;   // 粗线模式：两个探头同时压线后一起丢线超过这么久 = 到 T 了
const int   LINE_SEARCH_SPEED = 120;   // 丢线后原地转着找线的速度
const int   LINE_SEARCH_MS    = 1000;  // 往最后看到线的那边找多久（约 100°），找不到就放弃巡线
const unsigned long LINE_ACQUIRE_MS = 3000;  // 开始巡线后，多久还没压到线就放弃巡线
const unsigned long LINE_TIMEOUT_MS = 20000;

// 圆弧转弯（挑战 2 的 U-turn）
// 转弯半径（轮轴中心）≈ 半轮距 × (外+内) ÷ (外−内)。
// 半轮距按 (13 − 轮胎宽 2) ÷ 2 = 5.5 cm 估，外 200、内 80 时半径约 12.8 cm。
// 电机低速时不太线性，用 MODE_ARC 在空地上实测：转完 180° 后，车中线横向移动了约 2 × 半径（目标约 25.6 cm）。
const int   ARC_OUTER    = 200;
const int   ARC_INNER    = 70;
const int   ARC_180_MS   = 1500;  // 圆弧转 180° 的时间（用 MODE_ARC 测）

// 挑战 1（压线原地转圈）
const int   SPIN_FINAL_MS = 580;  // 数完压线次数后，再转多久回到正前方（实测）

const unsigned long STEP_TIMEOUT_MS = 8000;  // "直到…为止" 类动作的默认超时

// ======================================================================
// 5. 挑战开关：每轮开跑前按报给评分员的挑战来改
// ======================================================================
bool CH[4] = { true, true, true, false };  // 用 CH[1]..CH[3]，CH[0] 不用

// ======================================================================
// 6. 路线（动作序列）
// ======================================================================
enum StepType : uint8_t {
  CP,          // 检查点标记，arg = 检查点编号（0 = 起点）
  FWD_MS,      // 直走 arg ms
  FWD_CM,      // 直走 arg cm（按 CM_PER_SEC 换算成时间）
  BACK_MS,     // 后退 arg ms
  FWD_WALL,    // 直走到前方距离 < arg cm（只在超声波朝前时有用）
  FWD_CROSS,   // 直走到两个探头都压到黑胶带（横线或标记）
  WALL_CROSS,  // 沿左墙走，直到两个探头都压到横线；arg = 目标读数 cm（0 = WALL_DIST_CM）
  WALL_MS,     // 沿左墙走 arg ms
  WALL_CM,     // 沿左墙走 arg cm（速度 SPEED_FWD，按 CM_PER_SEC 换算；离墙目标沿用上一段的）
  TURN_L,      // 原地左转 arg 度
  TURN_R,      // 原地右转 arg 度
  ARC_L,       // 圆弧左转 arg 度
  ARC_R,       // 圆弧右转 arg 度
  LINE_CROSS,  // 巡线到横线（或线到头）；arg = 开始后多少 ms 内不判横线（0 = LINE_MIN_MS）
  LINE_MS,     // 巡线 arg ms
  SPIN_LINE,   // 停在横线上原地左转 arg 度（180 的倍数），靠探头扫过横线来数圈
  WAIT,        // 原地等 arg ms
  BEEP,        // 响 arg 声
  END
};

// cond：这一步什么时候执行
#define ALWAYS  0
#define IF_C1   1    // 只在做挑战 1 时执行
#define IF_C2   2
#define IF_C3   3
#define NO_C1  -1    // 只在不做挑战 1 时执行（绕行路线）
#define NO_C2  -2
#define NO_C3  -3

struct Step { StepType type; int16_t arg; int8_t cond; };

// ---- 挑战 2 掉头方式 ----
// 0 = 三段式（推荐）：沿墙开到轮轴离顶墙 16 cm -> 原地左转 90° -> 横穿缺口 -> 原地左转 90°
//     只用到已经标定好的原地转（TURN_90_MS）和直走（CM_PER_SEC），不依赖没标定的圆弧
//     几何：缺口 24 cm；原地转时车头扫过半径约 14 cm（< 16，不碰顶墙）；
//           横穿时车身下沿离墙头约 1.5 cm、上沿离顶墙约 9.5 cm
// 1 = 圆弧（ARC_L 180）
#define UTURN_ARC 0
constexpr float GAP_CM               = 24.0;  // 中间墙墙头到顶墙（实测）
constexpr float UTURN_AXLE_TO_CAP_CM = 16.0;  // 第一次原地转时轮轴离顶墙多远：撞顶墙就加大，横穿时刮墙头就减小
#if UTURN_ARC
constexpr int16_t UTURN_FWD_CM  = (int16_t)(LINE_TO_WALLEND_CM + SENSOR_TO_AXLE_CM - UTURN_EARLY_CM);
#else
constexpr int16_t UTURN_FWD_CM  = (int16_t)(LINE_TO_WALLEND_CM + SENSOR_TO_AXLE_CM + GAP_CM - UTURN_AXLE_TO_CAP_CM);  // 约 35
#endif
constexpr int16_t UTURN_SIDE_CM = 2 * (WALL_DIST_CM + 3);  // 横穿缺口的距离 = 2 × 车中线到墙（现在 32）：转完离墙太近就加，太远就减
constexpr int16_t FINISH_CM     = 30;  // 中间那条线走到 T 之后，再往前开多远到终点  <<< 按场地改

// 路线草稿（右侧直道 -> 绕中间墙墙头掉头 -> 中间通道往下）
const Step ROUTE[] = {
  { CP,            0,            ALWAYS },  // 起点箭头，车头朝前
  // ---- 右侧直道：中间墙在车的左边 ----
  { WALL_CROSS, LANE1_WALL_CM,   ALWAYS },  // 沿中间墙、走在直道中间，到第一条横线
  { SPIN_LINE,  1080,            IF_C1  },  // 挑战 1：压线原地转 1080°
  { WALL_CROSS,    0,            ALWAYS },  // 往墙靠到 10 cm，沿中间墙走到顶部横线（墙头前约 17.5 cm）
  // ---- 挑战 2：U-turn ----
  { WALL_CM, UTURN_FWD_CM,       ALWAYS },  // 继续沿墙开（超声波保持离墙距离），开到掉头位置
#if UTURN_ARC
  { ARC_L,       180,            ALWAYS },  // 绕墙头圆弧左转 180°，转完中间墙还在车的左边
#else
  { TURN_L,       90,            ALWAYS },  // 原地左转，车头朝左
  { FWD_CM, UTURN_SIDE_CM,       ALWAYS },  // 横穿缺口（这段旁边没有墙，不能沿墙走）
  { TURN_L,      110,            ALWAYS },  // 原地左转，车头朝下，中间墙在车的左边（视频里少转约 20°，补到 110）
#endif
  // ---- 中间通道往下 ----
  { CP,            1,            ALWAYS },  // 检查点 1：按 2 下从这里开始（测试时省掉前面挑战 1、2）
  { LINE_CROSS, 1500,            IF_C3  },  // 挑战 3：沿黑线走到末端 T（前 1.5 s 不判横线，避开顶部那段横线）
  { WALL_MS,    6000,            NO_C3  },  // 不做挑战 3：沿中间墙往下走（TODO：时间和结束条件）
  // ---- 终点 ----
  { WALL_CM,   FINISH_CM,        ALWAYS },  // T 之后继续往前开到终点（旁边有墙就沿墙，没墙就直走）
  { END,           0,            ALWAYS },
};
const int ROUTE_LEN = sizeof(ROUTE) / sizeof(ROUTE[0]);

// ======================================================================
// 以下一般不用改
// ======================================================================
#if SERIAL_DEBUG
  #define DBG(x)   Serial.print(x)
  #define DBGLN(x) Serial.println(x)
#else
  #define DBG(x)
  #define DBGLN(x)
#endif

bool aborted = false;

// ---------- 灯、蜂鸣器、按键 ----------
void setLed(uint8_t r, uint8_t g, uint8_t b) { led.setColor(r, g, b); led.show(); }

void beep(int n, int freq = 1500) {
  for (int i = 0; i < n; i++) { buzzer.tone(freq, 80); delay(80); }
}

bool buttonDown() { return analogRead(A7) < 100; }

// 按下并松开才算一次按键（带去抖）
bool pollPress() {
  if (!buttonDown()) return false;
  delay(30);
  if (!buttonDown()) return false;
  while (buttonDown()) {}
  delay(30);
  return true;
}

void waitPress() { while (!pollPress()) {} }

// ---------- 电机 ----------
void drive(int l, int r) {
#if !MOTORS_ON
  l = r = 0;
#endif
  leftMotor.run(-constrain((int)(l * LEFT_TRIM), -255, 255));  // mBot 左电机方向相反
  rightMotor.run(constrain((int)(r * RIGHT_TRIM), -255, 255));
}

void stopMotors() { leftMotor.run(0); rightMotor.run(0); }

// 运行中按键 = 急停
bool checkAbort() {
  if (!aborted && buttonDown()) {
    aborted = true;
    stopMotors();
    setLed(255, 0, 0);
    DBGLN(F("!! ABORT"));
    while (buttonDown()) {}
  }
  return aborted;
}

bool waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) if (checkAbort()) return false;
  return true;
}

unsigned long cmToMs(float cm) { return (unsigned long)(cm / CM_PER_SEC * 1000.0); }

// ---------- 传感器 ----------
float usCm() {
  float d = ultra.distanceCm(US_MAX_CM);
  return (d <= 0) ? US_MAX_CM : d;
}

// 只有超声波朝前时才做防撞
bool frontBlocked() {
#if US_ON_LEFT
  return false;
#else
  if (usCm() < GUARD_CM) { DBGLN(F("  guard stop")); return true; }
  return false;
#endif
}

// L / R = 左 / 右探头是否在黑线上
void readLine(bool &L, bool &R) {
  uint8_t s = lineSensor.readSensors();
  bool s1 = (s == S1_IN_S2_IN || s == S1_IN_S2_OUT);
  bool s2 = (s == S1_IN_S2_IN || s == S1_OUT_S2_IN);
  L = LINE_SWAP ? s2 : s1;
  R = LINE_SWAP ? s1 : s2;
}

// ---------- 基本动作，返回 false 表示被急停 ----------
bool actFwdMs(unsigned long ms, int dir) {
  drive(dir * SPEED_FWD, dir * SPEED_FWD);
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (checkAbort()) return false;
    if (dir > 0 && frontBlocked()) break;
  }
  return true;
}

bool actFwdWall(int cm) {
#if US_ON_LEFT
  DBGLN(F("  FWD_WALL needs front ultrasonic, skipped"));
  return true;
#else
  if (cm <= 0) cm = WALL_STOP_CM;
  drive(SPEED_FWD, SPEED_FWD);
  unsigned long t0 = millis();
  int hits = 0;
  while (true) {
    if (checkAbort()) return false;
    if (millis() - t0 > STEP_TIMEOUT_MS) { DBGLN(F("  TIMEOUT")); break; }
    hits = (usCm() < cm) ? hits + 1 : 0;   // 连续 2 次读数都小于阈值才停，过滤噪声
    if (hits >= 2) break;
  }
  return true;
#endif
}

bool actFwdCross() {
  drive(SPEED_FWD, SPEED_FWD);
  unsigned long t0 = millis();
  while (true) {
    if (checkAbort()) return false;
    unsigned long el = millis() - t0;
    if (el > STEP_TIMEOUT_MS) { DBGLN(F("  TIMEOUT")); break; }
    if (frontBlocked()) break;
    bool L, R; readLine(L, R);
    if (el > LINE_MIN_MS && L && R) break;
  }
  return true;
}

// 沿左墙走（PD 控制），target = 目标读数 cm（0 = 沿用上一段），speed = 基础速度。超声波朝前时退化成直走。
int curWallTarget = WALL_DIST_CM;

bool actWall(unsigned long maxMs, bool untilCross, int target, int speed) {
#if !US_ON_LEFT
  return untilCross ? actFwdCross() : actFwdMs(maxMs, 1);
#else
  if (maxMs == 0) maxMs = WALL_TIMEOUT_MS;
  if (target > 0) curWallTarget = target;
  target = curWallTarget;
  unsigned long t0 = millis(), lastUs = 0;
  float prevErr = 0, filt = 0;
  bool havePrev = false;
  int steer = 0;
  while (true) {
    if (checkAbort()) return false;
    unsigned long el = millis() - t0;
    if (el >= maxMs) { if (untilCross) DBGLN(F("  TIMEOUT")); break; }
    if (untilCross) {
      bool L, R; readLine(L, R);
      if (el > LINE_MIN_MS && L && R) break;
    }
    // 超声波库 23 ms 内重复读会返回旧值，所以每 30 ms 才更新一次控制量
    if (millis() - lastUs >= 30) {
      lastUs = millis();
      float d = usCm();
      if (d < WALL_LOST_CM) {
        // 限制每次变化量：车本身横移很慢，突然跳几厘米多半是支脚或接缝
        filt = havePrev ? filt + constrain(d - filt, -WALL_SLEW_CM, WALL_SLEW_CM) : d;
        float err = filt - target;                 // > 0：离墙太远，往左修
        float de = havePrev ? err - prevErr : 0;
        prevErr = err;
        havePrev = true;
        steer = constrain((int)(WALL_KP * err + WALL_KD * de), -WALL_MAX_STEER, WALL_MAX_STEER);
      } else {
        havePrev = false;                          // 旁边没墙：直走
        steer = 0;
      }
    }
    drive(speed - steer, speed + steer);
  }
  return true;
#endif
}

bool actTurn(int deg, int dir) {          // dir: +1 左转, -1 右转
  drive(-dir * SPEED_TURN, dir * SPEED_TURN);
  return waitMs((unsigned long)TURN_90_MS * deg / 90);
}

bool actArc(int deg, int dir) {           // dir: +1 左转, -1 右转
  if (dir > 0) drive(ARC_INNER, ARC_OUTER);
  else         drive(ARC_OUTER, ARC_INNER);
  return waitMs((unsigned long)ARC_180_MS * deg / 180);
}

// 挑战 1：先往前开到轮轴压在横线上，再原地左转。
// 探头在轮轴前面，转圈时会画一个圆，每转 180° 扫过横线一次（大约在车头朝左或朝右的时候）。
// 转 deg 度 = 先数 deg/180 次压线（这时车头比目标少转 90°），再定时补转 90°。
// 每次压线都相当于重新校准一次角度，误差不会像纯计时那样转 12 个 90° 累积起来。
bool actSpinOnLine(int deg) {
  if (!actFwdMs(cmToMs(SENSOR_TO_AXLE_CM), 1)) return false;
  stopMotors();
  if (!waitMs(SETTLE_MS)) return false;

  int need = deg / 180;
  unsigned long maxMs = (unsigned long)TURN_90_MS * deg / 90 * 3 / 2;  // 兜底超时：理论时间的 1.5 倍
  drive(-SPEED_TURN, SPEED_TURN);
  unsigned long t0 = millis(), lastHit = t0;
  int hits = 0;
  bool wasBlack = true;   // 先当作在黑线上，必须先见到白再见到黑才算一次压线
  while (hits < need) {
    if (checkAbort()) return false;
    if (millis() - t0 > maxMs) { DBGLN(F("  SPIN TIMEOUT")); stopMotors(); return true; }
    bool L, R; readLine(L, R);
    bool black = L || R;
    // 两次压线至少隔 90° 的时间（第一次隔 45°），防止同一条线算两次
    unsigned long minGap = (hits == 0) ? TURN_90_MS / 2 : TURN_90_MS;
    if (black && !wasBlack && millis() - lastHit > minGap) {
      hits++;
      lastHit = millis();
      DBG(F("  line hit ")); DBGLN(hits);
      if (hits % 2) setLed(0, 150, 0); else setLed(150, 0, 150);  // 每数到一次压线，灯在绿/紫之间切换
    }
    wasBlack = black;
  }
  return waitMs(SPIN_FINAL_MS);
}

// untilCross = true：遇到横线（细线模式）或线到头（粗线模式）就停
bool actLine(unsigned long maxMs, bool untilCross, unsigned long ignoreMs) {
  if (maxMs == 0) maxMs = LINE_TIMEOUT_MS;
  if (ignoreMs == 0) ignoreMs = LINE_MIN_MS;
  unsigned long t0 = millis(), lostSince = 0;
  int8_t last = 0;
  int crossHits = 0;
  bool tracking = false, wasBoth = false, endCand = false, lineLost = false;
  while (true) {
    if (checkAbort()) return false;
    unsigned long el = millis() - t0;
    if (el >= maxMs) { if (untilCross) DBGLN(F("  TIMEOUT")); break; }
    if (frontBlocked()) break;

    bool L, R; readLine(L, R);
    if (LINE_IS_THIN) {
      // 细线：正常时线在两个探头中间，两边都是白
      if (L && R) {
        if (untilCross && el > ignoreMs && ++crossHits >= 2) break;
        drive(LINE_FAST, LINE_FAST);
      } else {
        crossHits = 0;
        if (L)      drive(LINE_SLOW, LINE_FAST);   // 线跑到左边 -> 左修
        else if (R) drive(LINE_FAST, LINE_SLOW);
        else        drive(LINE_FAST, LINE_FAST);
      }
    } else {
      // 粗线：正常时两个探头都压在线上。
      //   - 一边先离线（拐弯）：原地往那边转着找，找不到就放弃巡线、改沿墙走完
      //   - 两边同时压线后一起离线（T 的横杠 / 线到头）：再直走一小段确认，确认了就算到 T
      if (L || R) {
        if (el > ignoreMs) tracking = true;
        lostSince = 0;
        if (L && R)  { drive(LINE_FAST, LINE_FAST); wasBoth = true; }
        else if (L)  { drive(LINE_SLOW, LINE_FAST); last = -1; wasBoth = false; }
        else         { drive(LINE_FAST, LINE_SLOW); last = 1;  wasBoth = false; }
      } else {
        if (!tracking) {                               // 还没压到线：直走去找
          drive(LINE_FAST, LINE_FAST);
          if (el > ignoreMs + LINE_ACQUIRE_MS) { lineLost = true; break; }
          continue;
        }
        if (lostSince == 0) { lostSince = millis(); endCand = wasBoth; }
        unsigned long lost = millis() - lostSince;
        if (endCand) {                                 // 可能到 T 了：直走确认
          drive(LINE_FAST, LINE_FAST);
          if (untilCross && lost > LINE_END_MS) break;
        } else {                                       // 拐弯丢线：原地往最后看到线的那边转
          if (last < 0) drive(-LINE_SEARCH_SPEED, LINE_SEARCH_SPEED);
          else          drive(LINE_SEARCH_SPEED, -LINE_SEARCH_SPEED);
          if (lost > LINE_SEARCH_MS) { lineLost = true; break; }
        }
      }
    }
  }
  if (lineLost) {
    // 巡线失败：不停车，改成沿左墙走，压到 T 的横杠就停，保证能走完全程
    DBGLN(F("  LINE LOST -> wall follow to T"));
    stopMotors();
    setLed(150, 80, 0);
    return actWall(0, true, 0, SPEED_WALL);
  }
  return true;
}

// ---------- 路线执行 ----------
bool condOk(int8_t c) {
  if (c == 0) return true;
  return (c > 0) ? CH[c] : !CH[-c];
}

const char* stepName(StepType t) {
  switch (t) {
    case CP: return "CP";                 case FWD_MS: return "FWD_MS";
    case FWD_CM: return "FWD_CM";         case BACK_MS: return "BACK_MS";
    case FWD_WALL: return "FWD_WALL";     case FWD_CROSS: return "FWD_CROSS";
    case WALL_CROSS: return "WALL_CROSS"; case WALL_MS: return "WALL_MS";
    case WALL_CM: return "WALL_CM";
    case TURN_L: return "TURN_L";         case TURN_R: return "TURN_R";
    case ARC_L: return "ARC_L";           case ARC_R: return "ARC_R";
    case LINE_CROSS: return "LINE_CROSS"; case LINE_MS: return "LINE_MS";
    case SPIN_LINE: return "SPIN_LINE";   case WAIT: return "WAIT";
    case BEEP: return "BEEP";             default: return "END";
  }
}

bool runStep(const Step &s) {
  bool ok = true;
  switch (s.type) {
    case CP:         setLed(255, 255, 255); break;
    case FWD_MS:     setLed(0, 0, 150);   ok = actFwdMs(s.arg, 1);           break;
    case FWD_CM:     setLed(0, 0, 150);   ok = actFwdMs(cmToMs(s.arg), 1);   break;
    case BACK_MS:    setLed(150, 0, 150); ok = actFwdMs(s.arg, -1);          break;
    case FWD_WALL:   setLed(0, 0, 150);   ok = actFwdWall(s.arg);            break;
    case FWD_CROSS:  setLed(0, 150, 150); ok = actFwdCross();                break;
    case WALL_CROSS: setLed(0, 80, 150);  ok = actWall(0, true, s.arg > 0 ? s.arg : WALL_DIST_CM, SPEED_WALL); break;
    case WALL_MS:    setLed(0, 80, 150);  ok = actWall(s.arg, false, 0, SPEED_WALL);           break;
    case WALL_CM:    setLed(0, 80, 150);  ok = actWall(cmToMs(s.arg), false, 0, SPEED_FWD);   break;
    case TURN_L:     setLed(150, 120, 0); ok = actTurn(s.arg, 1);            break;
    case TURN_R:     setLed(150, 120, 0); ok = actTurn(s.arg, -1);           break;
    case ARC_L:      setLed(150, 60, 0);  ok = actArc(s.arg, 1);             break;
    case ARC_R:      setLed(150, 60, 0);  ok = actArc(s.arg, -1);            break;
    case LINE_CROSS: setLed(0, 150, 0);   ok = actLine(0, true, s.arg);      break;
    case LINE_MS:    setLed(0, 150, 0);   ok = actLine(s.arg, false, 0);     break;
    case SPIN_LINE:  setLed(150, 0, 150); ok = actSpinOnLine(s.arg);         break;
    case WAIT:       stopMotors(); ok = waitMs(s.arg); break;
    case BEEP:       stopMotors(); beep(s.arg); break;
    default: break;
  }
  stopMotors();
  return ok && waitMs(SETTLE_MS);
}

void runRoute(int from, int to) {
  for (int i = from; i <= to && i < ROUTE_LEN && ROUTE[i].type != END; i++) {
    const Step &s = ROUTE[i];
    DBG(F("[")); DBG(i); DBG(F("] ")); DBG(stepName(s.type)); DBG(F(" ")); DBG(s.arg);
    if (!condOk(s.cond)) { DBGLN(F("  (skip)")); continue; }
    DBGLN("");
    if (!runStep(s)) return;
  }
  stopMotors();
  setLed(0, 255, 0);
  beep(3, 2000);
  DBGLN(F("== DONE"));
}

int findCP(int n) {
  for (int i = 0; i < ROUTE_LEN; i++)
    if (ROUTE[i].type == CP && ROUTE[i].arg == n) return i;
  return -1;
}

// 按 N 下，从检查点 N-1 出发
int selectStart() {
  setLed(0, 0, 80);
  waitPress();
  int n = 1;
  beep(1, 1000);
  unsigned long last = millis();
  while (millis() - last < 1500) {
    if (pollPress()) { n++; beep(1, 1000); last = millis(); }
  }
  return n - 1;
}

// 测试模式：按一下按键，等 0.8 秒（让手离开）再开始
void armTest() {
  setLed(0, 0, 80);
  waitPress();
  aborted = false;
  setLed(0, 0, 0);
  delay(800);
}

// ======================================================================
void setup() {
#if SERIAL_DEBUG
  Serial.begin(9600);
#endif
  led.setpin(13);
  buzzer.setpin(8);
  stopMotors();
  beep(1);
  DBG(F("Nullvember mBot, MODE = ")); DBGLN(MODE);
}

void loop() {
#if MODE == MODE_RUN
  int cp = selectStart();
  int idx = findCP(cp);
  if (idx < 0) { DBG(F("no CP ")); DBGLN(cp); beep(1, 300); return; }
  DBG(F("== START from CP ")); DBGLN(cp);
  beep(cp + 1, 2000);
  setLed(0, 0, 0);
  aborted = false;
  delay(1000);
  runRoute(idx, ROUTE_LEN - 1);

#elif MODE == MODE_SENSORS
  bool L, R; readLine(L, R);
  float d = usCm();
  DBG(US_ON_LEFT ? F("side=") : F("front=")); DBG(d); DBG(F("cm  L=")); DBG(L); DBG(F(" R=")); DBG(R);
  DBG(F("  btn=")); DBGLN(buttonDown());
  setLed(L ? 150 : 0, d < WALL_DIST_CM ? 150 : 0, R ? 150 : 0);  // 左探头=红 墙近=绿 右探头=蓝
  delay(200);

#elif MODE == MODE_STRAIGHT
  armTest();
  actFwdMs(TEST_STRAIGHT_MS, 1);
  stopMotors();
  DBGLN(F("measure distance (cm) / 3 = CM_PER_SEC"));

#elif MODE == MODE_TURN
  armTest();
  for (int i = 0; i < 4 && !aborted; i++) runStep({ TURN_L, 90, ALWAYS });
  if (!aborted) waitMs(1000);
  for (int i = 0; i < 4 && !aborted; i++) runStep({ TURN_R, 90, ALWAYS });
  stopMotors();

#elif MODE == MODE_WALL
  armTest();
  #if US_ON_LEFT
    runStep({ WALL_CROSS, 0, ALWAYS });
  #else
    runStep({ FWD_WALL, 0, ALWAYS });
  #endif

#elif MODE == MODE_LINE
  armTest();
  runStep({ LINE_CROSS, 0, ALWAYS });

#elif MODE == MODE_STEPS
  armTest();
  runRoute(TEST_FROM, TEST_TO);

#elif MODE == MODE_SPIN
  armTest();
  if (runStep({ FWD_CROSS, 0, ALWAYS })) runStep({ SPIN_LINE, 1080, ALWAYS });

#elif MODE == MODE_ARC
  armTest();
  runStep({ ARC_L, 180, ALWAYS });

#elif MODE == MODE_UTURN
  armTest();
  if (runStep({ WALL_CROSS, 0, ALWAYS }) && runStep({ WALL_CM, UTURN_FWD_CM, ALWAYS })) {
  #if UTURN_ARC
    runStep({ ARC_L, 180, ALWAYS });
  #else
    if (runStep({ TURN_L, 90, ALWAYS }) && runStep({ FWD_CM, UTURN_SIDE_CM, ALWAYS }))
      runStep({ TURN_L, 110, ALWAYS });
  #endif
  }
#endif
}
