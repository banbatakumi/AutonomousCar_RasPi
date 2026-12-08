// ファームの車両統括 (src/vehicle/vehicle.c) をホストで回すための周りの差し替え。
// surge_mk2 の tools/fwsim/vehicle_host (ファームのリポジトリは編集しないので、こちらに置く)。
//
// vehicle.c と、純粋な計算の auto_stop_path.c・stereo_obstacle.c はファームのものをそのままコンパイルする。
// vehicle.c が呼ぶ HAL・通信・アクチュエータ・センサの関数をここで差し替え、入力 (COMMAND・車速・時刻) を
// Python から入れ、出力 (ARM・制動・駆動電源・舵角) を読む。型と定数はファームの本物のヘッダから取る。
//
// 置き換えの約束 (実物と違う所):
//   - RasLink: COMMAND は host_vehicle_command() で入る。途絶の判定は ras_link.c の
//     RasLink_IsCommandAlive と同じ式 (最後の受信から RAS_COMMAND_TIMEOUT_US 未満)
//   - Drive: 車速は Python が渡す (シムの真の車速)。指令 (目標車速・制動・有効) を覚えるだけ
//   - Steering: 中心点は較正済み。最大舵角は host_vehicle_set_max_steer() の値
//   - Motors: 3台とも使える (md_started は駆動電源を入れた次の周期に立つ)
//   - Heartbeat: 一度も見ていない (シムと同じく緊急停止の層は働かない)
//   - LiDAR・超音波: 使えない (自動停止の判定は sim/stm32.py の別のテストが照合する)

#include <string.h>

#include "vehicle.h"

double g_host_now_s = 0.0;
int g_host_button = 0;
DWT_Type g_host_dwt;
EXTI_Type g_host_exti;

#define HOST_VEHICLE_ABI 1

static Vehicle g_vehicle;
static RasLink g_ras_link;
static Drive g_drive;
static Motors g_motors;
static Steering g_steering;
static Lighting g_lighting;
static Power g_power;
static Heartbeat g_heartbeat;
static Buzzer g_buzzer;
static DigitalIn g_button;
static RangeSensor g_range;
static Lidar g_lidar;

static RasCommand g_cmd;
static RasConfig g_config;
static StereoObstacles g_stereo;
static bool g_has_command;
static uint32_t g_last_command_us;
static int g_arm_ignored_logs;
static int g_power_off_logs;

static float g_speed;
static float g_max_steer = 0.5f;
static bool g_drive_enabled;
static float g_drive_target_speed;
static bool g_drive_brake;
static float g_drive_brake_torque;
static bool g_drive_side_brake;
static int g_drive_power;
static int g_lidar_power;
static float g_steer_out;

// ── RasLink ──
const RasCommand* RasLink_GetCommand(const RasLink* obj) { (void)obj; return &g_cmd; }
const RasConfig* RasLink_GetConfig(const RasLink* obj) { (void)obj; return &g_config; }
const StereoObstacles* RasLink_GetStereo(const RasLink* obj) { (void)obj; return &g_stereo; }
bool RasLink_IsCommandAlive(const RasLink* obj) {
  (void)obj;
  if (!g_has_command) return false;
  return (uint32_t)(Micros() - g_last_command_us) < RAS_COMMAND_TIMEOUT_US;
}
void RasLink_SendLimits(RasLink* obj) { (void)obj; }
void RasLink_Log(RasLink* obj, RasLogSeverity severity, const char* text) {
  (void)obj; (void)severity;
  if (strncmp(text, "ARM ignored", 11) == 0) g_arm_ignored_logs++;
  if (strncmp(text, "drive power off", 15) == 0) g_power_off_logs++;
}

// ── Drive ──
void Drive_Enable(Drive* obj) { (void)obj; g_drive_enabled = true; }
void Drive_Disable(Drive* obj) { (void)obj; g_drive_enabled = false; }
bool Drive_IsEnabled(const Drive* obj) { (void)obj; return g_drive_enabled; }
float Drive_GetVehicleSpeed(const Drive* obj) { (void)obj; return g_speed; }
void Drive_SetTargetSpeed(Drive* obj, float v, float a) { (void)obj; (void)a; g_drive_target_speed = v; }
void Drive_SetBrake(Drive* obj, bool on, float t) { (void)obj; g_drive_brake = on; g_drive_brake_torque = t; }
void Drive_SetTorque(Drive* obj, bool on, float t) { (void)obj; (void)on; (void)t; }
void Drive_SetLaunch(Drive* obj, bool on) { (void)obj; (void)on; }
void Drive_SetSideBrake(Drive* obj, bool on) { (void)obj; g_drive_side_brake = on; }
void Drive_SetTractionControlEnabled(Drive* obj, bool on) { (void)obj; (void)on; }
void Drive_SetTorqueVectoringEnabled(Drive* obj, bool on) { (void)obj; (void)on; }
void Drive_SetWheelLiftGuardEnabled(Drive* obj, bool on) { (void)obj; (void)on; }
void Drive_SetAbsEnabled(Drive* obj, bool on) { (void)obj; (void)on; }
void Drive_SetParams(Drive* obj, const ControlParams* params) { obj->params = *params; }

// ── Steering ──
bool Steering_IsCenterValid(const Steering* obj) { (void)obj; return true; }
float Steering_GetMaxRoadWheelAngleRad(void) { return g_max_steer; }
void Steering_SetRoadWheelAngleRad(Steering* obj, float a) { (void)obj; g_steer_out = a; }
float Steering_GetRoadWheelAngleRad(const Steering* obj) { (void)obj; return g_steer_out; }
float Steering_SetLinkage(float gain, float cubic) { (void)cubic; return gain; }

// ── Motors・Power・Heartbeat・Lighting・Buzzer・センサ ──
bool Motors_IsReady(const Motors* obj) { (void)obj; return true; }
const char* Motors_NotReadyReason(const Motors* obj, int index) { (void)obj; (void)index; return NULL; }
uint32_t Power_GetFaults(Power* obj) { (void)obj; return 0; }
void Power_SetDrivePower(Power* obj, int on) { (void)obj; g_drive_power = on ? 1 : 0; }
int Power_IsDriveOn(Power* obj) { (void)obj; return g_drive_power; }
void Power_SetLidarPower(Power* obj, int on) { (void)obj; g_lidar_power = on ? 1 : 0; }
void Heartbeat_Update(Heartbeat* obj) { (void)obj; }
bool Heartbeat_IsAlive(const Heartbeat* obj) { (void)obj; return false; }
bool Heartbeat_HasEverBeenSeen(const Heartbeat* obj) { (void)obj; return false; }
void Lighting_SetHeadlight(Lighting* obj, LightingHeadlightMode m) { (void)obj; (void)m; }
void Lighting_SetPassing(Lighting* obj, bool on) { (void)obj; (void)on; }
void Lighting_SetBrakeMode(Lighting* obj, bool on, bool f) { (void)obj; (void)on; (void)f; }
void Lighting_SetBrakeDimmed(Lighting* obj, bool d) { (void)obj; (void)d; }
LightingWinkerState Lighting_GetWinkerState(const Lighting* obj) { (void)obj; return LIGHTING_WINKER_OFF; }
void Buzzer_Beep(Buzzer* obj, uint32_t f, uint32_t d) { (void)obj; (void)f; (void)d; }
void Buzzer_Sweep(Buzzer* obj, uint32_t a, uint32_t b, uint32_t d) { (void)obj; (void)a; (void)b; (void)d; }
void Buzzer_SetTone(Buzzer* obj, uint32_t f) { (void)obj; (void)f; }
bool Lidar_IsOk(const Lidar* obj) { (void)obj; return false; }
LidarRoiResult Lidar_QueryRegion(const Lidar* obj, float c, LidarPointFilter f, const void* ctx) {
  (void)obj; (void)c; (void)f; (void)ctx;
  return (LidarRoiResult){0, 0};
}
void Lidar_SetMotorDuty(Lidar* obj, float duty) { (void)obj; (void)duty; }
float RangeSensor_GetFrontDistanceCm(RangeSensor* obj) { (void)obj; return -1.0f; }
float RangeSensor_GetRearDistanceCm(RangeSensor* obj) { (void)obj; return -1.0f; }
float RangeSensor_GetFrontDistanceFilteredCm(RangeSensor* obj) { (void)obj; return -1.0f; }
float RangeSensor_GetRearDistanceFilteredCm(RangeSensor* obj) { (void)obj; return -1.0f; }
bool RangeSensor_IsFrontAlive(const RangeSensor* obj) { (void)obj; return false; }
bool RangeSensor_IsRearAlive(const RangeSensor* obj) { (void)obj; return false; }

// ── Python から呼ぶ口 ──

int host_vehicle_abi(void) { return HOST_VEHICLE_ABI; }

// 起動。brake_decel は CONFIG_SET の brake_decel_m_s2 (DISARM 後の制動の上限の計算に使う)
void host_vehicle_init(float brake_decel_m_s2, float max_steer_rad) {
  memset(&g_cmd, 0, sizeof(g_cmd));
  memset(&g_config, 0, sizeof(g_config));
  g_config.brake_hold_enabled = true;
  g_config.abs_enabled = true;
  g_config.auto_stop_margin_cm = 15.0f;
  g_config.control.brake_decel_m_s2 = brake_decel_m_s2;
  g_has_command = false;
  g_arm_ignored_logs = g_power_off_logs = 0;
  g_speed = 0.0f;
  g_max_steer = max_steer_rad;
  g_drive_enabled = g_drive_brake = g_drive_side_brake = false;
  g_drive_power = g_lidar_power = 0;
  g_steer_out = 0.0f;
  g_host_now_s = 0.0;
  Vehicle_Init(&g_vehicle, &g_ras_link, &g_drive, &g_motors, &g_steering, &g_lighting, &g_power,
               &g_heartbeat, &g_buzzer, &g_button, &g_range, &g_lidar);
}

// COMMAND を 1 つ受けた (今の時刻で)
void host_vehicle_command(int mode, int flags, int flags2, float target_speed, float target_steer,
                          float accel_limit, float steer_rate_limit, float brake_torque) {
  g_cmd.mode = (uint8_t)mode;
  g_cmd.flags = (uint8_t)flags;
  g_cmd.flags2 = (uint8_t)flags2;
  g_cmd.target_speed_m_s = target_speed;
  g_cmd.target_steer_rad = target_steer;
  g_cmd.accel_limit_m_s2 = accel_limit;
  g_cmd.steer_rate_limit_rad_s = steer_rate_limit;
  g_cmd.brake_torque_nm = brake_torque;
  g_cmd.rx_time_us = Micros();
  g_has_command = true;
  g_last_command_us = Micros();
}

// 時刻を dt_s 進めて Vehicle_Update を 1 回呼ぶ。speed は今の車速
void host_vehicle_step(double dt_s, float speed) {
  g_host_now_s += dt_s;
  g_speed = speed;
  Vehicle_Update(&g_vehicle);
}

// 出力: [armed, mode, 駆動の有効, 制動, 目標車速, 駆動電源, 舵角, COMMAND が生きているか,
//        ARM を断った記録の数, 電源を切った記録の数, サイドブレーキ, 制動トルク]
void host_vehicle_read(double* out) {
  out[0] = Vehicle_IsArmed(&g_vehicle);
  out[1] = Vehicle_GetMode(&g_vehicle);
  out[2] = g_drive_enabled;
  out[3] = g_drive_brake;
  out[4] = g_drive_target_speed;
  out[5] = g_drive_power;
  out[6] = Vehicle_GetAppliedSteerRad(&g_vehicle);
  out[7] = RasLink_IsCommandAlive(&g_ras_link);
  out[8] = g_arm_ignored_logs;
  out[9] = g_power_off_logs;
  out[10] = g_drive_side_brake;
  out[11] = g_drive_brake_torque;
}
