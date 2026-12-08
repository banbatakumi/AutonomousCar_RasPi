#ifndef TIMER_H_
#define TIMER_H_
// ホスト用の差し替え。ファームの host/shim/timer.h と同じく時刻は g_host_now_s（ここでは
// vehicle_stubs.c が持ち、Python が進める）。vehicle.c が使う Micros() を足してある
#include <stdint.h>
extern double g_host_now_s;
typedef struct { double start_s; } Timer;
static inline void Timer_Init(Timer* timer) { timer->start_s = g_host_now_s; }
static inline void Timer_Reset(Timer* timer) { timer->start_s = g_host_now_s; }
static inline float Timer_Read(Timer* timer) { return (float)(g_host_now_s - timer->start_s); }
static inline uint32_t Timer_ReadUs(Timer* timer) { return (uint32_t)((g_host_now_s - timer->start_s) * 1e6); }
static inline void WaitUs(uint32_t us) { (void)us; }
static inline uint32_t Micros(void) { return (uint32_t)(uint64_t)(g_host_now_s * 1e6); }
#endif
