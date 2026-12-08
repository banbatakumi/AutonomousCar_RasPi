#ifndef MAIN_H_
#define MAIN_H_
// ホスト用の差し替え（surge_mk2 tools/fwsim/vehicle_host）。vehicle.c が取り込む lib/ の
// ヘッダ（digitalinout・adc_dma・ultrasonic・pwm_out・buzzer）の型と HAL 呼び出しだけを満たす。
// 実際の入出力は vehicle_stubs.c の各関数が持つので、ここの HAL は何もしない
#include <stdint.h>
#include <stddef.h>
typedef struct { int unused; } GPIO_TypeDef;
typedef struct { uint32_t Period; } TIM_Base_InitTypeDef;
typedef struct { TIM_Base_InitTypeDef Init; void* Instance; } TIM_HandleTypeDef;
typedef struct { void* DMA_Handle; } ADC_HandleTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;
static inline void HAL_GPIO_WritePin(GPIO_TypeDef* p, uint16_t pin, GPIO_PinState s) { (void)p; (void)pin; (void)s; }
// ボタン（緊急停止の解除）は vehicle_stubs.c の g_host_button が持つ
extern int g_host_button;
static inline GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef* p, uint16_t pin) {
  (void)p; (void)pin; return g_host_button ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
static inline int HAL_TIM_PWM_Start(TIM_HandleTypeDef* h, uint32_t c) { (void)h; (void)c; return 0; }
static inline int HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef* h, uint32_t c) { (void)h; (void)c; return 0; }
static inline int HAL_ADC_Start_DMA(ADC_HandleTypeDef* h, uint32_t* b, uint32_t n) { (void)h; (void)b; (void)n; return 0; }
#define __HAL_TIM_SET_COMPARE(h, c, v) ((void)(h), (void)(c), (void)(v))
#define __HAL_TIM_SET_AUTORELOAD(h, v) ((void)(h), (void)(v))
#define __HAL_TIM_SET_PRESCALER(h, v) ((void)(h), (void)(v))
#define __HAL_DMA_DISABLE_IT(h, f) ((void)(h), (void)(f))
#define DMA_IT_HT 0
#define DMA_IT_TC 0
typedef struct { volatile uint32_t CYCCNT; } DWT_Type;
extern DWT_Type g_host_dwt;
#define DWT (&g_host_dwt)
typedef struct { volatile uint32_t IMR; volatile uint32_t PR; } EXTI_Type;
extern EXTI_Type g_host_exti;
#define EXTI (&g_host_exti)
#define SystemCoreClock 180000000u
#endif
