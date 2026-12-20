#ifndef HAL_H
#define HAL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 传感器采样值：全部用定点整数（×10），MCU 上不引入浮点运算 */
typedef struct {
    int16_t  air_temp_x10;   /* 空气温度 ×10 ℃，例如 225 表示 22.5 ℃ */
    uint16_t air_humi_x10;   /* 空气湿度 ×10 %RH，0~1000 */
    uint16_t soil_moist_x10; /* 土壤体积含水率 ×10 %，0~1000 表示 0~100.0% */
    uint16_t light_lux;      /* 光照度（lux） */
} sensor_sample_t;

/*
 * 硬件抽象层：应用层只依赖这一组函数。
 * 移植到 STM32 / ESP32 时，只替换本文件的实现（ADC、PWM、UART、SysTick），应用层不动。
 */
typedef struct {
    bool     (*sensor_read)(sensor_sample_t *out); /* 读一次全部传感器，失败返回 false */
    void     (*pump_set_pwm)(uint8_t duty);        /* 水泵 PWM 占空比 0~100 */
    void     (*uart_send)(const uint8_t *data, uint16_t len);
    uint32_t (*get_tick_ms)(void);                 /* 毫秒时基（如 HAL_GetTick） */
    void     (*led_set)(uint8_t on);               /* 运行指示灯：灌溉时点亮 */
} hal_t;

#ifdef __cplusplus
}
#endif

#endif /* HAL_H */
