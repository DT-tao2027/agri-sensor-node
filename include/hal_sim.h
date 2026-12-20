#ifndef HAL_SIM_H
#define HAL_SIM_H

#include "hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 上位机仿真用的 HAL 实现：
 * - 土壤湿度随水泵开启而上升、停止而缓慢下降；
 * - 温湿度、光照随时钟小幅变化；
 * - 串口发送可通过回调捕获，便于在 PC 上观察上报帧。
 */
typedef void (*hal_sim_tx_callback_t)(const uint8_t *data, uint16_t len);

void         hal_sim_init(uint16_t soil_moist_x10);
const hal_t *hal_sim_get(void);
void         hal_sim_advance(uint32_t ms);

void     hal_sim_set_soil(uint16_t soil_x10);
void     hal_sim_set_sensor_ok(bool ok);
void     hal_sim_set_tx_callback(hal_sim_tx_callback_t cb);

uint32_t hal_sim_time_ms(void);
uint16_t hal_sim_soil_x10(void);
uint8_t  hal_sim_pump_pwm(void);
uint32_t hal_sim_tx_count(void);

#ifdef __cplusplus
}
#endif

#endif /* HAL_SIM_H */
