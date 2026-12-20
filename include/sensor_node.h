#ifndef SENSOR_NODE_H
#define SENSOR_NODE_H

#include "hal.h"
#include "protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NODE_SENSOR_FAIL_LIMIT 3u /* 连续采样失败次数上限，超过进入 FAULT */
#define NODE_RECOVER_LIMIT     3u /* FAULT 下连续采样成功次数，达到后恢复 */

typedef enum {
    NODE_STATE_INIT = 0,
    NODE_STATE_IDLE,
    NODE_STATE_IRRIGATING,
    NODE_STATE_FAULT
} node_state_t;

typedef struct {
    const hal_t   *hal;
    proto_parser_t parser;

    node_state_t state;

    /* 控制参数 */
    uint16_t soil_low_x10;  /* 土壤湿度低于该值启动灌溉（×10 %） */
    uint16_t soil_high_x10; /* 土壤湿度高于该值停止灌溉（×10 %） */
    uint8_t  max_pwm;       /* 水泵最大占空比 0~100 */
    uint8_t  ramp_step;     /* 软启动/软停止每步调整的占空比 */
    uint32_t sample_period_ms;
    uint32_t report_period_ms;
    uint32_t ramp_period_ms;

    /* 运行状态 */
    uint8_t  pump_pwm;
    uint8_t  sample_valid;      /* 是否已拿到过有效采样（没采到之前不控制水泵） */
    uint8_t  sensor_fail_count;
    uint8_t  recover_count;
    uint16_t report_seq;
    sensor_sample_t sample;

    uint32_t last_sample_ms;
    uint32_t last_report_ms;
    uint32_t last_ramp_ms;
} sensor_node_t;

/* 初始化：默认阈值 30.0% / 60.0%，采样 1s，上报 5s，软启动步长 20%、200ms */
void sensor_node_init(sensor_node_t *node, const hal_t *hal);

/* 设置阈值（×10 %）。要求 low < high 且 high <= 1000 */
void sensor_node_set_thresholds(sensor_node_t *node, uint16_t low_x10, uint16_t high_x10);

/* 喂入上位机下行字节（内部完成组帧、CRC 校验与命令分发） */
void sensor_node_on_rx(sensor_node_t *node, const uint8_t *data, uint16_t len);

/* 主循环周期调用（非阻塞，内部按毫秒时基调度采样 / 控制 / 上报） */
void sensor_node_step(sensor_node_t *node);

const char *node_state_name(node_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_NODE_H */
