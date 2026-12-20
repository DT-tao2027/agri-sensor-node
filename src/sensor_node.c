#include "sensor_node.h"

#include <string.h>

/* 毫秒时基比较，允许 uint32 回绕（约 49.7 天） */
static int time_reached(uint32_t now, uint32_t deadline)
{
    return ((int32_t)(now - deadline)) >= 0;
}

static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void enter_state(sensor_node_t *node, node_state_t st)
{
    node->state = st;
    if (st == NODE_STATE_FAULT) {
        /* 传感器故障属于安全相关状态：立即关泵，指示灯熄灭 */
        node->pump_pwm = 0u;
        node->hal->pump_set_pwm(0u);
        node->hal->led_set(0u);
    } else if (st == NODE_STATE_IRRIGATING) {
        node->hal->led_set(1u);
    } else {
        node->hal->led_set(0u);
    }
}

const char *node_state_name(node_state_t state)
{
    switch (state) {
    case NODE_STATE_INIT:
        return "INIT";
    case NODE_STATE_IDLE:
        return "IDLE";
    case NODE_STATE_IRRIGATING:
        return "IRRIGATING";
    case NODE_STATE_FAULT:
        return "FAULT";
    default:
        return "UNKNOWN";
    }
}

void sensor_node_init(sensor_node_t *node, const hal_t *hal)
{
    uint32_t now;

    memset(node, 0, sizeof(*node));
    node->hal = hal;
    proto_parser_init(&node->parser);

    node->soil_low_x10     = 300u; /* 30.0% */
    node->soil_high_x10    = 600u; /* 60.0% */
    node->max_pwm          = 100u;
    node->ramp_step        = 20u;
    node->sample_period_ms = 1000u;
    node->report_period_ms = 5000u;
    node->ramp_period_ms   = 200u;
    node->state            = NODE_STATE_INIT;

    now = hal->get_tick_ms();
    node->last_sample_ms = now;
    node->last_report_ms = now;
    node->last_ramp_ms   = now;

    hal->pump_set_pwm(0u);
    hal->led_set(0u);
}

void sensor_node_set_thresholds(sensor_node_t *node, uint16_t low_x10, uint16_t high_x10)
{
    if (low_x10 < high_x10 && high_x10 <= 1000u) {
        node->soil_low_x10  = low_x10;
        node->soil_high_x10 = high_x10;
    }
}

static void send_report(sensor_node_t *node)
{
    uint8_t payload[PROTO_REPORT_PAYLOAD_LEN];
    uint8_t frame[40];
    size_t  n;

    /* 数据布局：seq(2) temp(2) humi(2) soil(2) light(2) pwm(1) state(1) fail(1) */
    put_u16_le(&payload[0], node->report_seq);
    put_u16_le(&payload[2], (uint16_t)node->sample.air_temp_x10);
    put_u16_le(&payload[4], node->sample.air_humi_x10);
    put_u16_le(&payload[6], node->sample.soil_moist_x10);
    put_u16_le(&payload[8], node->sample.light_lux);
    payload[10] = node->pump_pwm;
    payload[11] = (uint8_t)node->state;
    payload[12] = node->sensor_fail_count;

    n = proto_encode(PROTO_CMD_REPORT, payload, PROTO_REPORT_PAYLOAD_LEN, frame, sizeof(frame));
    if (n > 0u) {
        node->report_seq++;
        node->hal->uart_send(frame, (uint16_t)n);
    }
}

void sensor_node_on_rx(sensor_node_t *node, const uint8_t *data, uint16_t len)
{
    proto_frame_t f;
    uint16_t      i;

    if (data == NULL) {
        return;
    }
    for (i = 0u; i < len; i++) {
        if (!proto_parser_feed(&node->parser, data[i], &f)) {
            continue;
        }
        if (f.cmd == PROTO_CMD_SET_THRESH && f.len == 4u) {
            uint16_t low  = get_u16_le(&f.payload[0]);
            uint16_t high = get_u16_le(&f.payload[2]);
            sensor_node_set_thresholds(node, low, high);
        }
    }
}

static void control_step(sensor_node_t *node, uint32_t now)
{
    if (node->sample_valid == 0u) {
        return; /* 还没拿到过有效数据，不做任何控制动作 */
    }

    if (node->state == NODE_STATE_IDLE) {
        /* 低于启动阈值：进入灌溉，先软启动 */
        if (node->sample.soil_moist_x10 < node->soil_low_x10) {
            enter_state(node, NODE_STATE_IRRIGATING);
            node->last_ramp_ms = now;
        }
        return;
    }

    if (node->state == NODE_STATE_IRRIGATING) {
        uint16_t next;

        if (!time_reached(now, node->last_ramp_ms + node->ramp_period_ms)) {
            return;
        }
        node->last_ramp_ms = now;

        if (node->sample.soil_moist_x10 < node->soil_high_x10) {
            /* 尚未达到停止阈值：按步长提高占空比直到上限 */
            next = (uint16_t)node->pump_pwm + node->ramp_step;
            node->pump_pwm = (next > node->max_pwm) ? node->max_pwm : (uint8_t)next;
            node->hal->pump_set_pwm(node->pump_pwm);
        } else {
            /* 达到停止阈值：按步长降低占空比，归零后回到 IDLE */
            if (node->pump_pwm > node->ramp_step) {
                node->pump_pwm = (uint8_t)(node->pump_pwm - node->ramp_step);
                node->hal->pump_set_pwm(node->pump_pwm);
            } else {
                node->pump_pwm = 0u;
                node->hal->pump_set_pwm(0u);
                enter_state(node, NODE_STATE_IDLE);
            }
        }
    }
}

void sensor_node_step(sensor_node_t *node)
{
    uint32_t now = node->hal->get_tick_ms();

    if (node->state == NODE_STATE_INIT) {
        /* 上电第一个周期：完成初始化并进入空闲态 */
        node->state          = NODE_STATE_IDLE;
        node->last_sample_ms = now;
        node->last_report_ms = now;
        node->last_ramp_ms   = now;
    }

    /* 1. 周期采样 + 故障判定 */
    if (time_reached(now, node->last_sample_ms + node->sample_period_ms)) {
        sensor_sample_t s;

        node->last_sample_ms = now;
        if (node->hal->sensor_read(&s)) {
            node->sample            = s;
            node->sample_valid      = 1u;
            node->sensor_fail_count = 0u;
            if (node->state == NODE_STATE_FAULT) {
                /* 传感器恢复：连续成功 N 次才退出 FAULT，避免接触不良时状态抖动 */
                node->recover_count++;
                if (node->recover_count >= NODE_RECOVER_LIMIT) {
                    node->recover_count = 0u;
                    enter_state(node, NODE_STATE_IDLE);
                }
            }
        } else {
            node->recover_count = 0u;
            if (node->state != NODE_STATE_FAULT) {
                node->sensor_fail_count++;
                if (node->sensor_fail_count >= NODE_SENSOR_FAIL_LIMIT) {
                    enter_state(node, NODE_STATE_FAULT);
                }
            }
        }
    }

    /* 2. 灌溉控制（滞回 + 软启动/软停止） */
    control_step(node, now);

    /* 3. 周期上报 */
    if (time_reached(now, node->last_report_ms + node->report_period_ms)) {
        node->last_report_ms = now;
        send_report(node);
    }
}
