/*
 * 上位机仿真入口：跑 40 秒虚拟时间，观察状态机、水泵软启动与上报帧
 * 构建：make sim
 */
#include <stdio.h>

#include "hal_sim.h"
#include "protocol.h"
#include "sensor_node.h"

static void on_tx(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    printf("[TX   %6u ms] %2u 字节:", (unsigned)hal_sim_time_ms(), (unsigned)len);
    for (i = 0u; i < len && i < 12u; i++) {
        printf(" %02X", data[i]);
    }
    if (len > 12u) {
        printf(" ...");
    }
    printf("\n");
}

int main(void)
{
    sensor_node_t node;
    node_state_t  prev;
    uint32_t      t;
    uint8_t       payload[4];
    uint8_t       frame[16];
    size_t        n;

    hal_sim_init(250u); /* 初始土壤含水率 25.0%，低于 30.0% 的启动阈值 */
    hal_sim_set_tx_callback(on_tx);
    sensor_node_init(&node, hal_sim_get());
    prev = node.state;

    for (t = 0u; t <= 40000u; t += 10u) {
        hal_sim_advance(10u);

        if (t == 10000u) {
            /* 模拟上位机在 10s 时下发新的阈值：低 350（35.0%）、高 550（55.0%） */
            payload[0] = 0x5Eu;
            payload[1] = 0x01u; /* 350 = 0x015E */
            payload[2] = 0x26u;
            payload[3] = 0x02u; /* 550 = 0x0226 */
            n = proto_encode(PROTO_CMD_SET_THRESH, payload, 4u, frame, sizeof(frame));
            printf("[SIM  %6u ms] 上位机下发阈值设置帧（%u 字节）\n", (unsigned)t, (unsigned)n);
            sensor_node_on_rx(&node, frame, (uint16_t)n);
        }

        sensor_node_step(&node);

        if (node.state != prev) {
            printf("[STATE %5u ms] %-10s -> %-10s 土壤=%.1f%% 水泵PWM=%u%%\n",
                   (unsigned)t, node_state_name(prev), node_state_name(node.state),
                   (double)hal_sim_soil_x10() / 10.0, (unsigned)node.pump_pwm);
            prev = node.state;
        }
    }

    printf("[END   %6u ms] 上报帧 %u 个，土壤=%.1f%%，阈值=%.1f%%/%.1f%%，状态=%s\n",
           (unsigned)hal_sim_time_ms(), (unsigned)hal_sim_tx_count(),
           (double)hal_sim_soil_x10() / 10.0,
           (double)node.soil_low_x10 / 10.0, (double)node.soil_high_x10 / 10.0,
           node_state_name(node.state));
    return 0;
}
