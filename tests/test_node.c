/*
 * 单元测试：协议编解码 + 节点状态机 / 滞回控制 / 故障保护 / 上报
 * 构建：make test
 */
#include <stdio.h>
#include <string.h>

#include "protocol.h"
#include "sensor_node.h"

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        g_checks++;                                                          \
        if (!(cond)) {                                                       \
            g_failures++;                                                    \
            printf("  [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);       \
        }                                                                    \
    } while (0)

/* ------------------------------ mock HAL ------------------------------ */
static uint32_t m_now;
static uint16_t m_soil;
static uint8_t  m_pump;
static uint8_t  m_led;
static bool     m_sensor_ok;
static uint8_t  m_tx_buf[64];
static uint16_t m_tx_len;
static uint32_t m_tx_count;

static bool mock_sensor_read(sensor_sample_t *out)
{
    if (!m_sensor_ok) {
        return false;
    }
    out->air_temp_x10   = 225;
    out->air_humi_x10   = 610u;
    out->soil_moist_x10 = m_soil;
    out->light_lux      = 500u;
    return true;
}

static void mock_pump_set_pwm(uint8_t duty)
{
    m_pump = duty;
}

static void mock_uart_send(const uint8_t *data, uint16_t len)
{
    uint16_t n = (len < (uint16_t)sizeof(m_tx_buf)) ? len : (uint16_t)sizeof(m_tx_buf);

    memcpy(m_tx_buf, data, n);
    m_tx_len = n;
    m_tx_count++;
}

static uint32_t mock_get_tick(void)
{
    return m_now;
}

static void mock_led_set(uint8_t on)
{
    m_led = on;
}

static const hal_t MOCK_HAL = {
    mock_sensor_read, mock_pump_set_pwm, mock_uart_send, mock_get_tick, mock_led_set
};

static void mock_reset(uint16_t soil_x10)
{
    m_now       = 0u;
    m_soil      = soil_x10;
    m_pump      = 0u;
    m_led       = 0u;
    m_sensor_ok = true;
    memset(m_tx_buf, 0, sizeof(m_tx_buf));
    m_tx_len   = 0u;
    m_tx_count = 0u;
}

/* 以 10ms 步长推进到 end_ms（包含 end_ms 时刻的 step） */
static void run_to(sensor_node_t *node, uint32_t end_ms)
{
    while (m_now < end_ms) {
        m_now += 10u;
        sensor_node_step(node);
    }
}

/* ------------------------------ 协议层 ------------------------------ */
static void test_protocol(void)
{
    uint8_t        frame[16];
    uint8_t        payload[3] = {0x11u, 0x22u, 0x33u};
    uint8_t        stream[32];
    size_t         len;
    size_t         n;
    size_t         i;
    uint16_t       crc;
    int            frames;
    proto_parser_t pp;
    proto_frame_t  f;

    memset(&f, 0, sizeof(f));

    /* 编码：帧头、LEN、CMD、CRC 位置与取值 */
    len = proto_encode(0x05u, payload, 3u, frame, sizeof(frame));
    CHECK(len == 9u); /* 2 帧头 + 1 LEN + 1 CMD + 3 数据 + 2 CRC */
    CHECK(frame[0] == 0xAAu && frame[1] == 0x55u);
    CHECK(frame[2] == 4u && frame[3] == 0x05u);
    CHECK(frame[4] == 0x11u && frame[6] == 0x33u);
    crc = proto_crc16(&frame[2], 5u);
    CHECK(frame[7] == (uint8_t)(crc & 0xFFu) && frame[8] == (uint8_t)(crc >> 8));

    /* 参数非法 / 容量不足 */
    CHECK(proto_encode(0x05u, payload, 3u, frame, 8u) == 0u);
    CHECK(proto_encode(0x05u, NULL, 2u, frame, sizeof(frame)) == 0u);

    /* 空数据帧（心跳） */
    {
        uint8_t hb[8];
        size_t  hlen = proto_encode(PROTO_CMD_HEARTBEAT, NULL, 0u, hb, sizeof(hb));
        CHECK(hlen == 6u);
        CHECK(hb[2] == 1u && hb[3] == PROTO_CMD_HEARTBEAT);
    }

    /* 带噪声、重复 0xAA、假帧头的字节流 */
    proto_parser_init(&pp);
    frames = 0;
    stream[0] = 0x00u;
    stream[1] = 0xAAu;
    stream[2] = 0xAAu;
    stream[3] = 0x13u;
    stream[4] = 0xAAu;
    memcpy(&stream[5], frame, len);
    n = 5u + len;
    for (i = 0u; i < n; i++) {
        if (proto_parser_feed(&pp, stream[i], &f)) {
            frames++;
        }
    }
    CHECK(frames == 1);
    CHECK(f.cmd == 0x05u && f.len == 3u);
    CHECK(f.payload[0] == 0x11u && f.payload[1] == 0x22u && f.payload[2] == 0x33u);

    /* CRC 错误：丢弃 */
    {
        uint8_t bad[16];
        memcpy(bad, frame, len);
        bad[len - 1u] ^= 0x01u;
        proto_parser_init(&pp);
        frames = 0;
        for (i = 0u; i < len; i++) {
            if (proto_parser_feed(&pp, bad[i], &f)) {
                frames++;
            }
        }
        CHECK(frames == 0);
    }

    /* 非法 LEN（0 与超过上限）后仍能重新同步到下一帧 */
    {
        uint8_t hb[8];
        size_t  hlen = proto_encode(PROTO_CMD_HEARTBEAT, NULL, 0u, hb, sizeof(hb));
        uint8_t seq[16];
        size_t  k;

        proto_parser_init(&pp);
        frames = 0;
        seq[0] = 0xAAu;
        seq[1] = 0x55u;
        seq[2] = 0x00u; /* LEN = 0 非法 */
        seq[3] = 0xAAu;
        seq[4] = 0x55u;
        seq[5] = 0x1Au; /* LEN = 26 超过 1+24 非法 */
        memcpy(&seq[6], hb, hlen);
        k = 6u + hlen;
        for (i = 0u; i < k; i++) {
            if (proto_parser_feed(&pp, seq[i], &f)) {
                frames++;
            }
        }
        CHECK(frames == 1);
        CHECK(f.cmd == PROTO_CMD_HEARTBEAT && f.len == 0u);
    }
}

/* ------------------------------ 控制与状态机 ------------------------- */
static void test_control(void)
{
    sensor_node_t node;

    mock_reset(250u);
    sensor_node_init(&node, &MOCK_HAL);
    CHECK(node.state == NODE_STATE_INIT);
    CHECK(m_pump == 0u);

    sensor_node_step(&node); /* now = 0：INIT -> IDLE */
    CHECK(node.state == NODE_STATE_IDLE);

    /* 土壤 25% < 启动阈值 30%：第一次采样后进入灌溉 */
    run_to(&node, 1000u);
    CHECK(node.state == NODE_STATE_IRRIGATING);
    CHECK(m_pump == 0u); /* 软启动：不直接给满占空比 */
    CHECK(m_led == 1u);

    /* 每 200ms 上调 20%，直到 100% 封顶 */
    run_to(&node, 1200u);
    CHECK(m_pump == 20u);
    run_to(&node, 1400u);
    CHECK(m_pump == 40u);
    run_to(&node, 4000u);
    CHECK(m_pump == 100u);

    /* 湿度到 65% 高于停止阈值 60%：下一次采样（5000ms）更新后开始软停止 */
    m_soil = 650u;
    run_to(&node, 5000u);
    CHECK(node.state == NODE_STATE_IRRIGATING);
    CHECK(m_pump == 80u); /* 5000ms 采样 + 200ms 节拍同时到期，先采样再控制 */
    run_to(&node, 5600u);
    CHECK(m_pump == 20u);
    run_to(&node, 5800u);
    CHECK(m_pump == 0u);
    CHECK(node.state == NODE_STATE_IDLE);
    CHECK(m_led == 0u);

    /* 滞回：湿度 45% 处于两阈值之间，不启动灌溉 */
    m_soil = 450u;
    run_to(&node, 7000u);
    CHECK(node.state == NODE_STATE_IDLE);
    CHECK(m_pump == 0u);

    /* 连续 3 次采样失败进入 FAULT，水泵强制关闭 */
    m_sensor_ok = false;
    run_to(&node, 9000u);
    CHECK(node.state == NODE_STATE_IDLE);
    run_to(&node, 10000u);
    CHECK(node.state == NODE_STATE_FAULT);
    CHECK(m_pump == 0u);
    CHECK(m_led == 0u);

    /* 连续 3 次采样成功才恢复，避免传感器接触不良时抖动 */
    m_sensor_ok = true;
    run_to(&node, 12000u);
    CHECK(node.state == NODE_STATE_FAULT);
    run_to(&node, 13000u);
    CHECK(node.state == NODE_STATE_IDLE);
}

/* ------------------------------ 下行阈值命令 ------------------------- */
static void test_threshold_cmd(void)
{
    sensor_node_t node;
    uint8_t       payload[4];
    uint8_t       frame[16];
    uint8_t       noise;
    size_t        len;
    size_t        i;

    mock_reset(450u);
    sensor_node_init(&node, &MOCK_HAL);
    sensor_node_step(&node);
    CHECK(node.soil_low_x10 == 300u && node.soil_high_x10 == 600u);

    /* 正常设置：低 400、高 700 */
    payload[0] = 0x90u;
    payload[1] = 0x01u; /* 400 */
    payload[2] = 0xBCu;
    payload[3] = 0x02u; /* 700 */
    len = proto_encode(PROTO_CMD_SET_THRESH, payload, 4u, frame, sizeof(frame));
    CHECK(len == 10u);
    sensor_node_on_rx(&node, frame, (uint16_t)len);
    CHECK(node.soil_low_x10 == 400u && node.soil_high_x10 == 700u);

    /* 低阈值 >= 高阈值：忽略 */
    payload[0] = 0xBCu;
    payload[1] = 0x02u;
    payload[2] = 0x90u;
    payload[3] = 0x01u;
    len = proto_encode(PROTO_CMD_SET_THRESH, payload, 4u, frame, sizeof(frame));
    sensor_node_on_rx(&node, frame, (uint16_t)len);
    CHECK(node.soil_low_x10 == 400u && node.soil_high_x10 == 700u);

    /* CRC 错误：忽略 */
    payload[0] = 0x5Eu;
    payload[1] = 0x01u; /* 350 */
    payload[2] = 0x8Au;
    payload[3] = 0x02u; /* 650 */
    len = proto_encode(PROTO_CMD_SET_THRESH, payload, 4u, frame, sizeof(frame));
    frame[len - 1u] ^= 0xFFu;
    sensor_node_on_rx(&node, frame, (uint16_t)len);
    CHECK(node.soil_low_x10 == 400u && node.soil_high_x10 == 700u);

    /* 带干扰字节、逐字节喂入，仍能正确解析 */
    len = proto_encode(PROTO_CMD_SET_THRESH, payload, 4u, frame, sizeof(frame));
    noise = 0x00u;
    sensor_node_on_rx(&node, &noise, 1u);
    noise = 0xAAu;
    sensor_node_on_rx(&node, &noise, 1u);
    noise = 0xFFu;
    sensor_node_on_rx(&node, &noise, 1u);
    for (i = 0u; i < len; i++) {
        sensor_node_on_rx(&node, &frame[i], 1u);
    }
    CHECK(node.soil_low_x10 == 350u && node.soil_high_x10 == 650u);
}

/* ------------------------------ 上报帧 ------------------------------- */
static void test_report(void)
{
    sensor_node_t  node;
    proto_parser_t pp;
    proto_frame_t  f;
    int            ok;
    uint16_t       i;
    uint16_t       seq;

    memset(&f, 0, sizeof(f));

    mock_reset(250u);
    sensor_node_init(&node, &MOCK_HAL);
    sensor_node_step(&node); /* now = 0 */

    run_to(&node, 5000u);
    CHECK(m_tx_count == 1u);
    CHECK(m_tx_len == 19u); /* 2 帧头 + LEN + CMD + 13 数据 + 2 CRC */

    proto_parser_init(&pp);
    ok = 0;
    for (i = 0u; i < m_tx_len; i++) {
        if (proto_parser_feed(&pp, m_tx_buf[i], &f)) {
            ok = 1;
        }
    }
    CHECK(ok == 1);
    CHECK(f.cmd == PROTO_CMD_REPORT && f.len == PROTO_REPORT_PAYLOAD_LEN);
    seq = (uint16_t)(f.payload[0] | ((uint16_t)f.payload[1] << 8));
    CHECK(seq == 0u);
    CHECK((uint16_t)(f.payload[2] | ((uint16_t)f.payload[3] << 8)) == 225u);   /* 温度 22.5℃ */
    CHECK((uint16_t)(f.payload[6] | ((uint16_t)f.payload[7] << 8)) == 250u);   /* 土壤 25.0% */
    CHECK(f.payload[10] == 100u);                                              /* 水泵 100% */
    CHECK(f.payload[11] == (uint8_t)NODE_STATE_IRRIGATING);

    run_to(&node, 10000u);
    CHECK(m_tx_count == 2u);
    proto_parser_init(&pp);
    ok = 0;
    for (i = 0u; i < m_tx_len; i++) {
        if (proto_parser_feed(&pp, m_tx_buf[i], &f)) {
            ok = 1;
        }
    }
    CHECK(ok == 1);
    seq = (uint16_t)(f.payload[0] | ((uint16_t)f.payload[1] << 8));
    CHECK(seq == 1u); /* 序号递增 */
}

/* -------------------------------------------------------------------- */
int main(void)
{
    printf("==== agri-sensor-node tests ====\n");
    printf("[1/4] protocol ...\n");
    test_protocol();
    printf("[2/4] control & state machine ...\n");
    test_control();
    printf("[3/4] threshold command ...\n");
    test_threshold_cmd();
    printf("[4/4] report frame ...\n");
    test_report();

    printf("----\n");
    printf("checks: %d, failures: %d\n", g_checks, g_failures);
    if (g_failures == 0) {
        printf("ALL TESTS PASSED\n");
        return 0;
    }
    printf("TESTS FAILED\n");
    return 1;
}
