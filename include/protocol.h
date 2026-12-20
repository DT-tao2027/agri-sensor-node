#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 串口帧格式（多字节均为小端）：
 *   [0]     0xAA  帧头 1
 *   [1]     0x55  帧头 2
 *   [2]     LEN   = 1 + 数据长度（即 CMD + DATA 的字节数），范围 1 .. 1+PROTO_MAX_PAYLOAD
 *   [3]     CMD   命令字
 *   [4..]   DATA  数据
 *   [..]    CRC16/Modbus（低字节在前），覆盖 [LEN, CMD, DATA...]
 */
#define PROTO_SOF0 0xAAu
#define PROTO_SOF1 0x55u

#define PROTO_CMD_REPORT      0x01u /* 节点 -> 上位机：环境数据上报（13 字节数据） */
#define PROTO_CMD_SET_THRESH  0x02u /* 上位机 -> 节点：设置土壤湿度阈值（4 字节：低 u16、高 u16） */
#define PROTO_CMD_HEARTBEAT   0x03u /* 节点 -> 上位机：心跳（无数据） */

#define PROTO_MAX_PAYLOAD       24u
#define PROTO_REPORT_PAYLOAD_LEN 13u

typedef struct {
    uint8_t cmd;
    uint8_t len; /* 数据长度（不含 CMD） */
    uint8_t payload[PROTO_MAX_PAYLOAD];
} proto_frame_t;

/* 组一帧到 out，返回帧总字节数；参数非法或 out_cap 不足返回 0 */
size_t proto_encode(uint8_t cmd, const uint8_t *payload, uint8_t len,
                    uint8_t *out, size_t out_cap);

/* 流式解析器：逐字节喂入，串口中断或主循环里都可以调用 */
typedef struct {
    uint8_t  state;
    uint8_t  cmd;
    uint8_t  payload_len;
    uint8_t  idx;
    uint8_t  buf[PROTO_MAX_PAYLOAD];
    uint16_t crc_calc;
    uint16_t crc_recv;
} proto_parser_t;

void proto_parser_init(proto_parser_t *p);

/* 喂入 1 字节：解析出完整且 CRC 正确的帧时写 out 并返回 true */
bool proto_parser_feed(proto_parser_t *p, uint8_t byte, proto_frame_t *out);

/* CRC16/Modbus，与帧校验一致 */
uint16_t proto_crc16(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* PROTOCOL_H */
