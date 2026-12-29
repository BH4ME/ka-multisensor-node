/* 离线模拟数据。只调用固件的快照及帧编解码函数，不使用串口。 */
#include "power_manager.h"
#include "protocol.h"
#include <stdio.h>
#include <string.h>

static int save_hex(const char *name, const uint8_t *bytes, size_t count)
{
    FILE *f = fopen(name, "w");
    if (f == NULL) return 1;
    for (size_t i = 0; i < count; ++i) {
        int end_line = (i + 1) % 16 == 0 || i + 1 == count;
        fprintf(f, "%02X%c", (unsigned)bytes[i], end_line ? '\n' : ' ');
    }
    int failed = ferror(f);
    return fclose(f) != 0 || failed;
}

int main(void)
{
    power_manager_t pm = {0};
    pm.meter.identified = true;
    pm.meter.asleep = true;
    pm.measured_mask = 0x03;      /* CH1、CH2 有历史读数，CH3 没有。 */
    pm.low_voltage_mask = 0x02;   /* CH2 曾经欠压。 */
    pm.rejected_mask = 0x02;      /* CH2 最近一次检查未通过。 */

    /* 依次为开机后 ms、mV、原始分流 µV、µA、µW。负数用于验证符号。 */
    pm.last_load[0] = (ina3221_reading_t){12345, 5120, -40, -400, -2048};
    pm.last_load[1] = (ina3221_reading_t){23456, 4792, 4000, 200000, 958400};
    uint8_t payload[NODE_PAYLOAD_POWER_BYTES];
    power_manager_snapshot(&pm, payload);

    node_frame_t reply = {
        .version = NODE_PROTOCOL_VERSION,
        .message_type = NODE_MSG_POWER_SNAPSHOT,
        .flags = 0,
        .device_id = UINT64_C(0x1122334455667788),
        .sequence = 42,
        .payload_length = sizeof payload
    };
    uint8_t frame[NODE_FRAME_HEADER_BYTES + sizeof payload + NODE_FRAME_CRC_BYTES];
    size_t length = 0;
    if (node_frame_encode(&reply, payload, NULL, 0, frame, sizeof frame, &length)
            != NODE_OK || length != sizeof frame) return 1;

    /* 用固件反解，验证 CRC 及载荷，再写两份十六进制文本。 */
    node_frame_t check;
    uint8_t copy[sizeof payload];
    if (node_frame_decode(frame, length, NULL, 0, &check, copy, sizeof copy)
            != NODE_OK || memcmp(payload, copy, sizeof copy) != 0) return 2;
    if (save_hex("demo_payload.hex", payload, sizeof payload) ||
        save_hex("demo_frame.hex", frame, length)) return 3;
    printf("SIMULATED / C round trip OK / payload=%zu frame=%zu\n",
           sizeof payload, length);
    return 0;
}
