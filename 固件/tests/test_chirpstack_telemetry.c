#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "node_chirpstack_telemetry.h"
#include "protocol.h"

static uint16_t get_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8u);
}

static uint32_t get_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8u) |
           ((uint32_t)data[2] << 16u) |
           ((uint32_t)data[3] << 24u);
}

static int32_t get_i32_le(const uint8_t *data)
{
    return (int32_t)get_u32_le(data);
}

static void test_summary_layout_and_validity(void)
{
    node_telemetry_t telemetry;
    memset(&telemetry, 0, sizeof(telemetry));
    telemetry.time.sequence = 0x11223344u;
    telemetry.time.time_valid = true;
    telemetry.time.epoch_s = 1770000123ULL;
    telemetry.error_flags = NODE_ERROR_SENSOR_READ | NODE_ERROR_FUEL_GAUGE;
    telemetry.temperature_centi_c = (node_value_i32_t){true, 2378};
    telemetry.pressure_pa = (node_value_i32_t){true, 101177};
    telemetry.pm1_0_ug_m3_milli = (node_value_i32_t){true, 12300};
    telemetry.pm2_5_ug_m3_milli = (node_value_i32_t){true, 13000};
    telemetry.pm4_0_ug_m3_milli = (node_value_i32_t){true, 13000};
    telemetry.pm10_ug_m3_milli = (node_value_i32_t){true, 13000};
    telemetry.sdp33_pressure_pa_milli = (node_value_i32_t){true, -1250};
    telemetry.sdp33_temperature_centi_c = (node_value_i32_t){true, 2391};
    telemetry.gas_ppm[NODE_GAS_CO] = (node_value_i32_t){true, 0};
    telemetry.gas_ppm[NODE_GAS_NO2] = (node_value_i32_t){false, 0};
    telemetry.gas_ppm[NODE_GAS_SO2] = (node_value_i32_t){false, 0};

    uint8_t encoded[NODE_CHIRPSTACK_TELEMETRY_BYTES];
    size_t length = 0u;
    assert(node_chirpstack_telemetry_encode(
               &telemetry, encoded, sizeof(encoded), &length) == NODE_OK);
    assert(length == NODE_CHIRPSTACK_TELEMETRY_BYTES);
    assert(encoded[0] == NODE_CHIRPSTACK_TELEMETRY_MAGIC);
    assert(encoded[1] == NODE_CHIRPSTACK_TELEMETRY_VERSION);
    uint16_t expected_mask = NODE_CHIRP_FIELD_TEMPERATURE |
                             NODE_CHIRP_FIELD_PRESSURE |
                             NODE_CHIRP_FIELD_PM1_0 |
                             NODE_CHIRP_FIELD_PM2_5 |
                             NODE_CHIRP_FIELD_PM4_0 |
                             NODE_CHIRP_FIELD_PM10 |
                             NODE_CHIRP_FIELD_SDP33_PRESSURE |
                             NODE_CHIRP_FIELD_SDP33_TEMPERATURE |
                             NODE_CHIRP_FIELD_CO;
    assert(get_u16_le(&encoded[2]) == expected_mask);
    assert(get_u32_le(&encoded[4]) == telemetry.time.sequence);
    assert(get_u32_le(&encoded[8]) == (uint32_t)telemetry.time.epoch_s);
    assert(get_u32_le(&encoded[12]) == NODE_ERROR_SENSOR_READ);
    assert(get_u16_le(&encoded[16]) == 2378u);
    assert(get_i32_le(&encoded[18]) == 101177);
    assert(get_u16_le(&encoded[22]) == 123u);
    assert(get_u16_le(&encoded[24]) == 130u);
    assert(get_i32_le(&encoded[30]) == -1250);
    assert(get_u16_le(&encoded[34]) == 2391u);
    assert(get_i32_le(&encoded[36]) == 0);
    assert(get_i32_le(&encoded[40]) == 0);
    assert(get_i32_le(&encoded[44]) == 0);
    assert(get_u16_le(&encoded[48]) == node_crc16(encoded, 48u));
}

static void test_summary_rejects_unrepresentable_temperature(void)
{
    node_telemetry_t telemetry;
    memset(&telemetry, 0, sizeof(telemetry));
    telemetry.temperature_centi_c = (node_value_i32_t){true, 40000};
    uint8_t encoded[NODE_CHIRPSTACK_TELEMETRY_BYTES];
    size_t length = 0u;
    assert(node_chirpstack_telemetry_encode(
               &telemetry, encoded, sizeof(encoded), &length) ==
           NODE_ERR_INVALID);
}

int main(void)
{
    test_summary_layout_and_validity();
    test_summary_rejects_unrepresentable_temperature();
    return 0;
}
