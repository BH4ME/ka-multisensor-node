#include "gas_module.h"

#include <string.h>

#include "protocol.h"

static uint16_t crc16_modbus(const uint8_t *data, size_t length)
{
    return node_crc16(data, length);
}

static uint16_t get_be16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8u) | data[1]);
}

static bool decode_decimal_places(uint8_t code, uint8_t *decimal_places)
{
    if (decimal_places == NULL) {
        return false;
    }

    switch (code) {
    case HUASHENKE_DECIMAL_CODE_0:
        *decimal_places = 0u;
        return true;
    case HUASHENKE_DECIMAL_CODE_1:
        *decimal_places = 1u;
        return true;
    case HUASHENKE_DECIMAL_CODE_2:
        *decimal_places = 2u;
        return true;
    case HUASHENKE_DECIMAL_CODE_3:
        *decimal_places = 3u;
        return true;
    default:
        return false;
    }
}

static float decimal_scale(uint8_t decimal_places)
{
    static const float scales[] = {1.0f, 10.0f, 100.0f, 1000.0f};
    return decimal_places < (sizeof(scales) / sizeof(scales[0]))
               ? scales[decimal_places]
               : 1.0f;
}

static bool unit_code_is_valid(uint8_t unit_code)
{
    switch (unit_code) {
    case HUASHENKE_UNIT_PPM:
    case HUASHENKE_UNIT_PERCENT_LEL:
    case HUASHENKE_UNIT_PERCENT_VOL:
    case HUASHENKE_UNIT_MG_M3:
    case HUASHENKE_UNIT_PPB:
    case HUASHENKE_UNIT_CELSIUS:
        return true;
    default:
        return false;
    }
}

static bool expected_gas_type(node_gas_id_t gas_id, uint8_t *gas_type)
{
    if (gas_type == NULL) {
        return false;
    }

    switch (gas_id) {
    case NODE_GAS_CO:
        *gas_type = HUASHENKE_GAS_TYPE_CO;
        return true;
    case NODE_GAS_NO2:
        *gas_type = HUASHENKE_GAS_TYPE_NO2;
        return true;
    case NODE_GAS_SO2:
        *gas_type = HUASHENKE_GAS_TYPE_SO2;
        return true;
    case NODE_GAS_EXTRA:
        /* The spare channel is intentionally allowed to host any gas. */
        return false;
    default:
        return false;
    }
}

typedef struct {
    bool select_a;
    bool select_b;
} huashenke_channel_select_t;

/*
 * U15 is wired according to the schematic, not according to the enum's
 * numeric order. The NO2 and SO2 channels are crossed on A/B:
 *   CO   = 00
 *   NO2  = 01
 *   SO2  = 10
 *   spare= 11
 */
static const huashenke_channel_select_t HUASHENKE_CHANNEL_SELECT[] = {
    {false, false},
    {false, true},
    {true, false},
    {true, true},
};

static bool channel_select_bits(uint8_t channel,
                                bool *select_a,
                                bool *select_b)
{
    if (select_a == NULL || select_b == NULL ||
        channel >= HUASHENKE_CHANNEL_COUNT ||
        channel >= sizeof(HUASHENKE_CHANNEL_SELECT) /
                        sizeof(HUASHENKE_CHANNEL_SELECT[0])) {
        return false;
    }
    *select_a = HUASHENKE_CHANNEL_SELECT[channel].select_a;
    *select_b = HUASHENKE_CHANNEL_SELECT[channel].select_b;
    return true;
}

static node_status_t configure_huashenke_uart(node_hal_t *hal)
{
    if (hal == NULL) {
        return NODE_ERR_INVALID;
    }
    if (hal->uart_configure == NULL) {
        /* Some board ports configure the fixed UART statically. */
        return NODE_OK;
    }

    const node_uart_config_t config = {
        .baud = HUASHENKE_MODBUS_BAUD,
        .data_bits = 8u,
        .stop_bits = 1u,
        .parity = NODE_UART_PARITY_NONE
    };
    return hal->uart_configure(hal->ctx, NODE_UART_SENSOR_2, &config) == 0
               ? NODE_OK
               : NODE_ERR_IO;
}

void gas_module_config_set_unconfirmed(gas_module_config_t *config, node_gas_id_t gas_id)
{
    if (config == NULL) {
        return;
    }
    memset(config, 0, sizeof(*config));
    config->gas_id = gas_id;
    config->protocol = NODE_GAS_PROTOCOL_UNCONFIRMED;
    config->scale_num = 1;
    config->scale_den = 1;
    config->warmup_ms = HUASHENKE_MIN_WARMUP_MS;
    config->timeout_ms = HUASHENKE_DEFAULT_TIMEOUT_MS;
    config->uart_channel = (uint8_t)gas_id;
    config->validated_from_manual = false;
}

void gas_module_config_set_huashenke_defaults(gas_module_config_t *config,
                                              node_gas_id_t gas_id)
{
    if (config == NULL) {
        return;
    }
    memset(config, 0, sizeof(*config));
    config->gas_id = gas_id;
    config->protocol = NODE_GAS_PROTOCOL_MODBUS_RTU;
    config->slave_address = HUASHENKE_MODBUS_ADDRESS;
    config->register_address = HUASHENKE_MODBUS_REGISTER_START;
    config->register_count = HUASHENKE_MODBUS_REGISTER_COUNT;
    config->scale_num = 1;
    config->scale_den = 1;
    /*
     * The module manual specifies a 0 s warm-up time. T90 is a response-time
     * specification, not a required power-up delay, so it must not be used as
     * a startup wait here.
     */
    config->warmup_ms = HUASHENKE_MIN_WARMUP_MS;
    config->timeout_ms = HUASHENKE_DEFAULT_TIMEOUT_MS;
    config->uart_channel = (uint8_t)gas_id;
    config->validated_from_manual = true;
}

typedef bool (*gas_gpio_write_fn_t)(void *ctx,
                                    node_signal_t signal,
                                    bool level);

static node_status_t gas_module_deselect_with_writer(
    gas_gpio_write_fn_t gpio_write,
    void *gpio_context)
{
    if (gpio_write == NULL) {
        return NODE_ERR_INVALID;
    }

    /*
     * INH is active high. Clearing A/B while inhibited gives a deterministic
     * safe state and prevents a stale selection from remaining connected.
     */
    if (!gpio_write(gpio_context, NODE_SIGNAL_SPST_4_INH, true)) {
        /*
         * Do not touch A/B after INH failed. The mux may still be connected,
         * so changing an address line could create a wrong-channel transient.
         */
        return NODE_ERR_IO;
    }
    if (!gpio_write(gpio_context, NODE_SIGNAL_SPST_A, false)) {
        return NODE_ERR_IO;
    }
    if (!gpio_write(gpio_context, NODE_SIGNAL_SPST_B, false)) {
        return NODE_ERR_IO;
    }
    return NODE_OK;
}

node_status_t gas_module_deselect_raw(node_hal_t *hal)
{
    if (hal == NULL || hal->gpio_write == NULL) {
        return NODE_ERR_INVALID;
    }
    return gas_module_deselect_with_writer(hal->gpio_write, hal->ctx);
}

static node_status_t gas_module_select_channel_with_writer(
    node_hal_t *hal,
    gas_gpio_write_fn_t gpio_write,
    void *gpio_context,
    uint8_t channel)
{
    if (hal == NULL || gpio_write == NULL ||
        channel >= HUASHENKE_CHANNEL_COUNT) {
        return NODE_ERR_INVALID;
    }

    bool select_a = false;
    bool select_b = false;
    if (!channel_select_bits(channel, &select_a, &select_b)) {
        return NODE_ERR_INVALID;
    }

    /*
     * INH remains asserted while either address line changes, preventing a
     * momentary connection to the wrong gas module. The table above follows
     * the actual U15 channel wiring in the schematic.
     */
    if (gas_module_deselect_with_writer(gpio_write, gpio_context) !=
        NODE_OK) {
        return NODE_ERR_IO;
    }
    if (!gpio_write(gpio_context, NODE_SIGNAL_SPST_A, select_a) ||
        !gpio_write(gpio_context, NODE_SIGNAL_SPST_B, select_b)) {
        (void)gas_module_deselect_with_writer(gpio_write, gpio_context);
        return NODE_ERR_IO;
    }
    if (hal->delay_ms != NULL) {
        hal->delay_ms(hal->ctx, HUASHENKE_CHANNEL_SETTLE_MS);
    }
    /*
     * Do not release INH here. Sensor 2 power and bus isolation are owned by
     * the power manager, so releasing this line before PG is a reverse-current
     * hazard.
     */
    return NODE_OK;
}

node_status_t gas_module_select_channel_raw(node_hal_t *hal, uint8_t channel)
{
    if (hal == NULL || hal->gpio_write == NULL) {
        return NODE_ERR_INVALID;
    }
    return gas_module_select_channel_with_writer(hal, hal->gpio_write,
                                                 hal->ctx, channel);
}

static bool power_manager_gpio_write(void *context,
                                     node_signal_t signal,
                                     bool level)
{
    power_manager_claim_t *claim = context;
    return claim != NULL && claim->manager != NULL &&
           power_manager_write_claimed_signal(claim->manager, claim, signal,
                                              level) == NODE_OK;
}

node_status_t gas_module_select_channel_managed(node_hal_t *hal,
                                                power_manager_claim_t *claim,
                                                uint8_t channel)
{
    if (hal == NULL || claim == NULL || claim->manager == NULL ||
        claim->manager->hal != hal ||
        claim->phase != POWER_MANAGER_CLAIM_RESERVED) {
        return NODE_ERR_INVALID;
    }
    return gas_module_select_channel_with_writer(
        hal, power_manager_gpio_write, claim, channel);
}

node_status_t gas_module_deselect_managed(node_hal_t *hal,
                                          power_manager_claim_t *claim)
{
    if (hal == NULL || claim == NULL || claim->manager == NULL ||
        claim->manager->hal != hal) {
        return NODE_ERR_INVALID;
    }
    return gas_module_deselect_with_writer(power_manager_gpio_write, claim);
}

node_status_t gas_module_select_raw(node_hal_t *hal, node_gas_id_t gas_id)
{
    if (gas_id >= NODE_GAS_COUNT) {
        return NODE_ERR_INVALID;
    }
    return gas_module_select_channel_raw(hal, (uint8_t)gas_id);
}

node_status_t gas_module_release_raw(node_hal_t *hal)
{
    if (hal == NULL || hal->gpio_write == NULL) {
        return NODE_ERR_INVALID;
    }

    /*
     * The caller must have completed:
     *   Sensor 2 rail on -> PG valid -> sensor bus connected.
     */
    return hal->gpio_write(hal->ctx, NODE_SIGNAL_SPST_4_INH, false)
               ? NODE_OK
               : NODE_ERR_IO;
}

node_status_t gas_module_release_managed(node_hal_t *hal,
                                         power_manager_claim_t *claim)
{
    if (hal == NULL || claim == NULL || claim->manager == NULL ||
        claim->manager->hal != hal) {
        return NODE_ERR_INVALID;
    }
    return power_manager_write_claimed_signal(
               claim->manager, claim, NODE_SIGNAL_SPST_4_INH, false);
}

static node_status_t poll_modbus(node_hal_t *hal,
                                  const gas_module_config_t *config,
                                  gas_module_reading_t *reading)
{
    if (config->register_address != HUASHENKE_MODBUS_REGISTER_START ||
        config->register_count != HUASHENKE_MODBUS_REGISTER_COUNT ||
        config->slave_address == 0u || config->slave_address > 247u ||
        config->timeout_ms == 0u ||
        config->uart_channel >= HUASHENKE_CHANNEL_COUNT ||
        hal->uart_transfer == NULL) {
        return NODE_ERR_INVALID;
    }

    uint8_t request[HUASHENKE_MODBUS_REQUEST_BYTES] = {
        config->slave_address,
        HUASHENKE_MODBUS_FUNCTION_READ_HOLDING,
        (uint8_t)(config->register_address >> 8u),
        (uint8_t)config->register_address,
        (uint8_t)(config->register_count >> 8u),
        (uint8_t)config->register_count,
        0u,
        0u
    };
    uint16_t request_crc = crc16_modbus(request, 6u);
    request[6] = (uint8_t)request_crc;
    request[7] = (uint8_t)(request_crc >> 8u);

    uint8_t response[HUASHENKE_MODBUS_RESPONSE_BYTES] = {0};
    size_t response_length = 0u;
    if (hal->uart_transfer(hal->ctx, NODE_UART_SENSOR_2, request,
                           sizeof(request),
                           response, sizeof(response), &response_length,
                           config->timeout_ms) != 0) {
        return NODE_ERR_IO;
    }
    size_t expected_length =
        5u + (size_t)HUASHENKE_MODBUS_REGISTER_COUNT * 2u;
    if (response_length < 5u || response_length > sizeof(response)) {
        return NODE_ERR_IO;
    }

    uint16_t received_crc = (uint16_t)response[response_length - 2u] |
                            ((uint16_t)response[response_length - 1u] << 8u);
    if (crc16_modbus(response, response_length - 2u) != received_crc) {
        return NODE_ERR_CRC;
    }
    if (response[0] != config->slave_address ||
        (response[1] & 0x80u) != 0u) {
        return NODE_ERR_IO;
    }
    if (response_length != expected_length ||
        response[1] != HUASHENKE_MODBUS_FUNCTION_READ_HOLDING ||
        response[2] != (uint8_t)(HUASHENKE_MODBUS_REGISTER_COUNT * 2u)) {
        return NODE_ERR_IO;
    }

    uint16_t registers[HUASHENKE_MODBUS_REGISTER_COUNT];
    for (size_t index = 0u; index < HUASHENKE_MODBUS_REGISTER_COUNT; ++index) {
        registers[index] = get_be16(&response[3u + index * 2u]);
    }

    uint16_t format = registers[0];
    uint8_t unit_code = (uint8_t)((format >> 12u) & 0x0Fu);
    uint8_t decimal_places = 0u;
    if (!unit_code_is_valid(unit_code) ||
        !decode_decimal_places((uint8_t)((format >> 8u) & 0x0Fu),
                               &decimal_places)) {
        return NODE_ERR_INVALID;
    }
    float divisor = decimal_scale(decimal_places);

    reading->format = format;
    reading->unit_code = unit_code;
    reading->decimal_places = decimal_places;
    reading->concentration_raw = registers[1];
    reading->concentration = (float)registers[1] / divisor;
    reading->low_alarm_raw = registers[2];
    reading->high_alarm_raw = registers[3];
    reading->full_scale_raw = registers[4];
    reading->status = (uint8_t)(registers[5] & 0x00FFu);
    reading->realtime_ad = registers[6];
    reading->temperature_c = ((float)registers[7] - 500.0f) / 10.0f;
    reading->gas_type = (uint8_t)(registers[8] >> 8u);
    reading->humidity_pct = (float)registers[9] / 10.0f;

    uint8_t expected_type = 0u;
    if (expected_gas_type(config->gas_id, &expected_type) &&
        reading->gas_type != expected_type) {
        return NODE_ERR_IO;
    }

    /*
     * The legacy telemetry path is ppm-only. A NORMAL status in another unit
     * must not be silently presented as a valid ppm measurement.
     */
    reading->concentration_ppm = 0.0f;
    reading->gas_id = (uint8_t)config->gas_id;
    reading->valid = reading->status == HUASHENKE_STATUS_NORMAL &&
                     reading->unit_code == HUASHENKE_UNIT_PPM;
    if (!reading->valid) {
        return NODE_ERR_STATE;
    }
    reading->concentration_ppm = reading->concentration;
    return NODE_OK;
}

static node_status_t gas_module_poll_with_writer(
    node_hal_t *hal,
    const gas_module_config_t *config,
    gas_module_reading_t *reading,
    gas_gpio_write_fn_t gpio_write,
    void *gpio_context)
{
    if (hal == NULL || reading == NULL || gpio_write == NULL) {
        return NODE_ERR_INVALID;
    }
    memset(reading, 0, sizeof(*reading));
    if (config == NULL) {
        node_status_t deselect_status =
            gas_module_deselect_with_writer(gpio_write, gpio_context);
        return deselect_status != NODE_OK ? deselect_status : NODE_ERR_INVALID;
    }
    if (!config->validated_from_manual ||
        config->protocol == NODE_GAS_PROTOCOL_UNCONFIRMED) {
        node_status_t deselect_status =
            gas_module_deselect_with_writer(gpio_write, gpio_context);
        return deselect_status != NODE_OK
                   ? deselect_status
                   : NODE_ERR_NOT_CONFIGURED;
    }
    if (configure_huashenke_uart(hal) != NODE_OK) {
        (void)gas_module_deselect_with_writer(gpio_write, gpio_context);
        return NODE_ERR_IO;
    }

    /*
     * Selection and power sequencing are deliberately outside this driver.
     * The caller must have already completed:
     *   INH=1 -> A/B -> Sensor 2 power -> PG -> bus release -> INH=0.
     * This function only performs the UART transaction and isolates U15 again
     * before returning.
     */
    if (config->protocol == NODE_GAS_PROTOCOL_MODBUS_RTU) {
        node_status_t status = poll_modbus(hal, config, reading);
        /*
         * The UART path is shared by four physically powered modules. Once a
         * transaction ends, isolate it even if the caller later forgets to
         * power down the whole Sensor 2 domain.
         */
        node_status_t deselect_status =
            gas_module_deselect_with_writer(gpio_write, gpio_context);
        if (deselect_status != NODE_OK) {
            return deselect_status;
        }
        return status;
    }
    node_status_t deselect_status =
        gas_module_deselect_with_writer(gpio_write, gpio_context);
    return deselect_status != NODE_OK ? deselect_status
                                      : NODE_ERR_NOT_CONFIGURED;
}

node_status_t gas_module_poll_raw(node_hal_t *hal,
                                  const gas_module_config_t *config,
                                  gas_module_reading_t *reading)
{
    if (hal == NULL || hal->gpio_write == NULL) {
        return NODE_ERR_INVALID;
    }
    return gas_module_poll_with_writer(hal, config, reading, hal->gpio_write,
                                       hal->ctx);
}

node_status_t gas_module_poll_managed(node_hal_t *hal,
                                      power_manager_claim_t *claim,
                                      const gas_module_config_t *config,
                                      gas_module_reading_t *reading)
{
    if (hal == NULL || claim == NULL || claim->manager == NULL ||
        claim->manager->hal != hal ||
        claim->phase != POWER_MANAGER_CLAIM_ENABLED ||
        !claim->power_good_confirmed || !claim->bus_released ||
        !claim->manager->enabled[NODE_DOMAIN_SENSOR_2] ||
        !claim->manager->rail_asserted[NODE_DOMAIN_SENSOR_2] ||
        claim->manager->state_unknown[NODE_DOMAIN_SENSOR_2]) {
        return NODE_ERR_INVALID;
    }
    return gas_module_poll_with_writer(hal, config, reading,
                                       power_manager_gpio_write, claim);
}
