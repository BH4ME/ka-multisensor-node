#include "stm32u073_usb_cdc_debug.h"

#include "node_types.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#define CDC_RX_RING_BYTES 256u
#define CDC_TX_RING_BYTES 512u
#define CDC_COMMAND_BYTES 32u
#define CDC_EP0_MPS 64u
#define CDC_DATA_MPS 64u
#define CDC_CMD_MPS 8u
#define CDC_IN_EP 0x81u
#define CDC_OUT_EP 0x01u
#define CDC_CMD_EP 0x82u

#define CDC_CMD_HELP 0x01u
#define CDC_CMD_PING 0x02u
#define CDC_CMD_VERSION 0x04u
#define CDC_CMD_UNKNOWN 0x80u

#define USB_TRACE_MAGIC 0x55434254u
#define USB_TRACE_ISTR_CTR 0x8000u
#define USB_TRACE_ISTR_ERR 0x2000u
#define USB_TRACE_ISTR_WKUP 0x1000u
#define USB_TRACE_ISTR_SUSP 0x0800u
#define USB_TRACE_ISTR_RESET 0x0400u
#define USB_TRACE_ISTR_SOF 0x0200u
#define USB_TRACE_ISTR_ESOF 0x0100u
#define USB_TRACE_ISTR_L1REQ 0x0080u
#define USB_CNTR_ADDR 0x40005C40u
#define USB_ISTR_ADDR 0x40005C44u
#define USB_FNR_ADDR 0x40005C48u
#define USB_DADDR_ADDR 0x40005C4Cu
#define USB_BCDR_ADDR 0x40005C58u
#define USB_CHEP0_ADDR 0x40005C00u
#define USB_CHEP1_ADDR 0x40005C04u

typedef struct {
    PCD_HandleTypeDef *pcd;
    volatile bool configured;
    volatile bool banner_sent;
    volatile bool tx_busy;
    volatile bool ep0_data_in_active;
    volatile bool ep0_data_in_zlp_pending;
    volatile uint16_t ep0_data_in_length;
    volatile uint16_t ep0_data_in_offset;
    volatile uint8_t pending_request;
    volatile uint8_t pending_length;
    volatile uint8_t address_pending;
    volatile uint8_t interface_alt;
    volatile uint8_t command_flags;
    volatile bool command_active;
    volatile uint8_t command_length;
    uint8_t line_coding[7];
    uint8_t ep0_tx[128];
    uint8_t ep0_status_out[1];
    uint8_t tx_buf[CDC_DATA_MPS];
    uint8_t out_buf[CDC_DATA_MPS];
    uint8_t rx_ring[CDC_RX_RING_BYTES];
    uint8_t tx_ring[CDC_TX_RING_BYTES];
    uint8_t command[CDC_COMMAND_BYTES];
    volatile uint16_t rx_head;
    volatile uint16_t rx_tail;
    volatile uint16_t tx_head;
    volatile uint16_t tx_tail;
    volatile uint16_t tx_active_length;
} cdc_debug_t;

typedef struct {
    uint32_t magic;
    uint32_t irq;
    uint32_t reset;
    uint32_t setup;
    uint32_t sof;
    uint32_t suspend;
    uint32_t wakeup;
    uint32_t esof;
    uint32_t ctr;
    uint32_t err;
    uint32_t l1req;
    uint32_t last_istr_before;
    uint32_t last_istr_after;
    uint32_t last_chep0;
    uint32_t last_chep1;
    uint32_t last_cntr;
    uint32_t last_fnr;
    uint32_t last_daddr;
    uint32_t last_bcdr;
    uint32_t last_setup_word0;
    uint32_t last_setup_word1;
    uint32_t last_ep0_tx_length;
    uint32_t last_ep0_tx_requested;
    uint32_t last_ep0_tx_status;
    uint32_t last_ep0_zlp_status;
    uint32_t ep0_stall_count;
    uint32_t ep0_data_in_count;
    uint32_t ep0_status_out_prepare_count;
    uint32_t last_ep0_status_out_status;
} usb_probe_trace_t;

static cdc_debug_t g_cdc = {
    .line_coding = {0x00u, 0xC2u, 0x01u, 0x00u, 0x00u, 0x00u, 0x08u},
};

volatile usb_probe_trace_t usb_probe_trace = {
    .magic = USB_TRACE_MAGIC,
};

static uint32_t usb_reg32(uint32_t address)
{
    return *(volatile uint32_t *)address;
}

static uint32_t usb_critical_enter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void usb_critical_leave(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static uint32_t pack_setup_word(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8u) |
           ((uint32_t)data[2] << 16u) |
           ((uint32_t)data[3] << 24u);
}

static void trace_setup_packet(const uint8_t *setup)
{
    usb_probe_trace.last_setup_word0 = pack_setup_word(&setup[0]);
    usb_probe_trace.last_setup_word1 = pack_setup_word(&setup[4]);
}

static void trace_register_snapshot(uint32_t istr_before, uint32_t istr_after)
{
    usb_probe_trace.last_istr_before = istr_before;
    usb_probe_trace.last_istr_after = istr_after;
    usb_probe_trace.last_chep0 = usb_reg32(USB_CHEP0_ADDR);
    usb_probe_trace.last_chep1 = usb_reg32(USB_CHEP1_ADDR);
    usb_probe_trace.last_cntr = usb_reg32(USB_CNTR_ADDR);
    usb_probe_trace.last_fnr = usb_reg32(USB_FNR_ADDR);
    usb_probe_trace.last_daddr = usb_reg32(USB_DADDR_ADDR);
    usb_probe_trace.last_bcdr = usb_reg32(USB_BCDR_ADDR);
}

static const uint8_t device_descriptor[] = {
    18u, 0x01u, 0x00u, 0x02u, 0x02u, 0x02u, 0x00u, CDC_EP0_MPS,
    0x83u, 0x04u, 0x40u, 0x57u, 0x00u, 0x02u, 1u, 2u, 3u, 1u
};

static const uint8_t config_descriptor[] = {
    9u, 0x02u, 75u, 0u, 2u, 1u, 0u, 0x80u, 25u,
    8u, 0x0Bu, 0u, 2u, 0x02u, 0x02u, 0x01u, 0u,
    9u, 0x04u, 0u, 0u, 1u, 0x02u, 0x02u, 0x01u, 0u,
    5u, 0x24u, 0x00u, 0x10u, 0x01u,
    5u, 0x24u, 0x01u, 0x00u, 1u,
    4u, 0x24u, 0x02u, 0x02u,
    5u, 0x24u, 0x06u, 0u, 1u,
    7u, 0x05u, CDC_CMD_EP, 0x03u, CDC_CMD_MPS, 0u, 16u,
    9u, 0x04u, 1u, 0u, 2u, 0x0Au, 0x00u, 0x00u, 0u,
    7u, 0x05u, CDC_OUT_EP, 0x02u, CDC_DATA_MPS, 0u, 0u,
    7u, 0x05u, CDC_IN_EP, 0x02u, CDC_DATA_MPS, 0u, 0u,
};

static const uint8_t lang_id_descriptor[] = {
    4u, 0x03u, 0x09u, 0x04u,
};

static uint8_t *setup_bytes(PCD_HandleTypeDef *pcd)
{
    return (uint8_t *)pcd->Setup;
}

static uint16_t get_u16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8u);
}

static void rx_push(uint8_t byte)
{
    uint16_t next = (uint16_t)((g_cdc.rx_head + 1u) % CDC_RX_RING_BYTES);
    if (next == g_cdc.rx_tail) {
        return;
    }
    g_cdc.rx_ring[g_cdc.rx_head] = byte;
    g_cdc.rx_head = next;
}

static uint16_t min_u16(uint16_t a, uint16_t b)
{
    return a < b ? a : b;
}

static uint16_t tx_next(uint16_t index)
{
    return (uint16_t)((index + 1u) % CDC_TX_RING_BYTES);
}

static bool tx_is_empty(void)
{
    return g_cdc.tx_head == g_cdc.tx_tail;
}

static uint16_t tx_contiguous_count(void)
{
    if (g_cdc.tx_head >= g_cdc.tx_tail) {
        return (uint16_t)(g_cdc.tx_head - g_cdc.tx_tail);
    }
    return (uint16_t)(CDC_TX_RING_BYTES - g_cdc.tx_tail);
}

static void tx_drop_all(void)
{
    uint32_t primask = usb_critical_enter();
    g_cdc.tx_head = 0u;
    g_cdc.tx_tail = 0u;
    g_cdc.tx_active_length = 0u;
    g_cdc.tx_busy = false;
    usb_critical_leave(primask);
}

static int tx_start(void)
{
    uint32_t primask = usb_critical_enter();
    int result = 0;
    if (!g_cdc.configured || g_cdc.pcd == NULL || g_cdc.tx_busy ||
        tx_is_empty()) {
        goto done;
    }

    uint16_t chunk = tx_contiguous_count();
    if (chunk > sizeof(g_cdc.tx_buf)) {
        chunk = sizeof(g_cdc.tx_buf);
    }
    memcpy(g_cdc.tx_buf, &g_cdc.tx_ring[g_cdc.tx_tail], chunk);
    g_cdc.tx_active_length = chunk;
    g_cdc.tx_busy = true;
    if (HAL_PCD_EP_Transmit(g_cdc.pcd, CDC_IN_EP, g_cdc.tx_buf,
                            chunk) != HAL_OK) {
        g_cdc.tx_active_length = 0u;
        g_cdc.tx_busy = false;
        result = -1;
    }
done:
    usb_critical_leave(primask);
    return result;
}

static int tx_queue(const uint8_t *data, size_t length)
{
    if (data == NULL || length == 0u || !g_cdc.configured) {
        return -1;
    }

    uint32_t primask = usb_critical_enter();
    size_t accepted = 0u;
    if (!g_cdc.configured) {
        usb_critical_leave(primask);
        return -1;
    }
    while (accepted < length) {
        uint16_t next = tx_next(g_cdc.tx_head);
        if (next == g_cdc.tx_tail) {
            break;
        }
        g_cdc.tx_ring[g_cdc.tx_head] = data[accepted++];
        g_cdc.tx_head = next;
    }
    usb_critical_leave(primask);
    if (accepted == 0u) {
        return -1;
    }
    (void)tx_start();
    return (int)accepted;
}

static void tx_queue_string(const char *text)
{
    if (text != NULL) {
        (void)tx_queue((const uint8_t *)text, strlen(text));
    }
}

static HAL_StatusTypeDef ep0_transmit(const uint8_t *data,
                                      uint16_t length,
                                      uint16_t requested)
{
    uint16_t sent = min_u16(length, requested);
    uint16_t first_packet = min_u16(sent, CDC_EP0_MPS);
    if (sent > sizeof(g_cdc.ep0_tx)) {
        sent = sizeof(g_cdc.ep0_tx);
        first_packet = min_u16(sent, CDC_EP0_MPS);
    }
    memmove(g_cdc.ep0_tx, data, sent);
    g_cdc.ep0_data_in_active = false;
    g_cdc.ep0_data_in_length = sent;
    g_cdc.ep0_data_in_offset = 0u;
    g_cdc.ep0_data_in_zlp_pending =
        sent != 0u && (sent % CDC_EP0_MPS) == 0u && requested > sent;
    HAL_StatusTypeDef status = HAL_PCD_EP_Transmit(g_cdc.pcd, 0x80u,
                                                   g_cdc.ep0_tx, first_packet);
    usb_probe_trace.last_ep0_tx_length = sent;
    usb_probe_trace.last_ep0_tx_requested = requested;
    usb_probe_trace.last_ep0_tx_status = (uint32_t)status;
    if (status == HAL_OK) {
        g_cdc.ep0_data_in_active = true;
    } else {
        g_cdc.ep0_data_in_length = 0u;
        g_cdc.ep0_data_in_offset = 0u;
        g_cdc.ep0_data_in_zlp_pending = false;
    }
    return status;
}

static HAL_StatusTypeDef ep0_prepare_status_out(PCD_HandleTypeDef *hpcd)
{
    HAL_StatusTypeDef status =
        HAL_PCD_EP_Receive(hpcd, 0x00u, g_cdc.ep0_status_out, 0u);
    usb_probe_trace.ep0_status_out_prepare_count++;
    usb_probe_trace.last_ep0_status_out_status = (uint32_t)status;
    return status;
}

static HAL_StatusTypeDef ep0_transmit_next_packet(PCD_HandleTypeDef *hpcd)
{
    if (!g_cdc.ep0_data_in_active) {
        return HAL_ERROR;
    }

    if (g_cdc.ep0_data_in_offset < g_cdc.ep0_data_in_length) {
        uint16_t remaining = (uint16_t)(g_cdc.ep0_data_in_length -
                                        g_cdc.ep0_data_in_offset);
        uint16_t packet_length = min_u16(remaining, CDC_EP0_MPS);
        HAL_StatusTypeDef status = HAL_PCD_EP_Transmit(
            hpcd, 0x80u, &g_cdc.ep0_tx[g_cdc.ep0_data_in_offset],
            packet_length);
        if (status != HAL_OK) {
            g_cdc.ep0_data_in_active = false;
        }
        return status;
    }

    if (g_cdc.ep0_data_in_zlp_pending) {
        g_cdc.ep0_data_in_zlp_pending = false;
        HAL_StatusTypeDef status = HAL_PCD_EP_Transmit(
            hpcd, 0x80u, g_cdc.ep0_tx, 0u);
        if (status != HAL_OK) {
            g_cdc.ep0_data_in_active = false;
        }
        return status;
    }

    g_cdc.ep0_data_in_active = false;
    return ep0_prepare_status_out(hpcd);
}

static HAL_StatusTypeDef ep0_zlp(void)
{
    g_cdc.ep0_data_in_active = false;
    g_cdc.ep0_data_in_length = 0u;
    g_cdc.ep0_data_in_offset = 0u;
    g_cdc.ep0_data_in_zlp_pending = false;
    HAL_StatusTypeDef status = HAL_PCD_EP_Transmit(g_cdc.pcd, 0x80u,
                                                   g_cdc.ep0_tx, 0u);
    usb_probe_trace.last_ep0_zlp_status = (uint32_t)status;
    return status;
}

static HAL_StatusTypeDef ep0_stall_in(PCD_HandleTypeDef *hpcd)
{
    usb_probe_trace.ep0_stall_count++;
    return HAL_PCD_EP_SetStall(hpcd, 0x80u);
}

static uint16_t string_descriptor(const char *text)
{
    uint16_t length = 2u;
    g_cdc.ep0_tx[1] = 0x03u;
    while (*text != '\0' && length + 2u <= sizeof(g_cdc.ep0_tx)) {
        g_cdc.ep0_tx[length++] = (uint8_t)*text++;
        g_cdc.ep0_tx[length++] = 0u;
    }
    g_cdc.ep0_tx[0] = (uint8_t)length;
    return length;
}

static void open_data_endpoints(void)
{
    (void)HAL_PCD_EP_Open(g_cdc.pcd, CDC_IN_EP, CDC_DATA_MPS, EP_TYPE_BULK);
    (void)HAL_PCD_EP_Open(g_cdc.pcd, CDC_OUT_EP, CDC_DATA_MPS, EP_TYPE_BULK);
    (void)HAL_PCD_EP_Open(g_cdc.pcd, CDC_CMD_EP, CDC_CMD_MPS, EP_TYPE_INTR);
    (void)HAL_PCD_EP_Receive(g_cdc.pcd, CDC_OUT_EP, g_cdc.out_buf,
                             sizeof(g_cdc.out_buf));
}

static void set_command_flag(uint8_t flag)
{
    g_cdc.command_flags |= flag;
}

static uint8_t take_command_flags(void)
{
    uint32_t primask = usb_critical_enter();
    uint8_t flags = g_cdc.command_flags;
    g_cdc.command_flags = 0u;
    usb_critical_leave(primask);
    return flags;
}

static bool take_banner_pending(void)
{
    uint32_t primask = usb_critical_enter();
    bool pending = g_cdc.configured && !g_cdc.banner_sent;
    if (pending) {
        g_cdc.banner_sent = true;
    }
    usb_critical_leave(primask);
    return pending;
}

static bool command_equals(const char *expected)
{
    size_t expected_length = strlen(expected);
    return expected_length == g_cdc.command_length &&
           memcmp(g_cdc.command, expected, expected_length) == 0;
}

static void complete_command(void)
{
    if (g_cdc.command_length == 0u) {
        return;
    }
    if (command_equals("help")) {
        set_command_flag(CDC_CMD_HELP);
    } else if (command_equals("ping")) {
        set_command_flag(CDC_CMD_PING);
    } else if (command_equals("version")) {
        set_command_flag(CDC_CMD_VERSION);
    } else {
        set_command_flag(CDC_CMD_UNKNOWN);
    }
}

static void console_feed(uint8_t byte)
{
    if (byte == '\r' || byte == '\n') {
        if (g_cdc.command_active) {
            complete_command();
        }
        g_cdc.command_active = false;
        g_cdc.command_length = 0u;
        return;
    }

    if (!g_cdc.command_active) {
        if (byte == '@') {
            g_cdc.command_active = true;
            g_cdc.command_length = 0u;
        }
        return;
    }

    if (byte >= 'A' && byte <= 'Z') {
        byte = (uint8_t)(byte - 'A' + 'a');
    }
    if (byte < ' ' || byte > '~') {
        g_cdc.command_active = false;
        g_cdc.command_length = 0u;
        return;
    }
    if (g_cdc.command_length < sizeof(g_cdc.command)) {
        g_cdc.command[g_cdc.command_length++] = byte;
    } else {
        set_command_flag(CDC_CMD_UNKNOWN);
        g_cdc.command_active = false;
        g_cdc.command_length = 0u;
    }
}

static void send_pending_commands(void)
{
    uint8_t flags = take_command_flags();
    if (flags == 0u) {
        return;
    }
    if ((flags & CDC_CMD_HELP) != 0u) {
        tx_queue_string("USB CDC commands: @help, @ping, @version\r\n");
    }
    if ((flags & CDC_CMD_PING) != 0u) {
        tx_queue_string("pong\r\n");
    }
    if ((flags & CDC_CMD_VERSION) != 0u) {
        tx_queue_string("sensor-node firmware " NODE_RELEASE_VERSION "\r\n");
    }
    if ((flags & CDC_CMD_UNKNOWN) != 0u) {
        tx_queue_string("unknown USB CDC command; type @help\r\n");
    }
}

static void handle_get_descriptor(const uint8_t *setup)
{
    uint8_t descriptor_type = setup[3];
    uint8_t descriptor_index = setup[2];
    uint16_t requested = get_u16(&setup[6]);
    if (descriptor_type == 0x01u) {
        (void)ep0_transmit(device_descriptor, sizeof(device_descriptor),
                           requested);
    } else if (descriptor_type == 0x02u) {
        (void)ep0_transmit(config_descriptor, sizeof(config_descriptor),
                           requested);
    } else if (descriptor_type == 0x03u && descriptor_index == 0u) {
        (void)ep0_transmit(lang_id_descriptor, sizeof(lang_id_descriptor),
                           requested);
    } else if (descriptor_type == 0x03u && descriptor_index == 1u) {
        uint16_t length = string_descriptor("BH4ME");
        (void)ep0_transmit(g_cdc.ep0_tx, length, requested);
    } else if (descriptor_type == 0x03u && descriptor_index == 2u) {
        uint16_t length = string_descriptor("STM32 Virtual ComPort");
        (void)ep0_transmit(g_cdc.ep0_tx, length, requested);
    } else if (descriptor_type == 0x03u && descriptor_index == 3u) {
        uint16_t length = string_descriptor("CDC_ACM001");
        (void)ep0_transmit(g_cdc.ep0_tx, length, requested);
    } else {
        (void)ep0_stall_in(g_cdc.pcd);
    }
}

int stm32u073_usb_cdc_debug_init(PCD_HandleTypeDef *pcd)
{
    if (pcd == NULL || HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) != GPIO_PIN_RESET) {
        return -1;
    }
    g_cdc.pcd = pcd;
    g_cdc.configured = false;
    g_cdc.banner_sent = false;
    g_cdc.tx_busy = false;
    g_cdc.ep0_data_in_active = false;
    g_cdc.ep0_data_in_length = 0u;
    g_cdc.ep0_data_in_offset = 0u;
    g_cdc.ep0_data_in_zlp_pending = false;
    g_cdc.rx_head = 0u;
    g_cdc.rx_tail = 0u;
    tx_drop_all();
    if (HAL_PCD_Start(pcd) != HAL_OK) {
        g_cdc.pcd = NULL;
        return -1;
    }
    return 0;
}

int stm32u073_usb_cdc_disconnect(void)
{
    if (g_cdc.pcd != NULL && HAL_PCD_Stop(g_cdc.pcd) != HAL_OK) {
        return -1;
    }
    g_cdc.configured = false;
    g_cdc.pcd = NULL;
    return 0;
}

void stm32u073_usb_cdc_trace_irq_snapshot(uint32_t istr_before,
                                          uint32_t istr_after)
{
    usb_probe_trace.magic = USB_TRACE_MAGIC;
    usb_probe_trace.irq++;
    if ((istr_before & USB_TRACE_ISTR_SOF) != 0u) {
        usb_probe_trace.sof++;
    }
    if ((istr_before & USB_TRACE_ISTR_SUSP) != 0u) {
        usb_probe_trace.suspend++;
    }
    if ((istr_before & USB_TRACE_ISTR_WKUP) != 0u) {
        usb_probe_trace.wakeup++;
    }
    if ((istr_before & USB_TRACE_ISTR_ESOF) != 0u) {
        usb_probe_trace.esof++;
    }
    if ((istr_before & USB_TRACE_ISTR_CTR) != 0u) {
        usb_probe_trace.ctr++;
    }
    if ((istr_before & USB_TRACE_ISTR_ERR) != 0u) {
        usb_probe_trace.err++;
    }
    if ((istr_before & USB_TRACE_ISTR_L1REQ) != 0u) {
        usb_probe_trace.l1req++;
    }
    trace_register_snapshot(istr_before, istr_after);
}

int stm32u073_usb_cdc_is_configured(void)
{
    return g_cdc.configured ? 1 : 0;
}

int stm32u073_usb_cdc_write(const uint8_t *data, size_t length,
                            uint32_t timeout_ms)
{
    (void)timeout_ms;
    if (g_cdc.pcd == NULL || data == NULL || length == 0u ||
        length > INT32_MAX) {
        return -1;
    }
    return tx_queue(data, length);
}

int stm32u073_usb_cdc_read(uint8_t *data, size_t capacity, size_t *length)
{
    if (length != NULL) {
        *length = 0u;
    }
    if (data == NULL || capacity == 0u) {
        return -1;
    }
    uint32_t primask = usb_critical_enter();
    size_t count = 0u;
    while (count < capacity && g_cdc.rx_tail != g_cdc.rx_head) {
        data[count++] = g_cdc.rx_ring[g_cdc.rx_tail];
        g_cdc.rx_tail = (uint16_t)((g_cdc.rx_tail + 1u) % CDC_RX_RING_BYTES);
    }
    usb_critical_leave(primask);
    if (length != NULL) {
        *length = count;
    }
    return 0;
}

int stm32u073_usb_cdc_printf(const char *format, ...)
{
    if (format == NULL) {
        return -1;
    }
    char buffer[160];
    va_list arguments;
    va_start(arguments, format);
    int written = vsnprintf(buffer, sizeof(buffer), format, arguments);
    va_end(arguments);
    if (written <= 0) {
        return written;
    }
    size_t length = (size_t)written;
    if (length >= sizeof(buffer)) {
        length = sizeof(buffer) - 1u;
    }
    return stm32u073_usb_cdc_write((const uint8_t *)buffer, length, 0u);
}

void stm32u073_usb_cdc_poll(void)
{
    if (!g_cdc.configured) {
        return;
    }
    if (take_banner_pending()) {
        tx_queue_string("\r\nsensor-node USB CDC ready " NODE_RELEASE_VERSION
                        " board=" NODE_BOARD_VERSION "\r\n");
        tx_queue_string("Type @help, @ping, or @version. Binary debug protocol is active.\r\n");
    }
    send_pending_commands();
    (void)tx_start();
}

void HAL_PCD_ResetCallback(PCD_HandleTypeDef *hpcd)
{
    if (hpcd != g_cdc.pcd) {
        return;
    }
    usb_probe_trace.reset++;
    g_cdc.configured = false;
    g_cdc.banner_sent = false;
    g_cdc.tx_busy = false;
    g_cdc.ep0_data_in_active = false;
    g_cdc.ep0_data_in_length = 0u;
    g_cdc.ep0_data_in_offset = 0u;
    g_cdc.ep0_data_in_zlp_pending = false;
    g_cdc.rx_head = 0u;
    g_cdc.rx_tail = 0u;
    g_cdc.command_flags = 0u;
    g_cdc.command_active = 0u;
    g_cdc.command_length = 0u;
    g_cdc.pending_request = 0u;
    g_cdc.pending_length = 0u;
    g_cdc.address_pending = 0u;
    g_cdc.interface_alt = 0u;
    tx_drop_all();
    (void)HAL_PCD_EP_Open(hpcd, 0x00u, CDC_EP0_MPS, EP_TYPE_CTRL);
    (void)HAL_PCD_EP_Open(hpcd, 0x80u, CDC_EP0_MPS, EP_TYPE_CTRL);
}

void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *hpcd)
{
    if (hpcd != g_cdc.pcd) {
        return;
    }
    usb_probe_trace.setup++;
    uint8_t *setup = setup_bytes(hpcd);
    trace_setup_packet(setup);
    uint8_t request_type = setup[0];
    uint8_t request = setup[1];
    uint16_t value = get_u16(&setup[2]);
    uint16_t length = get_u16(&setup[6]);

    if ((request_type & 0x60u) == 0x00u) {
        if (request == 0x06u) {
            handle_get_descriptor(setup);
        } else if (request == 0x05u) {
            g_cdc.address_pending = (uint8_t)value;
            (void)ep0_zlp();
        } else if (request == 0x09u) {
            g_cdc.configured = (value & 0xFFu) != 0u;
            if (g_cdc.configured) {
                open_data_endpoints();
            } else {
                g_cdc.banner_sent = false;
                tx_drop_all();
            }
            (void)ep0_zlp();
        } else if (request == 0x08u) {
            g_cdc.ep0_tx[0] = g_cdc.configured ? 1u : 0u;
            (void)ep0_transmit(g_cdc.ep0_tx, 1u, length);
        } else if (request == 0x00u) {
            g_cdc.ep0_tx[0] = 0u;
            g_cdc.ep0_tx[1] = 0u;
            (void)ep0_transmit(g_cdc.ep0_tx, 2u, length);
        } else if (request == 0x0Au) {
            g_cdc.ep0_tx[0] = g_cdc.interface_alt;
            (void)ep0_transmit(g_cdc.ep0_tx, 1u, length);
        } else if (request == 0x0Bu) {
            g_cdc.interface_alt = (uint8_t)value;
            (void)ep0_zlp();
        } else {
            (void)ep0_stall_in(hpcd);
        }
    } else if ((request_type & 0x60u) == 0x20u) {
        if (request == 0x21u && (request_type & 0x80u) != 0u) {
            (void)ep0_transmit(g_cdc.line_coding,
                               sizeof(g_cdc.line_coding), length);
        } else if (request == 0x20u && (request_type & 0x80u) == 0u) {
            g_cdc.pending_request = request;
            g_cdc.pending_length = (uint8_t)length;
            (void)HAL_PCD_EP_Receive(hpcd, 0x00u, g_cdc.line_coding,
                                     sizeof(g_cdc.line_coding));
        } else if (request == 0x22u) {
            (void)ep0_zlp();
        } else {
            (void)ep0_stall_in(hpcd);
        }
    } else {
        (void)ep0_stall_in(hpcd);
    }
}

void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    if (hpcd != g_cdc.pcd) {
        return;
    }
    if (epnum == 0u) {
        g_cdc.ep0_data_in_active = false;
        g_cdc.ep0_data_in_length = 0u;
        g_cdc.ep0_data_in_offset = 0u;
        g_cdc.ep0_data_in_zlp_pending = false;
        if (g_cdc.pending_request == 0x20u &&
            g_cdc.pending_length == sizeof(g_cdc.line_coding)) {
            g_cdc.pending_request = 0u;
            g_cdc.pending_length = 0u;
            (void)ep0_zlp();
        }
        return;
    }
    if (epnum == (CDC_OUT_EP & 0x0Fu)) {
        uint32_t count = HAL_PCD_EP_GetRxCount(hpcd, CDC_OUT_EP);
        if (count > sizeof(g_cdc.out_buf)) {
            count = sizeof(g_cdc.out_buf);
        }
        for (uint32_t index = 0u; index < count; ++index) {
            rx_push(g_cdc.out_buf[index]);
            console_feed(g_cdc.out_buf[index]);
        }
        (void)HAL_PCD_EP_Receive(hpcd, CDC_OUT_EP, g_cdc.out_buf,
                                 sizeof(g_cdc.out_buf));
    }
}

void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    if (hpcd != g_cdc.pcd) {
        return;
    }
    if (epnum == 0u) {
        usb_probe_trace.ep0_data_in_count++;
        if (g_cdc.address_pending != 0u) {
            (void)HAL_PCD_SetAddress(hpcd, g_cdc.address_pending);
            g_cdc.address_pending = 0u;
        } else if (g_cdc.ep0_data_in_active) {
            uint32_t completed = hpcd->IN_ep[0].xfer_count;
            uint16_t remaining = (uint16_t)(g_cdc.ep0_data_in_length -
                                            g_cdc.ep0_data_in_offset);
            if (completed > remaining) {
                completed = remaining;
            }
            g_cdc.ep0_data_in_offset = (uint16_t)(
                g_cdc.ep0_data_in_offset + completed);
            (void)ep0_transmit_next_packet(hpcd);
        }
    } else if (epnum == (CDC_IN_EP & 0x0Fu)) {
        uint32_t primask = usb_critical_enter();
        g_cdc.tx_tail = (uint16_t)((g_cdc.tx_tail + g_cdc.tx_active_length) %
                                   CDC_TX_RING_BYTES);
        g_cdc.tx_active_length = 0u;
        g_cdc.tx_busy = false;
        usb_critical_leave(primask);
        (void)tx_start();
    }
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    if (ptr == NULL || len <= 0) {
        return 0;
    }
    return stm32u073_usb_cdc_write((const uint8_t *)ptr, (size_t)len, 0u);
}

int _read(int file, char *ptr, int len)
{
    (void)file;
    if (ptr == NULL || len <= 0) {
        return 0;
    }
    size_t length = 0u;
    if (stm32u073_usb_cdc_read((uint8_t *)ptr, (size_t)len, &length) != 0) {
        return -1;
    }
    return (int)length;
}

int _close(int file)
{
    (void)file;
    return -1;
}

int _lseek(int file, int ptr, int dir)
{
    (void)file;
    (void)ptr;
    (void)dir;
    return 0;
}

int _isatty(int file)
{
    (void)file;
    return 1;
}

int _fstat(int file, struct stat *st)
{
    (void)file;
    if (st != NULL) {
        st->st_mode = S_IFCHR;
    }
    return 0;
}
