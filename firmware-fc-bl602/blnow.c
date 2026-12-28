#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <string.h>

#include <wifi_mgmr_ext.h>
#include <bl_wifi.h>
#include "blnow.h"

/* Standard ESP-NOW 802.11 Action frame offsets (unencrypted v1.0) */
#define ESPNOW_MAC_HDR_LEN     24
#define ESPNOW_ACTION_HDR_LEN  8   /* Cat(1) + OUI(3) + Random(4) */
#define ESPNOW_VENDOR_HDR_LEN  7   /* ElemID(1) + Len(1) + OUI(3) + Type(1) + Ver(1) */
#define ESPNOW_TOTAL_HDR_LEN   (ESPNOW_MAC_HDR_LEN + ESPNOW_ACTION_HDR_LEN + ESPNOW_VENDOR_HDR_LEN)
#define RC_DATA_TYPE           0x01

static uint8_t g_my_mac[6] = {0};
static uint8_t g_channel = 1;
static uint16_t g_seq = 0;
static volatile uint32_t g_tx_count = 0;
static volatile uint32_t g_rx_count = 0;
static volatile uint32_t g_sniffer_all_count = 0;
static volatile uint32_t g_rc_valid_count = 0;
static volatile uint32_t g_rc_invalid_count = 0;
static blnow_rx_cb_t g_rx_cb = NULL;
static bool g_fast_rc_mode = false;
static SemaphoreHandle_t g_tx_mutex = NULL;

/* Lock-free double-buffered sequence-guarded RC mailbox (no heap, no blocking, no printf) */
static blnow_rc_snapshot_t g_rc_slots[2];
static volatile uint32_t g_rc_write_seq = 0; /* Even = idle, odd = write in progress */

/* Persistent TX buffer because wifi_mgmr_raw_80211_send dispatches pointer asynchronously */
static uint8_t g_tx_frame[ESPNOW_TOTAL_HDR_LEN + BLNOW_MAX_PAYLOAD];

static inline bool blnow_validate_rc14(const uint8_t *p)
{
    if (p[0] != RC_DATA_TYPE) {
        return false;
    }
    uint8_t csum = 0;
    for (uint8_t i = 0; i < 13; ++i) {
        csum ^= p[i];
    }
    if (csum != p[13]) {
        return false;
    }
    const uint16_t ch1 = (uint16_t)p[1] | ((uint16_t)p[2] << 8);
    const uint16_t ch2 = (uint16_t)p[3] | ((uint16_t)p[4] << 8);
    const uint16_t ch3 = (uint16_t)p[5] | ((uint16_t)p[6] << 8);
    const uint16_t ch4 = (uint16_t)p[7] | ((uint16_t)p[8] << 8);
    if (ch1 < 1000 || ch1 > 2000 || ch2 < 1000 || ch2 > 2000 ||
        ch3 < 1000 || ch3 > 2000 || ch4 < 1000 || ch4 > 2000) {
        return false;
    }
    for (uint8_t i = 9; i < 13; ++i) {
        const int8_t aux = (int8_t)p[i];
        if (aux < -100 || aux > 100) {
            return false;
        }
    }
    return true;
}

/* Hardened sniffer callback: ZERO logging, ZERO heap, minimal fast-reject path */
static void blnow_sniffer_cb(void *env, uint8_t *pkt, int len, bl_rx_info_t *info)
{
    (void)env;
    g_sniffer_all_count++;

    if (!pkt || len < ESPNOW_TOTAL_HDR_LEN) {
        return;
    }

    /* Fast-reject: 802.11 Mgmt Action frame (fc0 == 0xD0 -> type=0, subtype=0xD) */
    if ((pkt[0] & 0xFC) != 0xD0) {
        return;
    }

    /* Ignore self-transmitted frames */
    const uint8_t *src_mac = pkt + 10;
    if (memcmp(src_mac, g_my_mac, 6) == 0) {
        return;
    }

    /* Vendor Action Category 0x7F + Espressif OUI 18:FE:34 */
    if (pkt[24] != 0x7F || pkt[25] != 0x18 || pkt[26] != 0xFE || pkt[27] != 0x34) {
        return;
    }

    /* Vendor-Specific IE: 0xDD, len, 18:FE:34, type=0x04 (ESP-NOW) */
    if (pkt[32] != 0xDD || pkt[34] != 0x18 || pkt[35] != 0xFE ||
        pkt[36] != 0x34 || pkt[37] != 0x04) {
        return;
    }

    const uint8_t ie_len = pkt[33];
    if (ie_len < 5) {
        return;
    }
    const uint8_t payload_len = (uint8_t)(ie_len - 5);
    if (ESPNOW_TOTAL_HDR_LEN + payload_len > len) {
        return;
    }

    const uint8_t *payload = pkt + ESPNOW_TOTAL_HDR_LEN;
    const int8_t rssi = info ? info->rssi : 0;
    g_rx_count++;

    if (g_fast_rc_mode) {
        if (payload_len != BLNOW_RC_FRAME_LEN || !blnow_validate_rc14(payload)) {
            g_rc_invalid_count++;
            return;
        }
        /* Lock-free double-buffered write with odd/even sequence guard */
        const uint32_t next_seq = g_rc_write_seq + 1; /* Odd: writing */
        const uint32_t slot = (next_seq >> 1) & 1U;
        g_rc_write_seq = next_seq;
        __asm volatile("" ::: "memory");
        memcpy(g_rc_slots[slot].data, payload, BLNOW_RC_FRAME_LEN);
        memcpy(g_rc_slots[slot].src_mac, src_mac, 6);
        g_rc_slots[slot].rssi = rssi;
        g_rc_slots[slot].seq = g_rc_valid_count + 1;
        __asm volatile("" ::: "memory");
        g_rc_write_seq = next_seq + 1; /* Even: committed */
        g_rc_valid_count++;
        return;
    }

    if (g_rx_cb) {
        g_rx_cb(src_mac, rssi, payload, payload_len);
    }
}

void blnow_register_rc_filter(void)
{
    g_fast_rc_mode = true;
}

bool blnow_read_latest_rc(blnow_rc_snapshot_t *out)
{
    if (!out) {
        return false;
    }
    for (int tries = 0; tries < 4; ++tries) {
        const uint32_t s1 = g_rc_write_seq;
        if (s1 == 0 || (s1 & 1U)) {
            continue;
        }
        const uint32_t slot = ((s1 - 1U) >> 1) & 1U;
        blnow_rc_snapshot_t tmp = g_rc_slots[slot];
        __asm volatile("" ::: "memory");
        if (g_rc_write_seq == s1) {
            *out = tmp;
            return true;
        }
    }
    return false;
}

void blnow_reset_stats(void)
{
    g_tx_count = 0;
    g_rx_count = 0;
    g_sniffer_all_count = 0;
    g_rc_valid_count = 0;
    g_rc_invalid_count = 0;
}

int blnow_init(uint8_t channel, blnow_rx_cb_t cb)
{
    if (channel < 1 || channel > 14) {
        channel = 1;
    }
    g_channel = channel;
    g_rx_cb = cb;

    if (!g_tx_mutex) {
        g_tx_mutex = xSemaphoreCreateMutex();
    }

    wifi_mgmr_sta_mac_get(g_my_mac);
    wifi_mgmr_sniffer_enable();
    wifi_mgmr_channel_set(g_channel, 0);

    /* Lock TX rate to 802.11b 1 Mbps DSSS (0x0600) for maximum range */
    wifi_mgmr_rate_config(0x0600);
    wifi_mgmr_sniffer_register(NULL, blnow_sniffer_cb);

    return 0;
}

int blnow_set_channel(uint8_t channel)
{
    if (channel < 1 || channel > 14) {
        return -1;
    }
    g_channel = channel;
    return wifi_mgmr_channel_set(g_channel, 0);
}

uint8_t blnow_get_channel(void)
{
    return g_channel;
}

void blnow_get_mac(uint8_t mac[6])
{
    memcpy(mac, g_my_mac, 6);
}

int blnow_send(const uint8_t dst_mac[6], const uint8_t *data, uint8_t len)
{
    if (!data || len == 0 || len > BLNOW_MAX_PAYLOAD) {
        return -1;
    }
    if (g_tx_mutex) {
        xSemaphoreTake(g_tx_mutex, portMAX_DELAY);
    }

    /* 1. 802.11 Management Action Header (24 bytes) */
    g_tx_frame[0] = 0xD0;
    g_tx_frame[1] = 0x00;
    g_tx_frame[2] = 0x00;
    g_tx_frame[3] = 0x00;
    memcpy(&g_tx_frame[4], dst_mac, 6);
    memcpy(&g_tx_frame[10], g_my_mac, 6);
    memset(&g_tx_frame[16], 0xFF, 6);
    g_tx_frame[22] = (uint8_t)((g_seq << 4) & 0xFF);
    g_tx_frame[23] = (uint8_t)(((g_seq << 4) >> 8) & 0xFF);
    g_seq++;

    /* 2. Vendor Action Header (8 bytes) */
    g_tx_frame[24] = 0x7F;
    g_tx_frame[25] = 0x18;
    g_tx_frame[26] = 0xFE;
    g_tx_frame[27] = 0x34;
    g_tx_frame[28] = (uint8_t)(g_seq & 0xFF);
    g_tx_frame[29] = (uint8_t)((g_seq >> 8) & 0xFF);
    g_tx_frame[30] = 0xA5;
    g_tx_frame[31] = 0x5A;

    /* 3. Vendor-Specific Element (7 bytes + payload) */
    g_tx_frame[32] = 0xDD;
    g_tx_frame[33] = (uint8_t)(5 + len);
    g_tx_frame[34] = 0x18;
    g_tx_frame[35] = 0xFE;
    g_tx_frame[36] = 0x34;
    g_tx_frame[37] = 0x04;
    g_tx_frame[38] = 0x01;

    memcpy(&g_tx_frame[ESPNOW_TOTAL_HDR_LEN], data, len);

    const int total_len = ESPNOW_TOTAL_HDR_LEN + len;
    const int ret = wifi_mgmr_raw_80211_send(g_tx_frame, total_len);
    vTaskDelay(pdMS_TO_TICKS(5));
    if (ret == 0) {
        g_tx_count++;
    }

    if (g_tx_mutex) {
        xSemaphoreGive(g_tx_mutex);
    }
    return ret;
}

void blnow_get_stats(uint32_t *tx_cnt, uint32_t *rx_cnt)
{
    if (tx_cnt) *tx_cnt = g_tx_count;
    if (rx_cnt) *rx_cnt = g_rx_count;
}

void blnow_get_rx_stats(uint32_t *sniffer_cnt, uint32_t *raw_espnow_cnt,
                        uint32_t *valid_rc_cnt, uint32_t *invalid_rc_cnt)
{
    if (sniffer_cnt) *sniffer_cnt = g_sniffer_all_count;
    if (raw_espnow_cnt) *raw_espnow_cnt = g_rx_count;
    if (valid_rc_cnt) *valid_rc_cnt = g_rc_valid_count;
    if (invalid_rc_cnt) *invalid_rc_cnt = g_rc_invalid_count;
}

void blnow_inject_for_test(uint8_t *pkt, int len, int8_t rssi)
{
    bl_rx_info_t info;
    info.rssi = rssi;
    info.leg_rate = 0;
    info.format_mod = 0;
    blnow_sniffer_cb(NULL, pkt, len, &info);
}
