#ifndef __BLNOW_H__
#define __BLNOW_H__

#include <stdint.h>
#include <stdbool.h>

#define BLNOW_MAX_PAYLOAD 250
#define BLNOW_RC_FRAME_LEN 14

typedef void (*blnow_rx_cb_t)(const uint8_t src_mac[6], int8_t rssi, const uint8_t *data, uint8_t len);

/* Lock-free snapshot of the latest valid 14-byte RC frame */
typedef struct {
    uint8_t data[BLNOW_RC_FRAME_LEN];
    uint8_t src_mac[6];
    int8_t rssi;
    uint32_t seq;
} blnow_rc_snapshot_t;

int blnow_init(uint8_t channel, blnow_rx_cb_t cb);
void blnow_register_rc_filter(void);
bool blnow_read_latest_rc(blnow_rc_snapshot_t *out);
void blnow_reset_stats(void);
int blnow_set_channel(uint8_t channel);
uint8_t blnow_get_channel(void);
void blnow_get_mac(uint8_t mac[6]);
int blnow_send(const uint8_t dst_mac[6], const uint8_t *data, uint8_t len);
void blnow_get_stats(uint32_t *tx_cnt, uint32_t *rx_cnt);
void blnow_get_rx_stats(uint32_t *sniffer_cnt, uint32_t *raw_espnow_cnt,
                        uint32_t *valid_rc_cnt, uint32_t *invalid_rc_cnt);
/* Invoke the exact sniffer callback path (used by synthetic preemption stress test) */
void blnow_inject_for_test(uint8_t *pkt, int len, int8_t rssi);

#endif
