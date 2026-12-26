#ifndef ESP32_FOURBOARD_FC_LINK_H
#define ESP32_FOURBOARD_FC_LINK_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

enum FcLane {
    FC_LANE_GP1      = 0,  /* G <-> P1: boot, input, output, drive ack, terminal */
    FC_LANE_GP2_BOOT = 1,  /* G <-> P2: boot request/reply (69 B) */
    FC_LANE_GP2_DATA = 2,  /* G <-> P2: permit, query, refill frags, drive share, status, result */
    FC_LANE_P1P2     = 3,  /* P1 <-> P2: full-duplex swap (boot, suffix, truncation, ready) */
    FC_LANE_COUNT    = 4
};

#define FC_MSG_MAX 600U

typedef struct {
    uint32_t tx_frames[3];
    uint32_t rx_frames[3];
    uint32_t retries[3];
    uint32_t mac_fail[3];
    uint32_t dup_rx[3];
    uint32_t gap_rx[3];
    uint32_t ack_only[3];
    uint32_t ack_carried[3];
    uint32_t queue_drop[3];
    uint32_t refill_batches;
    uint32_t bundles;
    uint32_t mac_max_us[3];
    uint32_t ack_max_us[3];
    uint32_t queue_max_us[3];
    uint32_t dispatch_max_us[3];
    uint32_t session_id;
    uint32_t online;
    uint32_t fault;
    uint32_t channel;
    uint32_t tx_power;
    uint32_t rate_id;
    uint32_t heard_mask;
    uint32_t ready_mask;
} FcRadioStats;

uint32_t fc_now_us(void);
uint32_t fc_now_ms(void);
uint32_t fc_boot_epoch(void);
void fc_ctrl_wake(void);
void fc_ctrl_wake_isr(void);

int fc_radio_send(unsigned lane, const uint8_t *data, unsigned len, unsigned urgent);
int fc_radio_recv(unsigned lane, uint8_t *out, unsigned cap, unsigned *out_len);
void fc_radio_flush(unsigned lane);
int fc_radio_online(void);
unsigned fc_radio_fault_code(void);
void fc_radio_fail(unsigned code);

void fc_control_init(uint32_t epoch);
int  fc_control_step(void);
void fc_control_stop(void);
void fc_control_status(char *buf, size_t cap);

#ifdef __cplusplus
}
#endif
#endif
