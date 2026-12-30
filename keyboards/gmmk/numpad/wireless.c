// SPDX-License-Identifier: GPL-2.0-or-later
//
// Bluetooth driver for the GMMK Numpad's on-board radio module (text AT commands over UART1).
//
// - three host slots (AT+KEYBOARD=n), pairing, reconnecting, deep sleep
// - key reports over Bluetooth with acknowledgment and retry
// - battery level reports
// - battery monitor (level thresholds, brightness cap, shutdown) and the host-key feedback LEDs
// - automatic recovery: filler frame, wake pulse, hardware reset of the radio

#include QMK_KEYBOARD_H
#include "wireless.h"
#include "uart.h"
#include "analog.h"
#include <hal.h>

// The GMMK radio is connected to UART1 (ChibiOS SD1). The board can override
// this if the radio is moved to another serial driver.
#ifndef RADIO_UART_DRIVER
#    define RADIO_UART_DRIVER SD1
#endif

/* ---- timing ---- */
#define RADIO_BAUD 115200
#define RADIO_BOOT_MS 1500         // after power-up or reset, on USB
#define RADIO_BOOT_BATTERY_MS 3000 // on battery: give the module more time
#define RADIO_POLL_MS 1000         // AT+CONN? / AT+LEDPAGE? every second
#define RADIO_BATTERY_MS 5000      // battery report interval
#define INPUT_DEBOUNCE_MS 100
#define CONNECT_WINDOW_MS 15000    // connect / stay discoverable this long, then deep sleep
#define CONNECT_FIRST_MS 6000      // slot of unknown state (nothing saved): reconnect this long, then start pairing
#define STEP_SETTLE_MS 300
#ifndef SLOT_REPLY_TIMEOUT_MS
#    define SLOT_REPLY_TIMEOUT_MS 1200 // after AT+KEYBOARD=n the module restarts: send nothing for this long
#endif
#define SLOT_PING_TIMEOUT_MS (SLOT_REPLY_TIMEOUT_MS + 1500) // then a wake pulse and pings, then a radio reset
#define DISCONN_EVENT_TIMEOUT_MS 2000                       // wait this long for +EVENT:0008 after AT+DISCONN
#define POST_CONNECT_QUIET_MS 1000                          // send nothing right after a connection is made
#ifndef POST_PAIR_QUIET_MS
#    define POST_PAIR_QUIET_MS 10000 // a freshly paired host is busy bonding and reading services
#endif
#define LOST_HOST_MS 3000 // connection gone this long = start reconnecting
#ifndef HOST_SWITCH_DISCONNECT
#    define HOST_SWITCH_DISCONNECT 1 // 0 = no AT+DISCONN before switching slots
#endif

/* ---- reliability ---- */
#define ACK_TIMEOUT_MS 24       // the stock firmware waits about this long for the module's OK
#define ACK_ATTEMPTS 4          // first send, then (filler + resend) three times
#define RADIO_QUEUE_TIMEOUT_MS 100 // bounded wait for UART output-queue space
#define RADIO_RESET_LOW_MS 1000 // PB14 low for 1 s resets the radio
#define RADIO_SILENCE_MS 10000  // no line from the radio for this long = stuck
#define RADIO_MAX_RESETS 5      // give up after this many resets without any reply

#define KEYQ_SIZE 8
#define KEYQ_MAX_AGE_MS 5000

#ifdef WIRELESS_DEBUG
#    define wl_dbg(...) uprintf(__VA_ARGS__)
static void dbg_cmd(const char *what, const uint8_t *buf, uint16_t len) {
    char    s[17];
    uint8_t n = len < 16 ? len : 16;
    for (uint8_t i = 0; i < n; i++) s[i] = (buf[i] >= 32 && buf[i] < 127) ? buf[i] : '.';
    s[n] = 0;
    uprintf("%s '%s'\n", what, s);
}
#else
#    define wl_dbg(...) \
        do {            \
        } while (0)
#endif

typedef enum { CONN_UNKNOWN, CONN_DISCONNECTED, CONN_DISCOVER, CONN_CONNECTED } conn_state_t;
typedef enum { MODE_STARTUP, MODE_SELECT, MODE_CONNECTING, MODE_PAIRING, MODE_ONLINE, MODE_SLEEPING } wl_mode_t;

extern host_driver_t chibios_driver;

static bool         radio_ready          = false; // UART is up
static bool         radio_off            = false; // shut down for good (critical battery)
static bool         radio_gave_up        = false; // too many failed resets; a key press retries
static bool         resetting            = false;
static bool         radio_stuck          = false; // a command could not be acknowledged
static bool         bt_active            = false;
static conn_state_t conn_state           = CONN_UNKNOWN;
static wl_mode_t    mode                 = MODE_STARTUP;
static uint8_t      host_leds            = 0; // bit 0 = Num Lock
static uint8_t      battery_pct          = 100; // battery monitor's reading, reported to the host
static uint8_t      host                 = 1; // current slot, 1..3
static uint8_t      paired_mask          = 0; // bit n-1 = slot n has been paired
static uint8_t      unknown_mask         = 0; // bit n-1 = nothing saved for slot n: try reconnecting before pairing
static bool         request_pending      = false;
static uint8_t      request_host         = 1;
static bool         request_pair         = false;
static bool         request_force        = false; // explicit pairing: forget the "paired" flag first
static bool         wake_in_progress     = false;
static bool         wake_ready           = false;
static uint8_t      sel_step             = 0;
static bool         sel_pair             = false;
static bool         sel_disconnect       = false;
static uint16_t     sel_wait_ms          = 0;
static uint32_t     sel_t0               = 0;
static uint8_t      reply_before         = 0;
static uint8_t      ping_stage           = 0;
static uint8_t      evt8_before          = 0;
static uint32_t     mode_t0              = 0;
static uint32_t     lost_t0              = 0;
static uint32_t     online_t0            = 0;
static uint16_t     quiet_ms             = POST_CONNECT_QUIET_MS;
static uint8_t      reply_count          = 0; // counts OK and ERROR replies
static uint8_t      evt8_count           = 0; // counts +EVENT:0008
static uint8_t      resets               = 0;
static uint32_t     radio_up_at          = 0;
static uint32_t     reset_timer          = 0;
static uint32_t     last_rx              = 0;
static uint32_t     req_t0               = 0; // start of the current host request (debug timestamps)
static char         rx_line[64];
static uint8_t      rx_n = 0;

typedef struct {
    bool     state;
    bool     last_raw;
    uint32_t t;
} debounced_t;
static debounced_t bt_switch, usb_det;

static void debounce(debounced_t *d, bool raw) {
    if (raw != d->last_raw) {
        d->last_raw = raw;
        d->t        = timer_read32();
    } else if (raw != d->state && timer_elapsed32(d->t) >= INPUT_DEBOUNCE_MS) {
        d->state = raw;
    }
}

static bool     connected(void) { return conn_state == CONN_CONNECTED; }
static uint8_t  slot_bit(uint8_t h) { return 1 << (h - 1); } // host slot 1..3 as a mask bit
static uint16_t radio_boot_ms(void) { return usb_det.state ? RADIO_BOOT_MS : RADIO_BOOT_BATTERY_MS; }

/* ---- radio replies ---- */

// Matches "OK" or one stray byte followed by "OK" (the module sends one after a restart)
static bool line_is(const char *line, const char *word) {
    size_t n = strlen(word), l = strlen(line);
    if (l == n) return strcmp(line, word) == 0;
    return l == n + 1 && strcmp(line + 1, word) == 0;
}

static void handle_line(const char *line) {
    last_rx = timer_read32();
    resets  = 0;
    if (line_is(line, "OK") || line_is(line, "ERROR")) {
        reply_count++;
    } else if (strcmp(line, "+EVENT:0008") == 0) {
        evt8_count++; // the module finished tearing down a link / changing slot
    } else if (strncmp(line, "+CONN:", 6) == 0) {
        if (strncmp(line + 6, "Connected", 9) == 0) conn_state = CONN_CONNECTED;
        else if (strncmp(line + 6, "Discover", 8) == 0) conn_state = CONN_DISCOVER;
        else if (strncmp(line + 6, "Disc", 4) == 0) conn_state = CONN_DISCONNECTED;
    } else if (strcmp(line, "+EVENT:0004") == 0) {
        conn_state = CONN_CONNECTED;
    } else if (strcmp(line, "+EVENT:0002") == 0) {
        conn_state = CONN_DISCOVER;
    } else if (strcmp(line, "+EVENT:0001") == 0) {
        conn_state = CONN_DISCONNECTED; // inferred
    } else if (strncmp(line, "+LEDPAGE:", 9) == 0) {
        uint8_t leds = line[9] & 1;
        if (leds != host_leds) {
            host_leds = leds;
            if (bt_active) led_set(host_leds);
        }
    }
}

static void radio_poll(void) {
    if (!radio_ready) return;
    while (uart_available()) {
        uint8_t c = uart_read();
        if (c == '\n') {
            rx_line[rx_n] = 0;
            wl_dbg("RX +%lu: '%s'\n", (unsigned long)timer_elapsed32(req_t0), rx_line);
            handle_line(rx_line);
            rx_n = 0;
        } else if (c != '\r') {
            if (rx_n < sizeof(rx_line) - 1) rx_line[rx_n++] = (c >= 32 && c < 127) ? c : '.';
            else rx_n = 0;
        }
    }
}

static void radio_flush_rx(void) {
    while (radio_ready && uart_available()) uart_read();
    rx_n = 0;
}

static void radio_flush_uart(void) {
    // sdStop() uses the same locked queue resets. Flushing both queues prevents
    // bytes from a timed-out frame reaching the next radio session.
    osalSysLock();
    oqResetI(&RADIO_UART_DRIVER.oqueue);
    iqResetI(&RADIO_UART_DRIVER.iqueue);
    osalOsRescheduleS();
    osalSysUnlock();
    rx_n = 0;
}

/* ---- nonblocking radio transmission ---- */
#define RADIO_MAX_FRAME_LEN 34

typedef enum { RADIO_TX_IDLE, RADIO_TX_PRE_WAKE, RADIO_TX_WAKE, RADIO_TX_QUEUE, RADIO_TX_DRAIN, RADIO_TX_ACK } radio_tx_state_t;
typedef enum { RADIO_CMD_NORMAL, RADIO_CMD_KEY, RADIO_CMD_WAKE, RADIO_CMD_SHUTDOWN } radio_cmd_kind_t;

typedef struct {
    uint16_t          len;
    uint16_t          pre_wake_ms;
    uint8_t           filler_len;
    uint8_t           attempt;
    uint8_t           reply_before;
    bool              acked;
    bool              retry_after_filler;
    radio_cmd_kind_t  kind;
} radio_active_command_t;

static radio_active_command_t radio_active_command;
static bool                   radio_active_valid = false;
static radio_tx_state_t       radio_tx_state      = RADIO_TX_IDLE;
static uint8_t                radio_command_buf[RADIO_MAX_FRAME_LEN];
static uint8_t                radio_tx_buf[RADIO_MAX_FRAME_LEN];
static uint16_t               radio_tx_len         = 0;
static uint16_t               radio_tx_offset      = 0;
static bool                   radio_tx_filler      = false;
static uint32_t               radio_state_started_at = 0;
static uint32_t               radio_drain_ms         = 0;
static uint32_t               radio_ack_started_at   = 0;
static uint16_t               radio_pending_wake_ms  = 0;

static void radio_key_report_complete(bool success);
static void radio_wake_complete(bool success);
static void battery_shutdown_finish(void);

static bool radio_busy(void) { return radio_active_valid; }

static void radio_begin_frame(const uint8_t *data, uint16_t len, bool filler) {
    if (data != radio_tx_buf) memcpy(radio_tx_buf, data, len);
    radio_tx_len     = len;
    radio_tx_offset  = 0;
    radio_tx_filler  = filler;
    gpio_write_pin_high(RADIO_WAKE_PIN);
    radio_tx_state       = RADIO_TX_WAKE;
    radio_state_started_at = timer_read32();
}

static void radio_begin_command_frame(void) {
    radio_begin_frame(radio_command_buf, radio_active_command.len, false);
}

// Zero bytes as long as the real frame, then CR LF: completes any half-received frame.
static void radio_begin_filler_frame(void) {
    uint8_t frame_len = radio_active_command.filler_len;
    if (frame_len > 32) frame_len = 32;
    memset(radio_tx_buf, 0, frame_len + 2);
    radio_tx_buf[frame_len]     = '\r';
    radio_tx_buf[frame_len + 1] = '\n';
    radio_begin_frame(radio_tx_buf, frame_len + 2, true);
}

static void radio_complete_active(bool success) {
    radio_cmd_kind_t kind  = radio_active_command.kind;
    bool             acked = radio_active_command.acked;

    radio_active_valid = false;
    radio_tx_state       = RADIO_TX_IDLE;
    radio_pending_wake_ms = 0;
    gpio_write_pin_low(RADIO_WAKE_PIN);

    if (!success && acked) radio_stuck = true; // wireless_task will reset the radio

    switch (kind) {
        case RADIO_CMD_KEY: radio_key_report_complete(success); break;
        case RADIO_CMD_WAKE: radio_wake_complete(success); break;
        case RADIO_CMD_SHUTDOWN: battery_shutdown_finish(); break;
        default: break;
    }
}

static bool radio_start_command(const uint8_t *buf, uint16_t len, uint8_t filler_len, bool acked, radio_cmd_kind_t kind) {
    if (!radio_ready || radio_off || resetting || radio_active_valid || len == 0 || len > RADIO_MAX_FRAME_LEN) return false;

    memcpy(radio_command_buf, buf, len);
    radio_active_command.len             = len;
    radio_active_command.filler_len      = filler_len;
    radio_active_command.attempt         = 0;
    radio_active_command.reply_before    = reply_count;
    radio_active_command.acked           = acked;
    radio_active_command.retry_after_filler = false;
    radio_active_command.kind            = kind;
    radio_active_command.pre_wake_ms     = radio_pending_wake_ms;
    radio_pending_wake_ms                = 0;
    radio_active_valid                   = true;

    if (radio_active_command.pre_wake_ms) {
        gpio_write_pin_high(RADIO_WAKE_PIN);
        radio_tx_state         = RADIO_TX_PRE_WAKE;
        radio_state_started_at = timer_read32();
    } else {
        radio_begin_command_frame();
    }
    return true;
}

static bool radio_send(const uint8_t *buf, uint16_t len) {
    return radio_start_command(buf, len, 0, false, RADIO_CMD_NORMAL);
}
#define RADIO_CMD(s) radio_send((const uint8_t *)(s), sizeof(s) - 1)

static bool radio_send_acked_kind(const uint8_t *buf, uint16_t len, uint8_t filler_len, radio_cmd_kind_t kind) {
    return radio_start_command(buf, len, filler_len, true, kind);
}
#define RADIO_CMD_ACKED(s) radio_send_acked_kind((const uint8_t *)(s), sizeof(s) - 1, 0, RADIO_CMD_NORMAL)

// Defer the long wake pulse until the next command can actually be started.
static void radio_wake_pulse(uint16_t ms) {
    if (ms > radio_pending_wake_ms) radio_pending_wake_ms = ms;
}

static void radio_task(void) {
    if (!radio_ready) return;
    radio_poll();
    if (!radio_active_valid) return;

    switch (radio_tx_state) {
        case RADIO_TX_PRE_WAKE:
            if (timer_elapsed32(radio_state_started_at) < radio_active_command.pre_wake_ms) return;
            gpio_write_pin_low(RADIO_WAKE_PIN);
            radio_begin_command_frame();
            return;

        case RADIO_TX_WAKE:
            // One millisecond is the timer granularity; it also gives the radio
            // more than the original 100 us wake/settle interval.
            if (timer_elapsed32(radio_state_started_at) < 1) return;
            if (!radio_tx_filler) radio_active_command.reply_before = reply_count;
            radio_tx_state = RADIO_TX_QUEUE;
            return;

        case RADIO_TX_QUEUE: {
            if (timer_elapsed32(radio_state_started_at) >= RADIO_QUEUE_TIMEOUT_MS) {
                radio_stuck = true;
                radio_complete_active(false);
                return;
            }

            uint16_t remaining = radio_tx_len - radio_tx_offset;
            size_t   written   = sdAsynchronousWrite(&RADIO_UART_DRIVER, radio_tx_buf + radio_tx_offset, remaining);
            radio_tx_offset += written;
            if (radio_tx_offset < radio_tx_len) return;

            // At 115200 baud, 100 us per byte is conservative. Keep the wake
            // pin asserted until the queued frame has had time to leave the
            // UART shifter, without blocking the keyboard main loop. QMK's
            // timer is in milliseconds, so round the microsecond delay up.
            radio_drain_ms         = ((uint32_t)radio_tx_len * 100 + 300 + 999) / 1000;
            radio_state_started_at = timer_read32();
            radio_tx_state         = RADIO_TX_DRAIN;
            return;
        }

        case RADIO_TX_DRAIN:
            if (timer_elapsed32(radio_state_started_at) < radio_drain_ms) return;
            gpio_write_pin_low(RADIO_WAKE_PIN);

            if (radio_tx_filler) {
                if (radio_active_command.retry_after_filler) {
                    radio_active_command.retry_after_filler = false;
                    radio_begin_command_frame();
                } else {
                    radio_complete_active(true);
                }
                return;
            }

            if (!radio_active_command.acked || reply_count != radio_active_command.reply_before) {
                radio_complete_active(true);
                return;
            }
            radio_ack_started_at = timer_read32();
            radio_tx_state       = RADIO_TX_ACK;
            return;

        case RADIO_TX_ACK:
            // Any OK or ERROR reply counts as an answer, as in the stock driver.
            if (reply_count != radio_active_command.reply_before) {
                radio_complete_active(true);
                return;
            }
            if (timer_elapsed32(radio_ack_started_at) < ACK_TIMEOUT_MS) return;

            if (radio_active_command.attempt + 1 < ACK_ATTEMPTS) {
                radio_active_command.attempt++;
                if (radio_active_command.filler_len) {
                    radio_active_command.retry_after_filler = true;
                    radio_begin_filler_frame();
                } else {
                    radio_begin_command_frame();
                }
            } else {
#ifdef WIRELESS_DEBUG
                dbg_cmd("no reply to", radio_command_buf, radio_active_command.len);
#endif
                radio_complete_active(false);
            }
            return;

        case RADIO_TX_IDLE: break;
    }
}

/* ---- key report queue: keys typed while a host is being reached are delivered afterwards ---- */
typedef struct {
    uint8_t  mods;
    uint8_t  keys[6];
    uint32_t t;
} keyq_t;
static keyq_t  keyq[KEYQ_SIZE];
static uint8_t keyq_head     = 0;
static uint8_t keyq_count    = 0;
static bool    keyq_active   = false;
static bool    last_empty    = true; // the host currently sees no keys pressed

static bool report_empty(const report_keyboard_t *r) {
    if (r->mods) return false;
    for (uint8_t i = 0; i < 6; i++) {
        if (r->keys[i]) return false;
    }
    return true;
}

static void keyq_clear(void) {
    keyq_head = keyq_count = 0;
    last_empty             = true;
}

static void keyq_push(const report_keyboard_t *r) {
    if (report_empty(r) && keyq_count == 0 && last_empty) return; // nothing to release
    if (keyq_count == KEYQ_SIZE) {                                 // full: drop the oldest
        keyq_head = (keyq_head + 1) % KEYQ_SIZE;
        keyq_count--;
    }
    keyq_t *e = &keyq[(keyq_head + keyq_count) % KEYQ_SIZE];
    e->mods   = r->mods;
    for (uint8_t i = 0; i < 6; i++) e->keys[i] = r->keys[i];
    e->t = timer_read32();
    keyq_count++;
}

static void radio_key_report_complete(bool success) {
    keyq_active = false;
    if (!success) {
        // Do not leave the host with a pressed key after a failed report. Queue
        // an empty release for delivery after the radio reconnects.
        keyq_clear();
        last_empty = false;
        report_keyboard_t empty = {0};
        keyq_push(&empty);
    }
}

static void keyq_flush(void) {
    if (!connected() || keyq_active || radio_busy() || !keyq_count) return;
    if (timer_elapsed32(online_t0) < quiet_ms) return; // the host is still settling

    if (timer_elapsed32(keyq[keyq_head].t) > KEYQ_MAX_AGE_MS) {
        // Too old to deliver as typed input. Replace it with an empty release,
        // which goes through the same acknowledged queue as a normal report.
        keyq_clear();
        last_empty = false;
        report_keyboard_t empty = {0};
        keyq_push(&empty);
    }

    keyq_t  e   = keyq[keyq_head];
    uint8_t buf[17] = {'A', 'T', '+', 'H', 'I', 'D', '=', 0x01};
    buf[8] = e.mods; // payload: modifiers, then six keycodes
    for (uint8_t i = 0; i < 6; i++) buf[9 + i] = e.keys[i];
    buf[15] = '\r';
    buf[16] = '\n';

    // A report is a full state, so resending it is safe. Remove it from the
    // queue only after the asynchronous command has been accepted.
    if (radio_send_acked_kind(buf, sizeof(buf), sizeof(buf), RADIO_CMD_KEY)) {
        keyq_head = (keyq_head + 1) % KEYQ_SIZE;
        keyq_count--;
        keyq_active = true;
        last_empty  = (e.mods == 0);
        for (uint8_t i = 0; i < 6; i++) {
            if (e.keys[i]) last_empty = false;
        }
    }
}

/* ---- consumer reports ---- */
#define CONSUMER_Q_SIZE 4
static uint16_t consumer_q[CONSUMER_Q_SIZE];
static uint8_t  consumer_q_head  = 0;
static uint8_t  consumer_q_count = 0;

static void consumer_q_clear(void) {
    consumer_q_head = consumer_q_count = 0;
}

static void consumer_q_push(uint16_t usage) {
    if (consumer_q_count == CONSUMER_Q_SIZE) {
        consumer_q_head = (consumer_q_head + 1) % CONSUMER_Q_SIZE;
        consumer_q_count--;
    }
    consumer_q[(consumer_q_head + consumer_q_count) % CONSUMER_Q_SIZE] = usage;
    consumer_q_count++;
}

static void consumer_task(void) {
    if (!connected() || radio_busy() || !consumer_q_count) return;

    uint16_t usage = consumer_q[consumer_q_head];
    uint8_t buf[17] = {'A', 'T', '+', 'H', 'I', 'D', '=', 0x02, 0, 0, 0, 0, 0, 0, 0, '\r', '\n'};
    buf[8] = usage & 0xFF;
    buf[9] = usage >> 8;
    if (radio_send(buf, sizeof(buf))) {
        consumer_q_head = (consumer_q_head + 1) % CONSUMER_Q_SIZE;
        consumer_q_count--;
    }
}

/* ---- Bluetooth host driver ---- */
static uint8_t bt_keyboard_leds(void) { return host_leds; }

static void bt_send_keyboard(report_keyboard_t *report) {
    if (!radio_ready) return;
    // Never transmit from the key-report callback. wireless_task() drains this
    // queue through the nonblocking transmitter.
    keyq_push(report);
}

static void bt_send_extra(report_extra_t *report) {
    if (!radio_ready || !connected() || report->report_id != REPORT_ID_CONSUMER) return;
    consumer_q_push(report->usage);
}

static void bt_send_nkro(report_nkro_t *report) { (void)report; } // 6KRO only on this path
static void bt_send_mouse(report_mouse_t *report) { (void)report; }

static host_driver_t bt_driver = {.keyboard_leds = bt_keyboard_leds, .send_keyboard = bt_send_keyboard, .send_nkro = bt_send_nkro, .send_mouse = bt_send_mouse, .send_extra = bt_send_extra};

// Bluetooth carries the keys when running on battery with the switch on. While a host is being
// reached they are queued, so that the first key presses are not lost.
static bool bt_wanted(void) {
    if (!bt_switch.state || usb_det.state || radio_off || radio_gave_up) return false;
    return connected() || mode == MODE_STARTUP || mode == MODE_CONNECTING || mode == MODE_SLEEPING || (mode == MODE_SELECT && !sel_pair);
}

static void transport_task(void) {
    bool want_bt = bt_wanted();
    if (want_bt == bt_active) return;
    // Do not switch transports while a radio frame is still in flight.
    if (radio_busy()) return;
    bt_active = want_bt;
    clear_keyboard(); // release anything held on the old path
    consumer_q_clear();
    if (!want_bt) keyq_clear();
    // The Bluetooth path carries 6KRO reports only: switch NKRO off while it is in use and give it back on USB.
    // keymap_config is changed in RAM only, so the NKRO setting stored in EEPROM is not touched.
    static bool nkro_before_bt = false;
    if (want_bt) {
        nkro_before_bt     = keymap_config.nkro;
        keymap_config.nkro = false;
    } else {
        keymap_config.nkro = nkro_before_bt;
    }
    host_set_driver(want_bt ? &bt_driver : &chibios_driver);
    if (want_bt) led_set(host_leds);
    clear_keyboard();
}

/* ---- radio reset: PB14 low for 1 s, then high ---- */
static void radio_reset_begin(void) {
    if (radio_busy()) return; // let the current frame finish before resetting the radio
    radio_pending_wake_ms = 0;
    wake_in_progress      = false;
    wake_ready            = false;
    wl_dbg("radio reset %u (battery %u%%)\n", (unsigned)(resets + 1), (unsigned)battery_pct);
    gpio_write_pin_low(RADIO_ENABLE_PIN);
    if (radio_ready) radio_flush_uart();
    conn_state = CONN_UNKNOWN;
    if (++resets > RADIO_MAX_RESETS) { // nothing answers: stop until a key is pressed
        radio_gave_up = true;
        transport_task();
        return;
    }
    reset_timer = timer_read32();
    resetting   = true;
    radio_stuck = false;
    transport_task(); // fall back to USB while the radio is down
}

/* ---- host-key LED flash (drawn by hostkeys_indicators) ---- */
#define HK_FLASH_MS 1000
typedef enum { FLASH_NONE, FLASH_WHITE, FLASH_GREEN, FLASH_RED } flash_t;

static flash_t  flash_kind = FLASH_NONE;
static uint32_t flash_until;
static uint8_t  flash_host = 1;

static void start_flash(flash_t kind, uint8_t slot) {
    flash_kind  = kind;
    flash_host  = slot;
    flash_until = timer_read32() + HK_FLASH_MS;
}

/* ---- host management ---- */
// A slot needs pairing when it is known not to be paired. With nothing saved (first start, or the EEPROM was wiped by
// a flash) the radio module may still hold the host, so reconnecting is tried first.
static bool needs_pairing(uint8_t h) {
    uint8_t bit = slot_bit(h);
    return !(paired_mask & bit) && !(unknown_mask & bit);
}

__attribute__((weak)) void wireless_save_state(uint8_t host, uint8_t paired_mask) {}

static void mark_paired(void) {
    unknown_mask &= ~slot_bit(host);
    uint8_t m = paired_mask | slot_bit(host);
    if (m != paired_mask) {
        paired_mask = m;
        wireless_save_state(host, paired_mask);
    }
}

static void request(uint8_t h, bool pair, bool force) {
    request_host    = h;
    request_pair    = pair;
    request_force   = force;
    request_pending = true;
}

static void begin_request(void) {
    host = request_host;
    if (request_pair && request_force) paired_mask &= ~slot_bit(host); // set again only when a connection is made
    request_force   = false;
    sel_pair        = request_pair;
    sel_disconnect  = connected();
    request_pending = false;
    wake_in_progress      = false;
    wake_ready            = false;
    radio_pending_wake_ms = 0;
    sel_step              = 0;
    sel_wait_ms     = 0;
    mode            = MODE_SELECT;
    mode_t0         = timer_read32();
    req_t0          = timer_read32();
    last_rx         = timer_read32();
    conn_state      = CONN_UNKNOWN;
    wireless_save_state(host, paired_mask);
    wl_dbg("host %u: %s\n", (unsigned)host, sel_pair ? "pairing" : "connecting");
}

static void go_sleep(void) {
    wl_dbg("deep sleep\n");
    if (!RADIO_CMD("AT+DEEPSLEEP\r\n")) return; // transmitter busy; retry next pass
    mode       = MODE_SLEEPING;
    conn_state = CONN_UNKNOWN;
    start_flash(FLASH_RED, host); // gave up, going to sleep
}

static void radio_wake_complete(bool success) {
    wake_in_progress = false;
    if (success) wake_ready = true;
}

static bool wake_radio(void) {
    if (wake_in_progress) return true;
    radio_wake_pulse(20); // longer wake pulse before the first command
    if (!radio_send_acked_kind((const uint8_t *)"AT\r\n", 4, 0, RADIO_CMD_WAKE)) return false;
    wake_in_progress = true;
    return true;
}

// Switches the module to the requested slot and starts connecting or pairing
static void select_task(void) {
    if (timer_elapsed32(mode_t0) < sel_wait_ms) return;
    mode_t0     = timer_read32();
    sel_wait_ms = 0;
    switch (sel_step) {
        case 0: // leave the previous host
#if HOST_SWITCH_DISCONNECT
            if (sel_disconnect) {
                evt8_before = evt8_count;
                wl_dbg("+%lu: AT+DISCONN\n", (unsigned long)timer_elapsed32(req_t0));
                if (!RADIO_CMD_ACKED("AT+DISCONN\r\n")) break; // transmitter busy; retry case 0
                sel_t0   = timer_read32();
                sel_step = 1;
                break;
            }
#endif
            sel_step = 2;
            break;
        case 1: // the module reports the disconnect with +EVENT:0008: do not touch it again before that
            if (evt8_count != evt8_before) {
                wl_dbg("+%lu: disconnect done\n", (unsigned long)timer_elapsed32(req_t0));
                sel_step    = 2;
                sel_wait_ms = STEP_SETTLE_MS;
            } else if (timer_elapsed32(sel_t0) >= DISCONN_EVENT_TIMEOUT_MS) {
                wl_dbg("no +EVENT:0008 after AT+DISCONN (battery %u%%)\n", (unsigned)battery_pct);
                radio_stuck = true; // the module has already stopped answering
            }
            break;
        case 2: { // select the slot, then only listen: the module restarts its Bluetooth side
            uint8_t buf[] = {'A', 'T', '+', 'K', 'E', 'Y', 'B', 'O', 'A', 'R', 'D', '=', (uint8_t)('0' + host), '\r', '\n'};
            wl_dbg("+%lu: AT+KEYBOARD=%u\n", (unsigned long)timer_elapsed32(req_t0), (unsigned)host);
            reply_before = reply_count;
            if (!radio_send(buf, sizeof(buf))) break; // transmitter busy; retry case 2
            sel_t0       = timer_read32();
            ping_stage   = 0;
            sel_step     = 3;
            break;
        }
        case 3:
            if (reply_count != reply_before) {
                wl_dbg("module answered after %u ms\n", (unsigned)timer_elapsed32(sel_t0));
                sel_step    = 4;
                sel_wait_ms = STEP_SETTLE_MS;
            } else {
                uint32_t e = timer_elapsed32(sel_t0);
                if (e >= SLOT_PING_TIMEOUT_MS) {
                    wl_dbg("module silent after AT+KEYBOARD (battery %u%%)\n", (unsigned)battery_pct);
                    radio_stuck = true;
                } else if (ping_stage == 0 && e >= SLOT_REPLY_TIMEOUT_MS) {
                    radio_wake_pulse(20);
                    if (RADIO_CMD("AT\r\n")) ping_stage = 1;
                } else if (ping_stage == 1 && e >= SLOT_REPLY_TIMEOUT_MS + 750) {
                    if (RADIO_CMD("AT\r\n")) ping_stage = 2;
                }
            }
            break;
        case 4:
            if (radio_busy()) break; // do not discard replies for the active command
            radio_pending_wake_ms = 0; // a failed ping must not leak its wake delay into this command
            radio_flush_rx(); // drop stale lines (an old "Connected" would mark this host as paired)
            conn_state = CONN_UNKNOWN;
            if (sel_pair) {
                if (!RADIO_CMD_ACKED("AT+DISCOVER\r\n")) break; // transmitter busy; retry case 4
                mode = MODE_PAIRING;
            } else {
                if (!RADIO_CMD_ACKED("AT+CONN\r\n")) break; // transmitter busy; retry case 4
                mode = MODE_CONNECTING;
            }
            mode_t0 = timer_read32();
            break;
    }
}

/* ---- public API ---- */
void wireless_wake(void) {
    if (radio_off) return;
    if (radio_gave_up) { // a key press retries after the radio stopped answering
        radio_gave_up = false;
        radio_stuck   = false;
        resets        = 0;
        resetting     = true;
        reset_timer   = timer_read32();
        gpio_write_pin_low(RADIO_ENABLE_PIN);
        return;
    }
    if (mode == MODE_SLEEPING && !request_pending) request(host, needs_pairing(host), false);
}

// The radio is already powered by board_init(). Timestamps are taken in wireless_rebase_timers().
void wireless_init(void) {
    gpio_set_pin_input(BT_SWITCH_PIN);
    gpio_set_pin_input(USB_DETECT_PIN);
    gpio_set_pin_output(RADIO_WAKE_PIN);
    gpio_write_pin_low(RADIO_WAKE_PIN);
    gpio_set_pin_input_high(CHARGE_STATUS_PIN); // pull-up in case the status pin is open-drain
    bool sw   = gpio_read_pin(BT_SWITCH_PIN) != 0;
    bool usb  = gpio_read_pin(USB_DETECT_PIN) != 0;
    bt_switch = (debounced_t){sw, sw, 0};
    usb_det   = (debounced_t){usb, usb, 0};
}

// Applies the saved host and paired state. Called right after wireless_init(), before the first wireless_task().
void wireless_restore(uint8_t saved_host, uint8_t saved_paired, bool saved_valid) {
    host         = (saved_host >= 1 && saved_host <= 3) ? saved_host : 1;
    paired_mask  = saved_paired & 0x07;
    unknown_mask = saved_valid ? 0 : (0x07 & ~paired_mask); // nothing was saved: the state of every slot is unknown
}

// QMK restarts its millisecond timer in keyboard_init(), after wireless_init() has run in keyboard_pre_init_kb().
// Stamps taken before that point would lie in the future, so they are taken again once the timer is running.
void wireless_rebase_timers(void) {
    uint32_t now = timer_read32();
    bt_switch.t  = now;
    usb_det.t    = now;
    radio_up_at  = now + radio_boot_ms();
    last_rx      = now;
}

static void battery_task(void);

void wireless_task(void) {
    static uint32_t t_poll = 0, t_batt = 0;
    static bool     led_phase = false;
    static bool     was_conn  = false;

    battery_task();
    debounce(&bt_switch, gpio_read_pin(BT_SWITCH_PIN) != 0);
    debounce(&usb_det, gpio_read_pin(USB_DETECT_PIN) != 0);
    if (radio_off || radio_gave_up) return;

    if (resetting) {
        if (timer_elapsed32(reset_timer) < RADIO_RESET_LOW_MS) return;
        gpio_write_pin_high(RADIO_ENABLE_PIN);
        resetting   = false;
        radio_up_at = timer_read32() + radio_boot_ms();
        last_rx     = timer_read32();
        mode        = MODE_STARTUP;
        return;
    }
    if ((int32_t)(radio_up_at - timer_read32()) > 0) return; // radio still booting
    if (!radio_ready) {
        uart_init(RADIO_BAUD);
        radio_ready = true;
        t_poll = t_batt = timer_read32();
        return;
    }
    radio_task();

    if (connected() && !was_conn) { // just connected: stay quiet while the host settles
        online_t0 = timer_read32();
        quiet_ms  = (mode == MODE_PAIRING) ? POST_PAIR_QUIET_MS : POST_CONNECT_QUIET_MS;
    }
    if (!connected() && was_conn) consumer_q_clear(); // do not deliver stale consumer events after reconnect
    was_conn   = connected();
    bool quiet = connected() && timer_elapsed32(online_t0) < quiet_ms;
    if (quiet) last_rx = timer_read32(); // silent on purpose: no answer is expected, so the watchdog must not fire

    if ((radio_stuck || (mode != MODE_SLEEPING && timer_elapsed32(last_rx) >= RADIO_SILENCE_MS)) && !radio_busy()) {
        radio_reset_begin();
        return;
    }

    if (request_pending && mode != MODE_SELECT && !radio_busy()) {
        if (mode != MODE_SLEEPING) {
            begin_request();
        } else if (wake_ready) {
            wake_ready = false;
            last_rx    = timer_read32();
            begin_request();
        } else if (!wake_in_progress) {
            wake_radio(); // completion begins the request on a later pass
        }
    }

    switch (mode) {
        case MODE_STARTUP: // radio is up: bring up the saved host
            if (!request_pending) request(host, needs_pairing(host), false);
            break;
        case MODE_SELECT: select_task(); break;
        case MODE_CONNECTING:
        case MODE_PAIRING:
            if (connected()) {
                mode    = MODE_ONLINE;
                lost_t0 = timer_read32();
                start_flash(FLASH_GREEN, host);
                mark_paired();
                wl_dbg("host %u connected\n", (unsigned)host);
            } else if (mode == MODE_CONNECTING && (unknown_mask & slot_bit(host)) && timer_elapsed32(mode_t0) >= CONNECT_FIRST_MS && !request_pending) {
                // nobody answered: this slot was not paired after all, so start pairing it
                unknown_mask &= ~slot_bit(host);
                wl_dbg("host %u: no reconnect, pairing\n", (unsigned)host);
                request(host, true, false);
            } else if (timer_elapsed32(mode_t0) >= CONNECT_WINDOW_MS) {
                go_sleep();
            }
            break;
        case MODE_ONLINE:
            if (connected()) {
                lost_t0 = timer_read32();
            } else if (timer_elapsed32(lost_t0) >= LOST_HOST_MS) { // host gone: try to get it back
                if (RADIO_CMD_ACKED("AT+CONN\r\n")) {
                    mode    = MODE_CONNECTING;
                    mode_t0 = timer_read32();
                }
            }
            break;
        case MODE_SLEEPING: break;
    }

    bool polling = !quiet && (mode == MODE_CONNECTING || mode == MODE_PAIRING || mode == MODE_ONLINE);
    if (polling && timer_elapsed32(t_poll) >= RADIO_POLL_MS) {
        bool sent;
        if (led_phase && connected()) {
            sent = RADIO_CMD("AT+LEDPAGE?\r\n"); // host lock-LED state
        } else {
            sent = RADIO_CMD("AT+CONN?\r\n");
        }
        if (sent) {
            t_poll    = timer_read32();
            led_phase = !led_phase;
        }
    } else if (!quiet && mode == MODE_ONLINE && connected() && timer_elapsed32(t_batt) >= RADIO_BATTERY_MS) {
        uint8_t b = battery_pct;
        if (b == 10 || b == 13 || b == 63) b++; // keep raw LF, CR and '?' out of the command
        uint8_t buf[14] = {'A', 'T', '+', 'B', 'A', 'T', 'T', 'E', 'R', 'Y', '=', 0, '\r', '\n'};
        buf[11] = b;
        if (radio_send(buf, sizeof(buf))) t_batt = timer_read32(); // fire-and-forget
    }

    consumer_task();
    keyq_flush(); // deliver keys that were typed while the host was being reached
    transport_task();
}

/* ==== Battery monitor ==== */

// Calibration taken from the stock firmware (12-bit ADC counts)
#define BAT_RAW_EMPTY 2091
#define BAT_RAW_FULL 2568
#define BAT_SAMPLE_MS 100
#define BAT_SAMPLES 20 // average of 20 samples, about 2 s

// Level thresholds (percent) and behaviour
#define BAT_WARNING_PCT 20 // blink the sidelights red
#define BAT_LOW_PCT 10     // cap brightness
#define BAT_CRITICAL_PCT 5 // lights off
#define BAT_SHUTDOWN_PCT 2 // radio and LED power off, wait for the charger
#define BAT_HYSTERESIS 3
#define BAT_LOW_BRIGHTNESS_PCT 30

static const uint8_t enter_pct[] = {100, BAT_WARNING_PCT, BAT_LOW_PCT, BAT_CRITICAL_PCT, BAT_SHUTDOWN_PCT};

typedef enum { BATTERY_NORMAL = 0, BATTERY_WARNING, BATTERY_LOW, BATTERY_CRITICAL, BATTERY_SHUTDOWN } battery_level_t;

static battery_level_t level           = BATTERY_NORMAL;
static bool            shutdown_active = false;

static bool charge_pin_active(void) { return gpio_read_pin(CHARGE_STATUS_PIN) == 0; }

static uint8_t percent_from_adc(uint16_t raw10) {
    int32_t raw12 = (int32_t)raw10 * 4; // analogReadPin() is 10-bit here; the stock constants are 12-bit
    int32_t p     = (raw12 - BAT_RAW_EMPTY) * 100 / (BAT_RAW_FULL - BAT_RAW_EMPTY);
    return p < 0 ? 0 : (p > 100 ? 100 : (uint8_t)p);
}

static battery_level_t compute_level(battery_level_t cur, uint8_t p) {
    battery_level_t target = BATTERY_NORMAL;
    for (uint8_t l = BATTERY_WARNING; l <= BATTERY_SHUTDOWN; l++) {
        if (p <= enter_pct[l]) target = (battery_level_t)l;
    }
    if (target < cur && p <= enter_pct[cur] + BAT_HYSTERESIS) return cur; // not recovered enough yet
    return target;
}

static void apply_brightness_cap(bool active) {
    static uint8_t saved = 0; // the user's brightness while it is capped
    uint8_t        cap   = (RGB_MATRIX_MAXIMUM_BRIGHTNESS * BAT_LOW_BRIGHTNESS_PCT) / 100;
    uint8_t        v     = rgb_matrix_get_val();
    if (active) {
        if (v > cap) { // slider, keys or VIA asked for more than the cap
            saved = v;
            rgb_matrix_sethsv_noeeprom(rgb_matrix_get_hue(), rgb_matrix_get_sat(), cap);
        }
    } else if (saved) {
        if (v == cap) rgb_matrix_sethsv_noeeprom(rgb_matrix_get_hue(), rgb_matrix_get_sat(), saved); // restore unless the user changed it
        saved = 0;
    }
}

static void apply_lights_off(bool off) {
    static bool disabled_by_us = false;
    if (off && !disabled_by_us && rgb_matrix_is_enabled()) {
        rgb_matrix_disable_noeeprom();
        disabled_by_us = true;
    } else if (!off && disabled_by_us) {
        rgb_matrix_enable_noeeprom();
        disabled_by_us = false;
    }
}

// Critical battery: radio and LED driver off for good; battery_task waits for the charger
static bool shutdown_pending = false;

static void battery_shutdown_finish(void) {
    if (radio_ready) radio_flush_uart();
    gpio_write_pin_low(RADIO_ENABLE_PIN);
    gpio_write_pin_low(AW20216S_PW_EN_PIN);
    radio_off       = true;
    conn_state      = CONN_UNKNOWN;
    shutdown_active = true;
    shutdown_pending = false;
    transport_task();
}

static void battery_shutdown(void) {
    if (shutdown_active) return;

    if (radio_ready && !resetting) {
        if (radio_busy()) {
            if (radio_active_command.kind != RADIO_CMD_SHUTDOWN) shutdown_pending = true;
            return;
        }

        uint8_t buf[] = "AT+DEEPSLEEP\r\n";
        if (radio_start_command(buf, sizeof(buf) - 1, 0, false, RADIO_CMD_SHUTDOWN)) return;
    }

    battery_shutdown_finish();
}

bool battery_warning_blink(void) {
    return (level == BATTERY_WARNING || level == BATTERY_LOW) && (timer_read32() % 5000) < 300;
}

static void battery_task(void) {
    static uint32_t t_sample = 0, t_charge = 0, acc = 0;
    static uint8_t  n     = 0;
    static bool     first = true;

    if (shutdown_active) { // wake only when the charger or USB shows up
        if (charge_pin_active() || usb_det.state) soft_reset_keyboard();
        return;
    }

    if (shutdown_pending) {
        if (radio_busy()) return;
        shutdown_pending = false;
        battery_shutdown();
        return;
    }

    if (timer_elapsed32(t_sample) >= BAT_SAMPLE_MS) {
        t_sample = timer_read32();
        acc += analogReadPin(BATTERY_PIN);
        n++;
    }
    if (n >= BAT_SAMPLES) {
        uint8_t target   = percent_from_adc(acc / n);
        bool    charging = charge_pin_active();
        acc              = 0;
        n                = 0;
        if (first) {
            battery_pct = target;
            first       = false;
        } else if (charging) { // the voltage reads high while charging: only creep upwards
            if (target > battery_pct && timer_elapsed32(t_charge) > 60000) {
                battery_pct++;
                t_charge = timer_read32();
            }
        } else if (target > battery_pct) {
            battery_pct++; // one percent at a time, like the stock firmware
        } else if (target < battery_pct) {
            battery_pct--;
        }
        // while charging or on USB power the reading is unreliable: stay at normal
        level = (charging || usb_det.state) ? BATTERY_NORMAL : compute_level(level, battery_pct);
    }

    apply_brightness_cap(level >= BATTERY_LOW);
    apply_lights_off(level >= BATTERY_CRITICAL);
    if (level == BATTERY_SHUTDOWN) battery_shutdown();
}

/* ==== Host keys: chord functions and the host-slot LED feedback ==== */

#define HK_BLINK_MS 500
#define HK_SLOW_BLINK_MS 1000

typedef struct {
    uint8_t row, col;
} hk_pos_t;

// Host keys 1, 2, 3 (matrix positions): their LEDs show the host state
static const hk_pos_t hk_keys[3] = {{3, 0}, {3, 1}, {3, 2}};

bool hostkeys_process(uint16_t keycode, keyrecord_t *record) {
    if (keycode < HK_HOST_1 || keycode > HK_PAIR) return true;
    if (record->event.pressed) {
        if (keycode == HK_PAIR) {
            request(host, true, true); // explicit pairing: forget the slot's "paired" flag first
        } else {
            uint8_t slot = keycode - HK_HOST_1 + 1;
            start_flash(FLASH_WHITE, slot);
            if (slot != host || mode != MODE_ONLINE) request(slot, needs_pairing(slot), false); // unless already there
        }
    }
    return false;
}

void hostkeys_indicators(uint8_t led_min, uint8_t led_max) {
    bool    flashing = flash_kind != FLASH_NONE && (int32_t)(flash_until - timer_read32()) > 0;
    uint8_t slot     = flashing ? flash_host : host;
    uint8_t led;
    if (slot < 1 || slot > 3 || !rgb_matrix_map_row_column_to_led(hk_keys[slot - 1].row, hk_keys[slot - 1].col, &led)) return;
    if (led < led_min || led >= led_max) return;

    uint8_t v = RGB_MATRIX_MAXIMUM_BRIGHTNESS;
    if (flashing) {
        switch (flash_kind) {
            case FLASH_WHITE: rgb_matrix_set_color(led, v, v, v); break; // host selected
            case FLASH_GREEN: rgb_matrix_set_color(led, 0, v, 0); break; // connected
            case FLASH_RED: rgb_matrix_set_color(led, v, 0, 0); break;   // gave up, going to sleep
            default: break;
        }
    } else if (mode == MODE_PAIRING || (mode == MODE_SELECT && sel_pair)) {
        if ((timer_read32() / HK_BLINK_MS) & 1) rgb_matrix_set_color(led, 0, v, 0); // green blink: discoverable
        else rgb_matrix_set_color(led, 0, 0, 0);
    } else if (mode == MODE_CONNECTING || (mode == MODE_SELECT && !sel_pair)) {
        if ((timer_read32() / HK_SLOW_BLINK_MS) & 1) rgb_matrix_set_color(led, 0, 0, v); // slow blue blink: reconnecting
        else rgb_matrix_set_color(led, 0, 0, 0);
    }
}
