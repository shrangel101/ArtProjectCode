#include "pico/stdlib.h"
#include "pico/time.h"
#include "pico/multicore.h"
#include "pico/sync.h"
#include "hardware/i2c.h"
#include "hardware/uart.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#define MAX_MOTORS 4

static const float STEPS_PER_REV = 200.0f;

// ---- TUNED FOR YOUR LOGS (gearbox + noise) ----
static const float TOL_DEG = 6.0f;
static const int   IN_TOL_SAMPLES = 2;
static const float ARRIVE_ZONE_DEG = 10.0f;
static const int   MIN_RPM = 1200;
static const int   KP_RPM_PER_DEG = 120;
static const int   ARRIVE_RPM = 1500;
static const uint32_t DIR_SWITCH_GUARD_MS = 150;
static const uint32_t CONTROL_TICK_MS = 10;

#define I2C_ADDR 0x08
#define I2C_PORT i2c0
#define I2C_SDA  4
#define I2C_SCL  5

#define UART_ID     uart0
#define BAUD_RATE   115200
#define UART_TX_PIN 0
#define UART_RX_PIN 1

typedef struct { uint STEP, DIR, EN; } PinTrip;

static PinTrip MOTOR_PINS[MAX_MOTORS + 1] = {
    {255,255,255},
    {14,15,13}, // M1
    {17,18,16}, // M2
    {21,20,22}, // M3
    {10,11, 9}  // M4
};

// EN active-low
static inline void en_on(uint en_pin)  { gpio_put(en_pin, 0); }
static inline void en_off(uint en_pin) { gpio_put(en_pin, 1); }
static inline void dir_set(uint dir_pin, bool cw) { gpio_put(dir_pin, cw ? 1 : 0); }

static inline void uart_line(const char* s) { uart_puts(UART_ID, s); uart_putc(UART_ID, '\n'); }
static inline void uart_ok() { uart_line("OK"); }
static inline void uart_err(const char* s) { uart_puts(UART_ID, "ERR "); uart_line(s); }

static inline bool valid_motor(int m) { return (m>=1 && m<=MAX_MOTORS); }
static inline bool valid_enc(int e) { return (e>=0 && e<=3); }

// -----------------------------------------------------
// Encoder shared state
// -----------------------------------------------------
static float shared_abs_angle[4] = {-1,-1,-1,-1};
static bool  shared_ok[4]        = {false,false,false,false};

static float enc_unwrapped[4] = {0,0,0,0};
static float enc_last[4]      = {0,0,0,0};
static bool  enc_seen[4]      = {false,false,false,false};

static critical_section_t enc_cs;
static mutex_t i2c_mutex;

static int   motor_encoder_map[MAX_MOTORS + 1] = {0,0,1,2,3};
static float motor_zero_offset[MAX_MOTORS + 1] = {0};
static bool  motor_enc_invert[MAX_MOTORS + 1]  = {false,false,false,false,false};

// -----------------------------------------------------
// Motor step ticker
// -----------------------------------------------------
static int  motor_rpm[MAX_MOTORS + 1] = {0};
static bool motor_enabled[MAX_MOTORS + 1] = {false};
static uint64_t next_step_us[MAX_MOTORS + 1] = {0};
static uint32_t step_interval_us[MAX_MOTORS + 1] = {0};

static inline uint32_t rpm_to_interval_us(int rpm_abs) {
    if (rpm_abs <= 0) return 0;
    float denom = (float)rpm_abs * STEPS_PER_REV;
    if (denom < 1.0f) denom = 1.0f;
    uint32_t us = (uint32_t)(60000000.0f / denom);
    if (us < 2) us = 2;
    return us;
}

static inline void motor_apply_rpm(int m, int rpm_signed) {
    motor_rpm[m] = rpm_signed;

    if (rpm_signed == 0) {
        motor_enabled[m] = false;
        en_on(MOTOR_PINS[m].EN);
        return;
    }

    bool cw = (rpm_signed > 0);
    dir_set(MOTOR_PINS[m].DIR, cw);

    motor_enabled[m] = true;
    en_on(MOTOR_PINS[m].EN);

    step_interval_us[m] = rpm_to_interval_us(abs(rpm_signed));
    next_step_us[m] = time_us_64();
}

static inline void motor_pulse_step(int m) {
    gpio_put(MOTOR_PINS[m].STEP, 1);
    busy_wait_us_32(2);
    gpio_put(MOTOR_PINS[m].STEP, 0);
}

static inline void motor_step_tick(int m) {
    if (!motor_enabled[m] || motor_rpm[m] == 0) return;
    uint64_t now = time_us_64();
    if (now >= next_step_us[m]) {
        motor_pulse_step(m);
        next_step_us[m] += step_interval_us[m];
        if ((int64_t)(now - next_step_us[m]) > (int64_t)step_interval_us[m] * 4) {
            next_step_us[m] = now;
        }
    }
}

static inline bool motor_encoder_ready(int m) {
    int ei = motor_encoder_map[m];
    bool ok;
    critical_section_enter_blocking(&enc_cs);
    ok = shared_ok[ei] && enc_seen[ei];
    critical_section_exit(&enc_cs);
    return ok;
}

static inline float motor_raw_pos_deg(int m) {
    int ei = motor_encoder_map[m];
    float v;
    critical_section_enter_blocking(&enc_cs);
    v = enc_unwrapped[ei];
    critical_section_exit(&enc_cs);
    return v;
}

static inline float motor_pos_deg(int m) {
    float v;
    bool inv;
    critical_section_enter_blocking(&enc_cs);
    v = enc_unwrapped[motor_encoder_map[m]] - motor_zero_offset[m];
    inv = motor_enc_invert[m];
    critical_section_exit(&enc_cs);
    return inv ? -v : v;
}

static inline float nearest_turn_aligned_value(float current_abs_deg, float reference_raw_deg) {
    // Align a wrapped 0..360 absolute angle onto the nearest 360-degree turn family
    // around a previously saved raw reference. This lets us rebuild a sensible
    // unwrapped value after a full cold boot, even though Arduino only supplies
    // single-turn angle data to Pico.
    float k = roundf((reference_raw_deg - current_abs_deg) / 360.0f);
    return current_abs_deg + (360.0f * k);
}

static bool apply_zero_restore_locked(int m, float raw_offset, float* aligned_out) {
    if (!valid_motor(m)) return false;
    int ei = motor_encoder_map[m];
    if (!valid_enc(ei)) return false;
    if (!(shared_ok[ei] && enc_seen[ei])) return false;

    float current_abs = shared_abs_angle[ei];
    float aligned = nearest_turn_aligned_value(current_abs, raw_offset);

    enc_unwrapped[ei] = aligned;
    enc_last[ei] = current_abs;
    enc_seen[ei] = true;
    motor_zero_offset[m] = raw_offset;

    if (aligned_out) *aligned_out = aligned;
    return true;
}

// -----------------------------------------------------
// Core1: I2C poll + unwrap
// -----------------------------------------------------
void core1_entry() {
    i2c_init(I2C_PORT, 100000);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);

    while (1) {
        float buf[4];
        int r = PICO_ERROR_GENERIC;
        mutex_enter_blocking(&i2c_mutex);
        r = i2c_read_blocking(I2C_PORT, I2C_ADDR, (uint8_t*)buf, sizeof(buf), false);
        mutex_exit(&i2c_mutex);
        if (r == (int)sizeof(buf)) {
            critical_section_enter_blocking(&enc_cs);
            for (int i=0;i<4;i++) {
                float a = buf[i];
                if (a >= 0.0f && a <= 360.0f) {
                    shared_abs_angle[i] = a;
                    shared_ok[i] = true;

                    if (!enc_seen[i]) {
                        enc_seen[i] = true;
                        enc_unwrapped[i] = a;
                        enc_last[i] = a;
                    } else {
                        float d = a - enc_last[i];
                        if (d > 180.0f) d -= 360.0f;
                        if (d < -180.0f) d += 360.0f;
                        enc_unwrapped[i] += d;
                        enc_last[i] = a;
                    }
                } else {
                    shared_ok[i] = false;
                }
            }
            critical_section_exit(&enc_cs);
        }
        sleep_ms(20);
    }
}

// -----------------------------------------------------
// ANGTEST
// -----------------------------------------------------
typedef enum {
    AT_IDLE = 0,
    AT_CAPTURE,
    AT_MOVE_TO_B,
    AT_DWELL_B,
    AT_GUARD_TO_A,
    AT_MOVE_TO_A,
    AT_DWELL_A,
    AT_GUARD_TO_B
} AngTestState;

static bool at_active[MAX_MOTORS + 1] = {false};
static AngTestState at_state[MAX_MOTORS + 1] = {AT_IDLE};

static float at_A[MAX_MOTORS + 1] = {0};
static float at_B[MAX_MOTORS + 1] = {0};
static float at_delta[MAX_MOTORS + 1] = {0};
static int   at_rpm_max[MAX_MOTORS + 1] = {0};
static uint32_t at_dwell_ms[MAX_MOTORS + 1] = {0};

static absolute_time_t at_t0[MAX_MOTORS + 1];
static absolute_time_t at_last_ctrl[MAX_MOTORS + 1];
static int at_in_tol_cnt[MAX_MOTORS + 1] = {0};

static inline void angtest_stop_internal(int m) {
    motor_apply_rpm(m, 0);
    at_active[m] = false;
    at_state[m] = AT_IDLE;
    at_in_tol_cnt[m] = 0;
}

static inline int rpm_from_error(int rpm_max, float err_abs) {
    int rpm = (int)(KP_RPM_PER_DEG * err_abs);
    if (rpm < MIN_RPM) rpm = MIN_RPM;
    if (rpm > rpm_max) rpm = rpm_max;
    return rpm;
}

static inline bool drive_to_target_braked(int m, float target, int rpm_max) {
    float pos = motor_pos_deg(m);
    float err = target - pos;
    float aerr = fabsf(err);

    if (aerr <= TOL_DEG) {
        at_in_tol_cnt[m] += 1;
        motor_apply_rpm(m, 0);
        return (at_in_tol_cnt[m] >= IN_TOL_SAMPLES);
    }

    int dir = (err > 0) ? +1 : -1;
    int rpm_cmd = rpm_from_error(rpm_max, aerr);

    if (aerr <= ARRIVE_ZONE_DEG && rpm_cmd <= ARRIVE_RPM) {
        at_in_tol_cnt[m] += 1;
        motor_apply_rpm(m, 0);
        return (at_in_tol_cnt[m] >= IN_TOL_SAMPLES);
    }

    at_in_tol_cnt[m] = 0;
    motor_apply_rpm(m, dir * rpm_cmd);
    return false;
}

static inline void angtest_tick(int m) {
    if (!at_active[m]) return;
    if (!motor_encoder_ready(m)) { angtest_stop_internal(m); return; }

    absolute_time_t now = get_absolute_time();

    if (absolute_time_diff_us(at_last_ctrl[m], now) / 1000 < CONTROL_TICK_MS) return;
    at_last_ctrl[m] = now;

    switch (at_state[m]) {
        case AT_CAPTURE:
            at_A[m] = motor_pos_deg(m);
            at_B[m] = at_A[m] + at_delta[m];
            at_in_tol_cnt[m] = 0;
            at_state[m] = AT_MOVE_TO_B;
            break;

        case AT_MOVE_TO_B:
            if (drive_to_target_braked(m, at_B[m], at_rpm_max[m])) {
                motor_apply_rpm(m, 0);
                at_state[m] = AT_DWELL_B;
                at_t0[m] = now;
                at_in_tol_cnt[m] = 0;
            }
            break;

        case AT_DWELL_B:
            motor_apply_rpm(m, 0);
            if ((uint32_t)(absolute_time_diff_us(at_t0[m], now)/1000) >= at_dwell_ms[m]) {
                at_state[m] = AT_GUARD_TO_A;
                at_t0[m] = now;
            }
            break;

        case AT_GUARD_TO_A:
            motor_apply_rpm(m, 0);
            if ((uint32_t)(absolute_time_diff_us(at_t0[m], now)/1000) >= DIR_SWITCH_GUARD_MS) {
                at_in_tol_cnt[m] = 0;
                at_state[m] = AT_MOVE_TO_A;
            }
            break;

        case AT_MOVE_TO_A:
            if (drive_to_target_braked(m, at_A[m], at_rpm_max[m])) {
                motor_apply_rpm(m, 0);
                at_state[m] = AT_DWELL_A;
                at_t0[m] = now;
                at_in_tol_cnt[m] = 0;
            }
            break;

        case AT_DWELL_A:
            motor_apply_rpm(m, 0);
            if ((uint32_t)(absolute_time_diff_us(at_t0[m], now)/1000) >= at_dwell_ms[m]) {
                at_state[m] = AT_GUARD_TO_B;
                at_t0[m] = now;
            }
            break;

        case AT_GUARD_TO_B:
            motor_apply_rpm(m, 0);
            if ((uint32_t)(absolute_time_diff_us(at_t0[m], now)/1000) >= DIR_SWITCH_GUARD_MS) {
                at_in_tol_cnt[m] = 0;
                at_state[m] = AT_MOVE_TO_B;
            }
            break;

        default:
            break;
    }
}

// -----------------------------------------------------
// Commands
// -----------------------------------------------------
static void init_uart() {
    uart_init(UART_ID, BAUD_RATE);
    gpio_set_function(UART_TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(UART_RX_PIN, GPIO_FUNC_UART);
}

static void init_motors() {
    for (int m=1; m<=MAX_MOTORS; m++) {
        gpio_init(MOTOR_PINS[m].STEP);
        gpio_init(MOTOR_PINS[m].DIR);
        gpio_init(MOTOR_PINS[m].EN);

        gpio_set_dir(MOTOR_PINS[m].STEP, GPIO_OUT);
        gpio_set_dir(MOTOR_PINS[m].DIR, GPIO_OUT);
        gpio_set_dir(MOTOR_PINS[m].EN, GPIO_OUT);

        gpio_put(MOTOR_PINS[m].STEP, 0);
        gpio_put(MOTOR_PINS[m].DIR, 0);
        en_off(MOTOR_PINS[m].EN);

        motor_apply_rpm(m, 0);
        angtest_stop_internal(m);
        at_last_ctrl[m] = get_absolute_time();
    }
}

static void cmd_get_pos(int m) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }
    if (!motor_encoder_ready(m)) { uart_err("no_encoder"); return; }
    char out[96];
    snprintf(out, sizeof(out), "POS:M%d=%.2f", m, motor_pos_deg(m));
    uart_line(out);
}

static void cmd_get_raw_pos(int m) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }
    if (!motor_encoder_ready(m)) { uart_err("no_encoder"); return; }
    char out[96];
    snprintf(out, sizeof(out), "RAWPOS:M%d=%.2f", m, motor_raw_pos_deg(m));
    uart_line(out);
}

static bool arduino_zero_encoder(int enc_index_zero_based) {
    if (!valid_enc(enc_index_zero_based)) return false;
    // Protocol: Pico sends encoder index 0..3. Arduino maps index->ID (index+1).
    uint8_t msg[2] = { (uint8_t)'Z', (uint8_t)enc_index_zero_based };
    mutex_enter_blocking(&i2c_mutex);
    int w = i2c_write_blocking(I2C_PORT, I2C_ADDR, msg, 2, false);
    mutex_exit(&i2c_mutex);
    return w == 2;
}

static void cmd_map(int m, int enc) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }
    if (!valid_enc(enc)) { uart_err("bad encoder"); return; }
    motor_encoder_map[m] = enc;
    uart_ok();
}

static void cmd_encinv(int m, int inv) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }
    motor_enc_invert[m] = (inv != 0);
    uart_ok();
}

static void cmd_zero(int m) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }
    if (!motor_encoder_ready(m)) { uart_err("no_encoder"); return; }

    int ei = motor_encoder_map[m];
    if (!arduino_zero_encoder(ei)) { uart_err("zero_i2c_failed"); return; }

    sleep_ms(120);

    critical_section_enter_blocking(&enc_cs);
    enc_seen[ei] = false;
    shared_ok[ei] = false;
    enc_unwrapped[ei] = 0.0f;
    enc_last[ei] = 0.0f;
    motor_zero_offset[m] = 0.0f;
    critical_section_exit(&enc_cs);

    sleep_ms(120);

    bool verify_ok = false;
    const int ei_verify = motor_encoder_map[m];
    for (int i = 0; i < 25; i++) {
        critical_section_enter_blocking(&enc_cs);
        bool ready = shared_ok[ei_verify] && enc_seen[ei_verify];
        float a = shared_abs_angle[ei_verify];
        critical_section_exit(&enc_cs);

        if (ready) {
            if (a <= 3.0f || a >= 357.0f) {
                verify_ok = true;
                break;
            }
        }
        sleep_ms(20);
    }
    if (!verify_ok) { uart_err("zero_verify_failed"); return; }

    char out[96];
    snprintf(out, sizeof(out), "ZERO_SET:M%d=encoder", m);
    uart_line(out);
    uart_ok();
}

static void cmd_set_zero_offset(int m, float raw_offset) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }

    float aligned = 0.0f;
    bool applied = false;
    bool encoder_ready = false;

    critical_section_enter_blocking(&enc_cs);
    encoder_ready = shared_ok[motor_encoder_map[m]] && enc_seen[motor_encoder_map[m]];
    if (encoder_ready) {
        applied = apply_zero_restore_locked(m, raw_offset, &aligned);
    }
    critical_section_exit(&enc_cs);

    if (!applied) {
        // If encoder data is not ready yet, keep the older simple behavior as fallback.
        // Pi already retries restore several times; once encoder data is live, a later
        // SET_ZERO_OFFSET will reseed the turn family correctly.
        critical_section_enter_blocking(&enc_cs);
        motor_zero_offset[m] = raw_offset;
        critical_section_exit(&enc_cs);

        char out[128];
        snprintf(out, sizeof(out), "ZERO_RESTORED:M%d=%.2f", m, raw_offset);
        uart_line(out);
        uart_ok();
        return;
    }

    char out[160];
    snprintf(out, sizeof(out), "ZERO_RESTORED:M%d=%.2f ALIGNED=%.2f", m, raw_offset, aligned);
    uart_line(out);
    uart_ok();
}

static void cmd_jog(int m, int rpm) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }
    angtest_stop_internal(m);
    motor_apply_rpm(m, rpm);
    uart_ok();
}

static void cmd_angtest_start(int m, float delta_deg, int rpm, int dwell_ms) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }
    if (rpm == 0) { uart_err("rpm=0"); return; }
    if (dwell_ms < 0) { uart_err("bad dwell"); return; }
    if (!motor_encoder_ready(m)) { uart_err("no_encoder"); return; }

    angtest_stop_internal(m);
    motor_apply_rpm(m, 0);

    at_active[m] = true;
    at_state[m] = AT_CAPTURE;

    at_delta[m] = delta_deg;
    at_rpm_max[m] = abs(rpm);
    at_dwell_ms[m] = (uint32_t)dwell_ms;

    at_in_tol_cnt[m] = 0;
    at_last_ctrl[m] = get_absolute_time();

    uart_ok();
}

static void cmd_angtest_stop(int m) {
    if (!valid_motor(m)) { uart_err("bad motor"); return; }
    angtest_stop_internal(m);
    motor_apply_rpm(m, 0);
    uart_ok();
}

static void cmd_stop_all() {
    for (int m=1; m<=MAX_MOTORS; m++) {
        angtest_stop_internal(m);
        motor_apply_rpm(m, 0);
    }
    uart_ok();
}

// -----------------------------------------------------
// MAIN
// -----------------------------------------------------
int main() {
    stdio_init_all();
    init_uart();

    critical_section_init(&enc_cs);
    mutex_init(&i2c_mutex);
    init_motors();

    multicore_launch_core1(core1_entry);

    char line[256];
    int idx = 0;

    while (true) {
        while (uart_is_readable(UART_ID)) {
            char c = uart_getc(UART_ID);
            if (c == '\r') continue;

            if (c == '\n') {
                line[idx] = 0;
                idx = 0;
                if (line[0] == 0) continue;

                if (!strcmp(line, "PING")) uart_ok();
                else if (!strcmp(line, "STOP_ALL")) cmd_stop_all();
                else {
                    int m, enc, rpm, dwell_ms, inv;
                    float delta;
                    float raw_offset;

                    if (sscanf(line, "MAP %d %d", &m, &enc) == 2) cmd_map(m, enc);
                    else if (sscanf(line, "ENCINV %d %d", &m, &inv) == 2) cmd_encinv(m, inv);
                    else if (sscanf(line, "ZERO %d", &m) == 1) cmd_zero(m);
                    else if (sscanf(line, "SET_ZERO_OFFSET %d %f", &m, &raw_offset) == 2) cmd_set_zero_offset(m, raw_offset);
                    else if (sscanf(line, "JOG %d %d", &m, &rpm) == 2) cmd_jog(m, rpm);
                    else if (sscanf(line, "GET_POS %d", &m) == 1) cmd_get_pos(m);
                    else if (sscanf(line, "GET_RAW_POS %d", &m) == 1) cmd_get_raw_pos(m);
                    else if (sscanf(line, "ANGTEST_STOP %d", &m) == 1) cmd_angtest_stop(m);
                    else if (sscanf(line, "ANGTEST_START %d %f %d %d", &m, &delta, &rpm, &dwell_ms) == 4)
                        cmd_angtest_start(m, delta, rpm, dwell_ms);
                    else uart_err("unknown");
                }
            } else {
                if (idx < (int)sizeof(line)-1) line[idx++] = c;
            }
        }

        for (int m=1; m<=MAX_MOTORS; m++) {
            if (at_active[m]) angtest_tick(m);
            motor_step_tick(m);
        }

        tight_loop_contents();
    }
}
