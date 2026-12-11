#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"
#include "hardware/structs/systick.h"
#include "hardware/sync.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

#include "config.h"
#include "pdm_capture.pio.h"

#ifndef GIT_HASH
#define GIT_HASH "unknown"
#endif

#if PDM_SAMPLE_EDGE == PDM_EDGE_FALLING
#define PDM_PROG pdm_fall_program
#define PDM_CFG pdm_fall_program_get_default_config
#define INSTR_PER_CLK 2
#define EDGE_NAME "FALLING"
#elif PDM_SAMPLE_EDGE == PDM_EDGE_RISING
#define PDM_PROG pdm_rise_program
#define PDM_CFG pdm_rise_program_get_default_config
#define INSTR_PER_CLK 2
#define EDGE_NAME "RISING"
#elif PDM_SAMPLE_EDGE == PDM_EDGE_BOTH
#define PDM_PROG pdm_both_program
#define PDM_CFG pdm_both_program_get_default_config
#define INSTR_PER_CLK 4
#define EDGE_NAME "BOTH"
#else
#error "bad PDM_SAMPLE_EDGE"
#endif

// Frame header, little-endian, mirrored in pi/logger/protocol.py
typedef struct __attribute__((packed)) {
    char magic[4];
    uint16_t version;
    uint16_t header_len;
    uint32_t frame_id;
    uint64_t pico_time_us;
    uint32_t n_words;
    uint16_t clkdiv;
    uint32_t sysclk_khz;
    uint32_t trigger_offset_words;
    uint16_t burst_cycles;
    uint32_t mask;
    uint32_t crc32;
} frame_header_t;
_Static_assert(sizeof(frame_header_t) == 44, "header size");
#define FRAME_VERSION 1

// Aligned so its first STREAM_RING_BYTES can double as the DMA ring for STREAM
#define STREAM_RING_BITS 15
#define STREAM_RING_WORDS ((1u << STREAM_RING_BITS) / 4)
static uint32_t frame_buf[CAP_MAX_WORDS] __attribute__((aligned(1u << STREAM_RING_BITS)));
static uint32_t frame_id;
static int dma_chan;
static int stream_dma_chan;
static uint tap_sm;
static uint tap_off_fall, tap_off_rise;

static PIO pdm_pio = pio0;
static uint pdm_sm;
static uint32_t pdm_clkdiv; // current SM integer divider
static uint clk2_sm, clk1_sm; // extra clock outputs: GP14+15 (2-pin side-set), GP22
static uint clk2_off, clk1_off, pdm_off;
static uint32_t clk_sm_mask;
static bool clocks_running;

// All clock SMs: jump to program start and enable together (dividers restart
// in sync), so every clock pin is phase-locked to GP27 and the capture.
static void clocks_run(void) {
    pio_sm_exec(pdm_pio, pdm_sm, pio_encode_jmp(pdm_off));
    pio_sm_exec(pdm_pio, clk2_sm, pio_encode_jmp(clk2_off));
    pio_sm_exec(pdm_pio, clk1_sm, pio_encode_jmp(clk1_off));
    pio_enable_sm_mask_in_sync(pdm_pio, clk_sm_mask);
    clocks_running = true;
}

// Stop every clock SM and hold all clock pins low.
static void clocks_stop_low(void) {
    pio_set_sm_mask_enabled(pdm_pio, clk_sm_mask, false);
    pio_sm_exec(pdm_pio, pdm_sm, pio_encode_nop() | pio_encode_sideset(1, 0));
    pio_sm_exec(pdm_pio, clk2_sm, pio_encode_nop() | pio_encode_sideset(2, 0));
    pio_sm_exec(pdm_pio, clk1_sm, pio_encode_nop() | pio_encode_sideset(1, 0));
    clocks_running = false;
}

static void pdm_set_period(uint32_t period_cycles) {
    bool was = clocks_running;
    if (was) pio_set_sm_mask_enabled(pdm_pio, clk_sm_mask, false); // < 1 clock glitch
    pdm_clkdiv = period_cycles / INSTR_PER_CLK;
    pio_sm_set_clkdiv_int_frac8(pdm_pio, pdm_sm, pdm_clkdiv, 0);
    pio_sm_set_clkdiv_int_frac8(pdm_pio, clk2_sm, period_cycles / 4, 0);
    pio_sm_set_clkdiv_int_frac8(pdm_pio, clk1_sm, period_cycles / 4, 0);
    if (was) clocks_run();
}

static void clock_pin_drive(uint pin, uint ma, bool fast) {
    enum gpio_drive_strength d = ma >= 12 ? GPIO_DRIVE_STRENGTH_12MA
                               : ma >= 8  ? GPIO_DRIVE_STRENGTH_8MA
                               : ma >= 4  ? GPIO_DRIVE_STRENGTH_4MA
                                          : GPIO_DRIVE_STRENGTH_2MA;
    gpio_set_drive_strength(pin, d);
    gpio_set_slew_rate(pin, fast ? GPIO_SLEW_RATE_FAST : GPIO_SLEW_RATE_SLOW);
}

static void extra_clocks_init(void) {
    clk2_sm = pio_claim_unused_sm(pdm_pio, true);
    clk1_sm = pio_claim_unused_sm(pdm_pio, true);
    clk2_off = pio_add_program(pdm_pio, &clk_out2_program);
    clk1_off = pio_add_program(pdm_pio, &clk_out1_program);

    pio_sm_config c2 = clk_out2_program_get_default_config(clk2_off);
    sm_config_set_sideset_pins(&c2, PIN_CLK_PAIR_BASE);
    pio_gpio_init(pdm_pio, PIN_CLK_PAIR_BASE);
    pio_gpio_init(pdm_pio, PIN_CLK_PAIR_BASE + 1);
    pio_sm_set_consecutive_pindirs(pdm_pio, clk2_sm, PIN_CLK_PAIR_BASE, 2, true);
    pio_sm_init(pdm_pio, clk2_sm, clk2_off, &c2);

    pio_sm_config c1 = clk_out1_program_get_default_config(clk1_off);
    sm_config_set_sideset_pins(&c1, PIN_CLK_SINGLE);
    pio_gpio_init(pdm_pio, PIN_CLK_SINGLE);
    pio_sm_set_consecutive_pindirs(pdm_pio, clk1_sm, PIN_CLK_SINGLE, 1, true);
    pio_sm_init(pdm_pio, clk1_sm, clk1_off, &c1);

    // Direct-drive chains: modest drive + slow slew to limit ringing (CLKDRIVE to tune).
    clock_pin_drive(PIN_CLK_PAIR_BASE, 4, false);
    clock_pin_drive(PIN_CLK_PAIR_BASE + 1, 4, false);
    clock_pin_drive(PIN_CLK_SINGLE, 4, false);
    clk_sm_mask = (1u << pdm_sm) | (1u << clk2_sm) | (1u << clk1_sm);
}

static uint32_t pdm_freq_hz(void) {
    return clock_get_hz(clk_sys) / (pdm_clkdiv * INSTR_PER_CLK);
}

// Datasheet wake sequence: 2.34375 MHz for >= 50 ms, then 3.125 MHz, wait >= 10 ms.
static void pdm_wake_sequence(void) {
    pdm_set_period(PDM_PERIOD_STARTUP);
    sleep_ms(STARTUP_HOLD_MS);
    pdm_set_period(PDM_PERIOD_RUN);
    sleep_ms(SWITCH_SETTLE_MS);
}

static void pdm_init(void) {
    for (uint pin = 0; pin < 32; pin++) {
        if (DATA_MASK & (1u << pin)) {
            gpio_init(pin); // input, pad isolation cleared
            gpio_pull_down(pin); // missing mic reads as all zeros
        }
    }

    pdm_sm = pio_claim_unused_sm(pdm_pio, true);
    uint offset = pio_add_program(pdm_pio, &PDM_PROG);
    pdm_off = offset;

    pio_gpio_init(pdm_pio, PIN_CLOCK);
    // Direct-drive harness chain. Drive strength swept on the soldered harness:
    // 12 mA fast / 8 mA rang (GP1R, GP5R noise); GP27 at 2 mA slow with the
    // other chains at 4 mA slow gave 1 bad mic start in 300.
    gpio_set_drive_strength(PIN_CLOCK, GPIO_DRIVE_STRENGTH_2MA);
    gpio_set_slew_rate(PIN_CLOCK, GPIO_SLEW_RATE_SLOW);
    pio_sm_set_consecutive_pindirs(pdm_pio, pdm_sm, PIN_CLOCK, 1, true);

    pio_sm_config c = PDM_CFG(offset);
    sm_config_set_sideset_pins(&c, PIN_CLOCK);
    sm_config_set_in_pins(&c, PIN_DATA_BASE);
    sm_config_set_in_shift(&c, true, false, 32); // shift right, no autopush
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv_int_frac8(&c, PDM_PERIOD_STARTUP / INSTR_PER_CLK, 0);
    pio_sm_init(pdm_pio, pdm_sm, offset, &c);
    extra_clocks_init();
    pdm_set_period(PDM_PERIOD_STARTUP);
    clocks_stop_low();

    // Clean power-up: tiles off long enough to reset, VDD on, then the clock.
    sleep_ms(MIC_PWR_OFF_MS);
    gpio_put_masked(PWR_MASK, PWR_MASK);
    sleep_ms(MIC_PWR_SETTLE_MS);
    clocks_run();
    pdm_wake_sequence();
}

static void mic_power_init(void) {
    for (uint pin = 0; pin < 32; pin++) {
        if (!(PWR_MASK & (1u << pin))) continue;
        gpio_init(pin);
        gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
    }
}

// zlib-compatible CRC-32 (reflected, poly 0xEDB88320)
static uint32_t crc_table[256];
static void crc32_init(void) {
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
        crc_table[i] = c;
    }
}
static uint32_t crc32_calc(const uint8_t *p, size_t n) {
    uint32_t c = 0xFFFFFFFFu;
    while (n--) c = crc_table[(c ^ *p++) & 0xFF] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

static void cap_dma_init(void) {
    dma_chan = dma_claim_unused_channel(true);
    dma_channel_config dc = dma_channel_get_default_config(dma_chan);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, false);
    channel_config_set_write_increment(&dc, true);
    channel_config_set_dreq(&dc, pio_get_dreq(pdm_pio, pdm_sm, false));
    dma_channel_configure(dma_chan, &dc, frame_buf, &pdm_pio->rxf[pdm_sm], 0, false);
}

// RP2350-E9: a pulled-down input that was high can stay latched at ~2 V.
// Disabling the input buffer briefly lets the pull-down discharge it.
static void unlatch_pins(void) {
    for (uint pin = 0; pin < 32; pin++)
        if (DATA_MASK & (1u << pin)) gpio_set_input_enabled(pin, false);
    sleep_ms(2);
    for (uint pin = 0; pin < 32; pin++)
        if (DATA_MASK & (1u << pin)) gpio_set_input_enabled(pin, true);
}

// Transmitter: 'S' = GP28 single-ended (transducer to GND), 'D' = GP20/GP21 antiphase.
static char tx_mode = 'D'; // soldered build: transducer between GP20 and GP21

static uint tx_slice(void) {
    return pwm_gpio_to_slice_num(tx_mode == 'D' ? PIN_TX_A : PIN_TRIGGER);
}

static void tx_pins_init(void) {
    const uint pins[3] = {PIN_TRIGGER, PIN_TX_A, PIN_TX_B};
    for (int i = 0; i < 3; i++) {
        gpio_init(pins[i]);
        gpio_set_drive_strength(pins[i], GPIO_DRIVE_STRENGTH_12MA);
        gpio_set_dir(pins[i], GPIO_OUT);
        gpio_put(pins[i], 0);
    }
}

// PWM at hz on the active transmitter slice, prepared but not yet routed to the pins.
static void tx_prepare(uint32_t hz) {
    uint slice = tx_slice();
    uint32_t period = clock_get_hz(clk_sys) / hz;
    pwm_config c = pwm_get_default_config();
    pwm_config_set_wrap(&c, period - 1);
    if (tx_mode == 'D') pwm_config_set_output_polarity(&c, false, true);
    pwm_init(slice, &c, false);
    pwm_set_chan_level(slice, PWM_CHAN_A, period / 2);
    pwm_set_chan_level(slice, PWM_CHAN_B, period / 2);
}

static void tx_route(bool on) {
    gpio_function_t f = on ? GPIO_FUNC_PWM : GPIO_FUNC_SIO; // SIO = output, driven low
    if (tx_mode == 'D') {
        gpio_set_function(PIN_TX_A, f);
        gpio_set_function(PIN_TX_B, f);
    } else {
        gpio_set_function(PIN_TRIGGER, f);
    }
}

// Per-cycle PWM periods for a burst: constant f0, or a linear chirp f0 -> f1
// (frequency stepped once per cycle; TOP/CC are double-buffered, so each new
// period takes effect exactly at the next wrap).
#define BURST_MAX_CYCLES 400u
#define BURST_MIN_HZ 20000u
#define BURST_MAX_HZ 100000u
static uint16_t burst_period[BURST_MAX_CYCLES];

static void burst_plan(uint32_t cycles, uint32_t f0, uint32_t f1) {
    uint32_t sys = clock_get_hz(clk_sys);
    for (uint32_t i = 0; i < cycles; i++) {
        double f = cycles > 1 ? f0 + ((double)f1 - f0) * i / (cycles - 1) : f0;
        burst_period[i] = (uint16_t)(sys / f + 0.5);
    }
}

static void burst_set(uint slice, uint32_t i) {
    uint32_t p = burst_period[i];
    pwm_set_wrap(slice, p - 1);
    pwm_set_chan_level(slice, PWM_CHAN_A, p / 2);
    pwm_set_chan_level(slice, PWM_CHAN_B, p / 2);
}

static void burst_prepare(uint32_t f0) {
    tx_prepare(f0);
}

static inline void pwm_wait_wrap(uint slice) {
    uint32_t last = pwm_get_counter(slice), c;
    while ((c = pwm_get_counter(slice)) >= last) last = c;
}

// CAP <n_words> [trig_off burst_cycles [f0_hz [f1_hz]]]: one frame of all pins.
// With a burst, a square wave on the transmitter starts when trig_off words have
// been captured (the header holds the word index it actually started at).
// Default 40 kHz; f0 alone = that tone; f0 f1 = linear chirp over the burst.
static void cmd_cap(const char *args) {
    unsigned long n_words = 0, trig_off = 0, burst = 0, f0 = BURST_HZ, f1 = 0;
    int got = sscanf(args, "%lu %lu %lu %lu %lu", &n_words, &trig_off, &burst, &f0, &f1);
    if (got < 1 || n_words == 0 || n_words > CAP_MAX_WORDS) {
        printf("ERR CAP n_words must be 1..%u\n", CAP_MAX_WORDS);
        return;
    }
    if (got < 2) trig_off = 0;
    if (got < 3) burst = 0;
    if (got < 4) f0 = BURST_HZ;
    if (got < 5) f1 = f0;
    if (burst > BURST_MAX_CYCLES || f0 < BURST_MIN_HZ || f0 > BURST_MAX_HZ || f1 < BURST_MIN_HZ ||
        f1 > BURST_MAX_HZ) {
        printf("ERR CAP burst <= %u cycles, %u..%u Hz\n", BURST_MAX_CYCLES, BURST_MIN_HZ, BURST_MAX_HZ);
        return;
    }
    if (burst > 0 && trig_off >= n_words) burst = 0;

    unlatch_pins();
    uint slice = tx_slice();
    if (burst > 0) {
        burst_plan(burst, f0, f1);
        burst_prepare(f0);
        burst_set(slice, 0);
    }

    uint64_t t_us;
    uint32_t irq = save_and_disable_interrupts();
    // Discard stale FIFO contents, then start DMA before the 8-deep FIFO refills (~2.5 us)
    while (!pio_sm_is_rx_fifo_empty(pdm_pio, pdm_sm)) (void)pio_sm_get(pdm_pio, pdm_sm);
    dma_channel_set_write_addr(dma_chan, frame_buf, false);
    dma_channel_set_trans_count(dma_chan, n_words, true);
    t_us = time_us_64();
    restore_interrupts(irq);

    uint32_t trig_actual = 0;
    if (burst > 0) {
        irq = save_and_disable_interrupts();
        while (n_words - dma_channel_hw_addr(dma_chan)->transfer_count < trig_off) tight_loop_contents();
        pwm_set_enabled(slice, true);
        tx_route(true);
        trig_actual = n_words - dma_channel_hw_addr(dma_chan)->transfer_count;
        for (uint32_t i = 1; i < burst; i++) {
            burst_set(slice, i); // latched at the end of the current cycle
            pwm_wait_wrap(slice);
        }
        pwm_wait_wrap(slice); // end of the last cycle
        tx_route(false);
        pwm_set_enabled(slice, false);
        restore_interrupts(irq);
    }
    dma_channel_wait_for_finish_blocking(dma_chan);

    frame_header_t h;
    memcpy(h.magic, "MICF", 4);
    h.version = FRAME_VERSION;
    h.header_len = sizeof h;
    h.frame_id = ++frame_id;
    h.pico_time_us = t_us;
    h.n_words = n_words;
    h.clkdiv = (uint16_t)pdm_clkdiv;
    h.sysclk_khz = clock_get_hz(clk_sys) / 1000;
    h.trigger_offset_words = burst > 0 ? trig_actual : trig_off;
    h.burst_cycles = (uint16_t)burst;
    h.mask = DATA_MASK;
    h.crc32 = crc32_calc((const uint8_t *)frame_buf, n_words * 4);

    stdio_flush();
    stdio_usb.out_chars((const char *)&h, sizeof h);
    stdio_usb.out_chars((const char *)frame_buf, (int)(n_words * 4));
    stdio_flush();
}

static void stream_init(void) {
    tap_sm = pio_claim_unused_sm(pdm_pio, true);
    tap_off_fall = pio_add_program(pdm_pio, &pdm_tap_fall_program);
    tap_off_rise = pio_add_program(pdm_pio, &pdm_tap_rise_program);
    stream_dma_chan = dma_claim_unused_channel(true);
}

// STREAM <gpio> <R|F> <n_words>: stream one pin's PDM bits (32 per word).
// Sends "STREAM <n_words>\n", n_words*4 raw bytes, then "END crc=<hex> overrun=<0|1>\n".
static void cmd_stream(const char *args) {
    unsigned long pin = 0, n_words = 0;
    char edge = 0;
    if (sscanf(args, "%lu %c %lu", &pin, &edge, &n_words) != 3 || pin > 31 ||
        !(DATA_MASK & (1u << pin)) || (edge != 'R' && edge != 'F') || n_words == 0) {
        printf("ERR STREAM <gpio> <R|F> <n_words>\n");
        return;
    }
    uint off = edge == 'F' ? tap_off_fall : tap_off_rise;
    pio_sm_config c = edge == 'F' ? pdm_tap_fall_program_get_default_config(off)
                                  : pdm_tap_rise_program_get_default_config(off);
    sm_config_set_in_pins(&c, pin);
    sm_config_set_in_shift(&c, true, true, 32);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    pio_sm_init(pdm_pio, tap_sm, off, &c);

    dma_channel_config dc = dma_channel_get_default_config(stream_dma_chan);
    channel_config_set_transfer_data_size(&dc, DMA_SIZE_32);
    channel_config_set_read_increment(&dc, false);
    channel_config_set_write_increment(&dc, true);
    channel_config_set_ring(&dc, true, STREAM_RING_BITS);
    channel_config_set_dreq(&dc, pio_get_dreq(pdm_pio, tap_sm, false));
    dma_channel_configure(stream_dma_chan, &dc, frame_buf, &pdm_pio->rxf[tap_sm], n_words, true);

    printf("STREAM %lu\n", n_words);
    stdio_flush();
    pio_sm_set_enabled(pdm_pio, tap_sm, true);

    uint32_t sent = 0, crc = 0xFFFFFFFFu;
    bool overrun = false;
    while (sent < n_words) {
        uint32_t done = n_words - dma_channel_hw_addr(stream_dma_chan)->transfer_count;
        uint32_t avail = done - sent;
        if (avail > STREAM_RING_WORDS - 256) overrun = true;
        if (avail == 0) continue;
        uint32_t idx = sent % STREAM_RING_WORDS;
        uint32_t chunk = avail;
        if (chunk > STREAM_RING_WORDS - idx) chunk = STREAM_RING_WORDS - idx;
        if (chunk > 1024) chunk = 1024;
        const uint8_t *p = (const uint8_t *)&frame_buf[idx];
        for (uint32_t i = 0; i < chunk * 4; i++) crc = crc_table[(crc ^ p[i]) & 0xFF] ^ (crc >> 8);
        stdio_usb.out_chars((const char *)p, (int)(chunk * 4));
        sent += chunk;
    }
    pio_sm_set_enabled(pdm_pio, tap_sm, false);
    dma_channel_abort(stream_dma_chan);
    printf("END crc=%08lx overrun=%d\n", (unsigned long)(crc ^ 0xFFFFFFFFu), overrun);
}

// Count rising edges on `pin` (odd = PWM channel B) over gate_cycles sysclk cycles.
// hyst=false turns the input Schmitt trigger off so ringing double-counts more readily.
// PWM slice in B_RISING mode counts edges (16-bit, wraps tracked by polling);
// SysTick on the processor clock times the gate, interrupts off.
static uint32_t count_edges(uint pin, bool hyst, uint32_t gate_cycles) {
    uint slice = pwm_gpio_to_slice_num(pin);
    pwm_config pc = pwm_get_default_config();
    pwm_config_set_clkdiv_mode(&pc, PWM_DIV_B_RISING);
    pwm_config_set_clkdiv_int(&pc, 1);
    pwm_config_set_wrap(&pc, 0xFFFF);
    pwm_init(slice, &pc, false);
    pwm_set_counter(slice, 0);
    gpio_set_function(pin, GPIO_FUNC_PWM);
    gpio_set_input_hysteresis_enabled(pin, hyst);

    uint32_t irq = save_and_disable_interrupts();
    systick_hw->csr = 0;
    systick_hw->rvr = 0x00FFFFFF;
    systick_hw->cvr = 0;
    systick_hw->csr = M33_SYST_CSR_CLKSOURCE_BITS | M33_SYST_CSR_ENABLE_BITS;

    uint32_t wraps = 0;
    uint16_t last = 0;
    pwm_set_enabled(slice, true);
    while ((0x00FFFFFFu - systick_hw->cvr) < gate_cycles) {
        uint16_t now = pwm_get_counter(slice);
        if (now < last) wraps++;
        last = now;
    }
    pwm_set_enabled(slice, false);
    uint16_t final = pwm_get_counter(slice);
    if (final < last) wraps++;
    systick_hw->csr = 0;
    restore_interrupts(irq);

    gpio_set_input_hysteresis_enabled(pin, true);
    gpio_init(pin);
    gpio_pull_down(pin);
    return wraps * 65536u + final;
}

static void clktest_one(uint pin, bool hyst, uint32_t period_cycles) {
    uint32_t sys = clock_get_hz(clk_sys);
    uint32_t gate = sys / 1000u * CLKTEST_GATE_MS;
    uint32_t expected = (uint32_t)((uint64_t)gate / period_cycles);
    uint32_t edges = count_edges(pin, hyst, gate);
    int32_t err = (int32_t)edges - (int32_t)expected;
    printf("CLKTEST pin=%u hyst=%d period=%lu clkdiv=%lu freq_hz=%lu gate_ms=%d edges=%lu expected=%lu err=%ld %s\n",
           pin, (int)hyst, (unsigned long)period_cycles, (unsigned long)pdm_clkdiv,
           (unsigned long)pdm_freq_hz(),
           CLKTEST_GATE_MS, (unsigned long)edges, (unsigned long)expected, (long)err,
           (err >= -2 && err <= 2) ? "PASS" : "FAIL");
}

// CLKTEST [pin] [S|N]: GP27 (or a buffered copy) jumpered to an odd pin.
// Re-runs the wake sequence with a measurement in each phase. S = Schmitt on (default), N = off.
static void cmd_clktest(const char *args) {
    unsigned long pin = CLKTEST_PIN;
    char h = 'S';
    sscanf(args, "%lu %c", &pin, &h);
    if (pin > 29 || !(pin & 1) || (CLK_PINS_MASK & (1u << pin)) || (PWR_MASK & (1u << pin))) {
        printf("ERR CLKTEST pin must be an odd input pin\n");
        return;
    }
    pdm_set_period(PDM_PERIOD_STARTUP);
    sleep_ms(STARTUP_HOLD_MS);
    clktest_one(pin, h != 'N', PDM_PERIOD_STARTUP);
    pdm_set_period(PDM_PERIOD_RUN);
    sleep_ms(SWITCH_SETTLE_MS);
    clktest_one(pin, h != 'N', PDM_PERIOD_RUN);
}

static uint32_t pwr_state(void) {
    uint32_t s = 0;
    for (uint pin = 0; pin < 32; pin++)
        if ((PWR_MASK & (1u << pin)) && gpio_get_out_level(pin)) s |= 1u << pin;
    return s;
}

static void cmd_info(void) {
    printf("INFO fw=%s git=%s sysclk_khz=%lu clkdiv=%lu instr_per_clk=%d pdm_hz=%lu "
           "mask=0x%08lX edge=%s clk_pins=0x%08lX trig_pin=%d pwr_mask=0x%08lX pwr=0x%08lX max_words=%u\n",
           FW_VERSION, GIT_HASH, (unsigned long)(clock_get_hz(clk_sys) / 1000),
           (unsigned long)pdm_clkdiv, INSTR_PER_CLK, (unsigned long)pdm_freq_hz(),
           (unsigned long)DATA_MASK, EDGE_NAME, (unsigned long)CLK_PINS_MASK, PIN_TRIGGER, (unsigned long)PWR_MASK,
           (unsigned long)pwr_state(), CAP_MAX_WORDS);
}

static void clock_stop_low(void) {
    clocks_stop_low();
}

// POWER 0 | POWER 1 | POWER CYCLE [off_ms] | POWER MASK <hex> [off_ms]
// Acts on the power pins in PWR_MASK. MASK powers exactly those pins (after an
// all-off reset), for finding which tiles sit on which power chain.
// The clock is held low whenever VDD changes so no tile runs from its clock pin.
static void cmd_power(const char *args) {
    unsigned long off_ms = MIC_PWR_OFF_MS;
    uint32_t target = 0;
    bool off = false, on = false;
    if (strncmp(args, "CYCLE", 5) == 0) {
        sscanf(args + 5, "%lu", &off_ms);
        off = on = true;
        target = PWR_MASK;
    } else if (strncmp(args, "MASK", 4) == 0) {
        unsigned long mask = 0;
        if (sscanf(args + 4, "%lx %lu", &mask, &off_ms) < 1 || (mask & ~PWR_MASK)) {
            printf("ERR POWER MASK <hex within 0x%08lX> [off_ms]\n", (unsigned long)PWR_MASK);
            return;
        }
        target = mask;
        off = true;
        on = target != 0;
    } else if (strcmp(args, "0") == 0) {
        off = true;
    } else if (strcmp(args, "1") == 0) {
        on = true;
        target = PWR_MASK;
    } else {
        printf("ERR POWER 0|1|CYCLE [off_ms]|MASK <hex> [off_ms]\n");
        return;
    }
    if (off) {
        clock_stop_low();
        gpio_put_masked(PWR_MASK, 0);
        if (on) sleep_ms(off_ms);
    }
    if (on) {
        clock_stop_low();
        gpio_put_masked(PWR_MASK, target);
        sleep_ms(MIC_PWR_SETTLE_MS);
        clocks_run();
        pdm_wake_sequence();
        unlatch_pins();
    }
    printf("POWER pwr=0x%08lX\n", (unsigned long)pwr_state());
}

// PULL <gpio> U|D|N: change a data pin's pull (wiring diagnosis).
static void cmd_pull(const char *args) {
    unsigned long pin = 0;
    char p = 0;
    if (sscanf(args, "%lu %c", &pin, &p) != 2 || pin > 31 || !(DATA_MASK & (1u << pin)) ||
        (p != 'U' && p != 'D' && p != 'N')) {
        printf("ERR PULL <gpio> U|D|N\n");
        return;
    }
    gpio_set_pulls(pin, p == 'U', p == 'D');
    printf("PULL %lu %c\n", pin, p);
}

static void cmd_unlatch(void) {
    unlatch_pins();
    printf("UNLATCH OK\n");
}

// Stop the clock (mic -> sleep), then the datasheet wake sequence.
static void cmd_wake(unsigned long stop_ms) {
    clocks_stop_low();
    sleep_ms(stop_ms);
    pdm_set_period(PDM_PERIOD_STARTUP);
    clocks_run();
    sleep_ms(STARTUP_HOLD_MS);
    pdm_set_period(PDM_PERIOD_RUN);
    sleep_ms(SWITCH_SETTLE_MS);
    printf("WAKE OK stop_ms=%lu\n", stop_ms);
}

// TONE <hz>: continuous square wave on TRIGGER (GP28) via PWM; TONE 0 = off.
// Bench test for the transmitter; replaced later by a sample-locked PIO burst.
static void cmd_tone(unsigned long hz) {
    uint slice = tx_slice();
    if (hz == 0) {
        pwm_set_enabled(slice, false);
        tx_route(false);
        printf("TONE off\n");
        return;
    }
    uint32_t sys = clock_get_hz(clk_sys);
    uint32_t period = sys / hz;
    if (hz < 2300 || period < 2) {
        printf("ERR TONE hz out of range\n");
        return;
    }
    tx_prepare(hz);
    tx_route(true);
    pwm_set_enabled(slice, true);
    printf("TONE hz=%lu actual_hz=%.3f tx=%c\n", hz, (double)sys / period, tx_mode);
}

// TX S|D: transmitter on GP28 (single-ended) or GP20/GP21 (antiphase, 2x swing).
static void cmd_tx(const char *args) {
    if (args[0] != 'S' && args[0] != 'D') {
        printf("ERR TX S|D\n");
        return;
    }
    pwm_set_enabled(tx_slice(), false);
    tx_route(false);
    tx_mode = args[0];
    printf("TX %c\n", tx_mode);
}

static void cmd_clkdrive(const char *args) {
    unsigned long pin = 0, ma = 0;
    char sl = 0;
    if (sscanf(args, "%lu %lu %c", &pin, &ma, &sl) != 3 || pin > 31 || !(CLK_PINS_MASK & (1u << pin)) ||
        (sl != 'S' && sl != 'F')) {
        printf("ERR CLKDRIVE <clock gpio> <2|4|8|12> <S|F>\n");
        return;
    }
    clock_pin_drive(pin, ma, sl == 'F');
    printf("CLKDRIVE %lu drive=%d slew=%s\n", pin, (int)gpio_get_drive_strength(pin),
           gpio_get_slew_rate(pin) == GPIO_SLEW_RATE_FAST ? "fast" : "slow");
}

static void handle_line(char *line) {
    if (strcmp(line, "PING") == 0) {
        printf("PONG\n");
    } else if (strcmp(line, "INFO") == 0) {
        cmd_info();
    } else if (strncmp(line, "STREAM ", 7) == 0) {
        cmd_stream(line + 7);
    } else if (strncmp(line, "TONE ", 5) == 0) {
        cmd_tone(strtoul(line + 5, NULL, 10));
    } else if (strncmp(line, "WAKE", 4) == 0) {
        unsigned long ms = 50;
        sscanf(line + 4, "%lu", &ms);
        cmd_wake(ms);
    } else if (strncmp(line, "PULL ", 5) == 0) {
        cmd_pull(line + 5);
    } else if (strncmp(line, "POWER ", 6) == 0) {
        cmd_power(line + 6);
    } else if (strcmp(line, "UNLATCH") == 0) {
        cmd_unlatch();
    } else if (strncmp(line, "CLKTEST", 7) == 0) {
        cmd_clktest(line + 7);
    } else if (strncmp(line, "TX ", 3) == 0) {
        cmd_tx(line + 3);
    } else if (strncmp(line, "CLKDRIVE ", 9) == 0) {
        cmd_clkdrive(line + 9);
    } else if (strncmp(line, "CAP ", 4) == 0) {
        cmd_cap(line + 4);
    } else if (line[0] != '\0') {
        printf("ERR unknown command\n");
    }
}

int main(void) {
    stdio_init_all();
    crc32_init();
    mic_power_init();
    pdm_init(); // clock starts here and never stops
    cap_dma_init();
    stream_init();

    tx_pins_init();

    // Clock loopback input: gpio_init clears pad isolation so captures see it
    // (bit CLKTEST_PIN) from boot, not only after the first CLKTEST.
    gpio_init(CLKTEST_PIN);
    gpio_pull_down(CLKTEST_PIN);

    char line[64];
    size_t n = 0;
    while (true) {
        int ch = getchar_timeout_us(100000);
        if (ch == PICO_ERROR_TIMEOUT) continue;
        if (ch == '\r' || ch == '\n') {
            line[n] = '\0';
            handle_line(line);
            n = 0;
        } else if (n < sizeof line - 1) {
            line[n++] = (char)ch;
        }
    }
}
