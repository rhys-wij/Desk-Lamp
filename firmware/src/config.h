#pragma once

#define FW_VERSION "0.2.0"

#define PIN_DATA_BASE 0
#define PIN_CLOCK 27
#define PIN_TRIGGER 28
// Extra PDM clock outputs driven straight from the Pico (one per harness clock
// chain), phase-locked to PIN_CLOCK: GP14+GP15 from one SM, GP22 from another.
#define PIN_CLK_PAIR_BASE 14 // GP14, GP15
#define PIN_CLK_SINGLE 22
#define CLK_PINS_MASK ((1u << PIN_CLOCK) | (3u << PIN_CLK_PAIR_BASE) | (1u << PIN_CLK_SINGLE))
#define DATA_MASK 0x00001FFFu // GP0-12: one L/R tile pair per pin

// Mic tile VDD straight from GPIOs, one power chain per pin (~1 mA per tile).
#define PWR_MASK 0x000F0000u // GP16-19

// Differential transmitter option (TX D): transducer between GP20 and GP21,
// driven in antiphase by one PWM slice (A normal, B inverted) = 2x voltage swing.
#define PIN_TX_A 20
#define PIN_TX_B 21
#define MIC_PWR_OFF_MS 200 // off time for a power cycle (decoupling caps must drain)
#define MIC_PWR_SETTLE_MS 10 // VDD up before the clock starts

// PDM clock period in sysclk cycles (150 MHz sysclk).
// 64 -> 2.34375 MHz (startup), 48 -> 3.125 MHz (ultrasonic).
#define PDM_PERIOD_STARTUP 64
#define PDM_PERIOD_RUN 48
#define STARTUP_HOLD_MS 60
#define SWITCH_SETTLE_MS 15

#define PDM_EDGE_RISING 0
#define PDM_EDGE_FALLING 1
#define PDM_EDGE_BOTH 2
#ifndef PDM_SAMPLE_EDGE
#define PDM_SAMPLE_EDGE PDM_EDGE_FALLING
#endif

// CAP burst frequency on TRIGGER (150 MHz / 3750 = exactly 40 kHz).
#define BURST_HZ 40000u

// CLKTEST: buffered clock looped back to this pin. Must be odd (PWM channel B input).
#define CLKTEST_PIN 13 // loopback wire from a clock buffer output
#define CLKTEST_GATE_MS 100

// Frame buffer: 96k words = 384 KB of the 520 KB SRAM.
// 20 ms = 62 500 words single-edge, 125 000 words both-edge (so max ~15 ms in BOTH).
#ifndef CAP_MAX_WORDS
#define CAP_MAX_WORDS 96000u
#endif
