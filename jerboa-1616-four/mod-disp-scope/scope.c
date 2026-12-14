// scope.c - Dual-channel oscilloscope firmware for Display MCU "D" (U5,
// ATtiny1616-MNR) driving the top-edge 180-deg rotated 128x64 SSD1306 OLED.
//
// Inputs on J7 ("SCOPE IN"):
//   - A (Left 4 pins)  -> PA7 (ADC0 AIN7, 51k pulldown to 0V)
//   - B (Right 4 pins) -> PA4 (ADC0 AIN4, 51k pulldown to 0V)
//   - PUSH (SW1)       -> PC0 (active-low: hold to freeze/pause trace)
//
// Horizontal Sweep Rate:
//   - 200 Hz wave draws 1.00 cycle across 128 pixels -> T_screen = 5.000 ms
//   - 2000 Hz wave draws 10.0 cycles across 128 pixels
//   - Sample rate = 128 / 5.000 ms = 25,600 Hz (39.0625 us / pixel)
//   - At 20.000 MHz CLK_PER, TCB0 period = 781 clocks (CCMP = 780) -> 25,608.2 Hz
//     (4.9984 ms across 128 px, within 0.032% = 1/25th of a pixel!).
//
// Vertical Scale:
//   - 8-bit ADC0 against internal VREF = +4.34 V (matching voice DAC full-scale),
//     mapped across y = 62 (0.00 V, bottom) to y = 1 (>= +4.34 V, top).
//   - A and B each draw an independent continuous 1px connected trace across x=0..127.

#include "../firmware/jerboa1616.h"

#define PIN_SCL_bm (1U << 0) // PB0
#define PIN_SDA_bm (1U << 1) // PB1

// ~377 kHz I2C SCL at 20 MHz CLK_PER (fast >35 FPS screen updates).
#define TWI_MBAUD_377KHZ 20U

// 20,000,000 Hz / 25,600 Hz = 781.25 clocks/sample -> CCMP = 781 - 1 = 780.
#define TCB0_PERIOD_25K6HZ (781U - 1U)

// Max rising-edge trigger wait = 320 sample ticks (~12.5 ms, locks down to ~80 Hz;
// slower LFOs or DC signals auto-trigger smoothly without freezing).
#define TRIGGER_TIMEOUT_TICKS 320U
#define TRIGGER_MIN_SPAN      14U // ~0.24 Vpp minimum swing to engage edge trigger

static uint8_t g_fb[1024];     // 128x64 1-bpp SSD1306 framebuffer
static uint8_t g_samp_a[128];  // Captured sweep for SCOPE IN A
static uint8_t g_samp_b[128];  // Captured sweep for SCOPE IN B
static uint8_t g_oled_addr7 = 0x3CU;

static void delay_ms_approx(uint16_t ms) {
  while (ms-- > 0U) {
    jerboa_delay_cycles_approx(5000U); // 1.0 ms @ 20 MHz
  }
}

// ---------------------------------------------------------------------------
// Hardware TWI0 I2C + SSD1306 (180-deg rotated: 0xA0, 0xC0)
// ---------------------------------------------------------------------------

static void twi0_init(void) {
  PORTB_PIN0CTRL = PORT_PULLUPEN_bm;
  PORTB_PIN1CTRL = PORT_PULLUPEN_bm;

  VPORTB_DIR &= (uint8_t)~(PIN_SCL_bm | PIN_SDA_bm);
  for (uint8_t i = 0; i < 9U; i++) {
    if ((VPORTB_IN & PIN_SDA_bm) != 0U) {
      break;
    }
    VPORTB_OUT &= (uint8_t)~PIN_SCL_bm;
    VPORTB_DIR |= PIN_SCL_bm;
    jerboa_delay_cycles_approx(40U);
    VPORTB_DIR &= (uint8_t)~PIN_SCL_bm;
    jerboa_delay_cycles_approx(40U);
  }

  TWI0_MCTRLA = 0x00;
  TWI0_MCTRLB = TWI_FLUSH_bm;
  TWI0_MBAUD = TWI_MBAUD_377KHZ;
  TWI0_MCTRLA = TWI_ENABLE_bm;
  TWI0_MSTATUS = TWI_BUSSTATE_IDLE_gc | TWI_RIF_bm | TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm;
}

static bool twi0_wait_wif(void) {
  uint16_t guard = 20000U;
  while ((TWI0_MSTATUS & (TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm)) == 0U) {
    if (--guard == 0U) {
      TWI0_MSTATUS = TWI_BUSSTATE_IDLE_gc | TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm;
      return false;
    }
  }
  if ((TWI0_MSTATUS & (TWI_BUSERR_bm | TWI_ARBLOST_bm)) != 0U) {
    TWI0_MSTATUS = TWI_BUSSTATE_IDLE_gc | TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm;
    return false;
  }
  return true;
}

static bool twi0_start_write(uint8_t addr7) {
  TWI0_MADDR = (uint8_t)(addr7 << 1);
  if (!twi0_wait_wif()) {
    return false;
  }
  if ((TWI0_MSTATUS & TWI_RXACK_bm) != 0U) {
    TWI0_MCTRLB = TWI_MCMD_STOP_gc;
    return false;
  }
  return true;
}

static bool twi0_write_byte(uint8_t b) {
  TWI0_MDATA = b;
  if (!twi0_wait_wif()) {
    return false;
  }
  if ((TWI0_MSTATUS & TWI_RXACK_bm) != 0U) {
    TWI0_MCTRLB = TWI_MCMD_STOP_gc;
    return false;
  }
  return true;
}

static void twi0_stop(void) {
  TWI0_MCTRLB = TWI_MCMD_STOP_gc;
  jerboa_delay_cycles_approx(20U);
}

static bool ssd1306_send_cmds(const uint8_t *cmds, uint8_t len) {
  if (!twi0_start_write(g_oled_addr7)) {
    return false;
  }
  if (!twi0_write_byte(0x00U)) {
    return false;
  }
  for (uint8_t i = 0; i < len; i++) {
    if (!twi0_write_byte(cmds[i])) {
      return false;
    }
  }
  twi0_stop();
  return true;
}

static const uint8_t SSD1306_INIT_180DEG[] = {
    0xAE,       // Display OFF
    0xD5, 0x80, // Clock divide ratio / osc freq
    0xA8, 0x3F, // Multiplex ratio = 63 (128x64)
    0xD3, 0x00, // Display offset = 0
    0x40,       // Start line = 0
    0x8D, 0x14, // Enable charge pump
    0x20, 0x00, // Horizontal memory addressing mode
    0xA0,       // 180-deg rotated X: col 0 -> SEG0
    0xC0,       // 180-deg rotated Y: COM0 -> COM63
    0xDA, 0x12, // COM pins hardware config for 128x64
    0x81, 0xCF, // Contrast
    0xD9, 0xF1, // Pre-charge period
    0xDB, 0x40, // VCOMH deselect level
    0xA4,       // Output follows RAM
    0xA6,       // Normal display
    0x2E,       // Deactivate scroll
    0xAF,       // Display ON
};

static void ssd1306_init(void) {
  if (twi0_start_write(0x3CU)) {
    twi0_stop();
    g_oled_addr7 = 0x3CU;
  } else if (twi0_start_write(0x3DU)) {
    twi0_stop();
    g_oled_addr7 = 0x3DU;
  }
  (void)ssd1306_send_cmds(SSD1306_INIT_180DEG, (uint8_t)sizeof(SSD1306_INIT_180DEG));
}

static void ssd1306_flush(void) {
  static const uint8_t win_cmds[] = {
      0x21, 0x00, 0x7F, // Column 0..127
      0x22, 0x00, 0x07, // Page 0..7
  };
  (void)ssd1306_send_cmds(win_cmds, (uint8_t)sizeof(win_cmds));

  if (!twi0_start_write(g_oled_addr7)) {
    return;
  }
  if (!twi0_write_byte(0x40U)) {
    return;
  }
  for (uint16_t i = 0; i < 1024U; i++) {
    if (!twi0_write_byte(g_fb[i])) {
      return;
    }
  }
  twi0_stop();
}

// ---------------------------------------------------------------------------
// Fast 8-bit ADC0 Sampling & 25.600 kHz Dual-Channel Capture
// ---------------------------------------------------------------------------

static inline uint8_t adc_sample8(uint8_t muxpos) {
  ADC0_MUXPOS = muxpos;
  ADC0_INTFLAGS = ADC_RESRDY_bm;
  ADC0_COMMAND = ADC_STCONV_bm;
  while ((ADC0_INTFLAGS & ADC_RESRDY_bm) == 0U) {
  }
  uint8_t lo = ADC0_RESL;
  (void)ADC0_RESH; // release 16-bit latch & clear RESRDY
  return lo;
}

static inline void wait_next_25k6_tick(void) {
  while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
  }
  TCB0_INTFLAGS = TCB_CAPT_bm;
}

// Captures 128 pairs of (A, B) at 25.6 kHz (5.000 ms across 128 columns).
// Uses rising-edge auto-triggering on trig_mux (if trig_enable is true) with
// a 12.5 ms timeout so periodic audio waves stand rock-still while slow LFOs
// and DC voltages roll smoothly in real time.
static void capture_sweep(bool trig_enable, uint8_t trig_mux, uint8_t trig_mid) {
  // Synchronize to TCB0 tick boundary.
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;

  if (trig_enable) {
    uint8_t low_arm = (trig_mid > 6U) ? (uint8_t)(trig_mid - 6U) : 0U;
    bool armed = false;
    for (uint16_t t = 0; t < TRIGGER_TIMEOUT_TICKS; t++) {
      wait_next_25k6_tick();
      uint8_t v = adc_sample8(trig_mux);
      if (!armed) {
        if (v <= low_arm) {
          armed = true;
        }
      } else {
        if (v >= trig_mid) {
          // Rising edge found! Record sample 0 right on this tick.
          if (trig_mux == JERBOA_AIN_A) {
            g_samp_a[0] = v;
            g_samp_b[0] = adc_sample8(JERBOA_AIN_B);
          } else {
            g_samp_b[0] = v;
            g_samp_a[0] = adc_sample8(JERBOA_AIN_A);
          }
          ADC0_MUXPOS = JERBOA_AIN_A;
          for (uint8_t x = 1U; x < 128U; x++) {
            wait_next_25k6_tick();
            g_samp_a[x] = adc_sample8(JERBOA_AIN_A);
            g_samp_b[x] = adc_sample8(JERBOA_AIN_B);
          }
          return;
        }
      }
    }
  }

  // Auto-trigger fallback (DC / slow LFO): capture all 128 samples immediately.
  for (uint8_t x = 0; x < 128U; x++) {
    wait_next_25k6_tick();
    g_samp_a[x] = adc_sample8(JERBOA_AIN_A);
    g_samp_b[x] = adc_sample8(JERBOA_AIN_B);
  }
}

// ---------------------------------------------------------------------------
// Framebuffer Rendering
// ---------------------------------------------------------------------------

static inline void fb_clear(void) {
  for (uint16_t i = 0; i < 1024U; i++) {
    g_fb[i] = 0x00U;
  }
}

static inline void fb_set_pixel(uint8_t x, uint8_t y) {
  uint16_t idx = ((uint16_t)(y >> 3) << 7) + (uint16_t)x;
  g_fb[idx] |= (uint8_t)(1U << (y & 7U));
}

// Maps 8-bit ADC reading (0..255 => 0.00V..+4.34V) to screen row y in 62..1.
static inline uint8_t sample_to_y(uint8_t v) {
  uint8_t dy = (uint8_t)(((uint16_t)v * 61U + 128U) >> 8);
  return (uint8_t)(62U - dy);
}

// Draws an independent continuous 1px connected trace across x = 0..127,
// and computes min/max of the captured buffer for next frame's trigger level.
static void draw_trace_and_measure(const uint8_t *samples, uint8_t *out_min, uint8_t *out_max) {
  uint8_t vmin = 255U;
  uint8_t vmax = 0U;

  uint8_t s0 = samples[0];
  vmin = s0;
  vmax = s0;
  uint8_t prev_y = sample_to_y(s0);
  fb_set_pixel(0U, prev_y);

  for (uint8_t x = 1U; x < 128U; x++) {
    uint8_t s = samples[x];
    if (s < vmin) {
      vmin = s;
    }
    if (s > vmax) {
      vmax = s;
    }

    uint8_t cur_y = sample_to_y(s);
    if (cur_y == prev_y) {
      fb_set_pixel(x, cur_y);
    } else if (cur_y < prev_y) {
      for (uint8_t y = cur_y; y < prev_y; y++) {
        fb_set_pixel(x, y);
      }
    } else {
      for (uint8_t y = (uint8_t)(prev_y + 1U); y <= cur_y; y++) {
        fb_set_pixel(x, y);
      }
    }
    prev_y = cur_y;
  }

  *out_min = vmin;
  *out_max = vmax;
}

int main(void) {
  jerboa_init_clock_20mhz();

  // Hold D's PUSH button (PC0) to freeze/pause the display if desired.
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;

  // Disable digital input buffers on analog inputs PA7 (DISP_A) and PA4 (DISP_B).
  PORTA_PIN7CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;

  // Enable internal +4.34 V reference for ADC0 (matches voice DAC full-scale).
  VREF_CTRLA = VREF_ADC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_ADC0REFEN_bm;

  // Configure 8-bit fast ADC0 at 1.25 MHz ADC clock (20 MHz / 16 -> ~9.6 us/conv).
  ADC0_CTRLB = 0x00;
  ADC0_CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV16_gc;
  ADC0_SAMPCTRL = 1U;
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_8BIT_gc;

  // Configure TCB0 for 25,600 Hz periodic sample ticks (128 px = 5.000 ms = 1 cycle @ 200 Hz).
  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_25K6HZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_25K6HZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  // Warm up ADC0 and let SSD1306 settle after power-on.
  (void)adc_sample8(JERBOA_AIN_A);
  (void)adc_sample8(JERBOA_AIN_B);
  delay_ms_approx(50U);

  twi0_init();
  ssd1306_init();

  bool trig_enable = false;
  uint8_t trig_mux = JERBOA_AIN_A;
  uint8_t trig_mid = 128U;

  for (;;) {
    // Pause capture while D's PUSH button is held down so a trace can be inspected.
    if (jerboa_push_pressed()) {
      delay_ms_approx(10U);
      continue;
    }

    capture_sweep(trig_enable, trig_mux, trig_mid);

    fb_clear();
    uint8_t min_a, max_a, min_b, max_b;
    draw_trace_and_measure(g_samp_a, &min_a, &max_a);
    draw_trace_and_measure(g_samp_b, &min_b, &max_b);
    ssd1306_flush();

    // Update rising-edge trigger source & midpoint for the next sweep:
    // Prefer triggering on A if A has an active AC waveform; else B; else auto.
    uint8_t span_a = (uint8_t)(max_a - min_a);
    uint8_t span_b = (uint8_t)(max_b - min_b);
    if (span_a >= TRIGGER_MIN_SPAN) {
      trig_enable = true;
      trig_mux = JERBOA_AIN_A;
      trig_mid = (uint8_t)(((uint16_t)min_a + (uint16_t)max_a) >> 1);
    } else if (span_b >= TRIGGER_MIN_SPAN) {
      trig_enable = true;
      trig_mux = JERBOA_AIN_B;
      trig_mid = (uint8_t)(((uint16_t)min_b + (uint16_t)max_b) >> 1);
    } else {
      trig_enable = false;
    }
  }
}
