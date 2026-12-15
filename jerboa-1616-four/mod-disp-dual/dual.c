// dual.c - Split-screen Oscilloscope (top half) + 50 Hz..15 kHz Audio FFT
// Spectrum Analyzer (bottom half) for Display MCU "D" (U5, ATtiny1616-MNR @
// 20.000 MHz) driving the 180-deg rotated 128x64 SSD1306 OLED.
//
// Screen Layout (128 x 64):
//   - Top Half    (y =  0..30): Dual-channel triggered oscilloscope (25.6 kS/s,
//                               1 cycle @ 200 Hz across 128 px). Draws separate
//                               independent 1px waveforms for SCOPE IN A and B.
//   - Separator   (y = 31)    : Clean 1px dark separator row.
//   - Bottom Half (y = 32..63): Real-time 50 Hz .. 15,000 Hz dual-band FFT of
//                               combined (A + B) audio (42 dB vertical bars +
//                               peak-hold dots + frequency ticks & labels).
//
// Controls on J7 / SW1:
//   - SCOPE IN A (PA7 / AIN7) : Scope Trace A + summed into FFT (A + B)
//   - SCOPE IN B (PA4 / AIN4) : Scope Trace B + summed into FFT (A + B)
//   - PUSH (PC0, active-low)  :
//       * Short tap (< 300 ms): toggles FFT frequency axis LOG <-> LIN
//       * Hold (>= 300 ms)    : freezes both Scope and FFT until released

#include "../firmware/jerboa1616.h"
#include "../mod-disp-fft/generated_fft_tables.h"

#define PIN_SCL_bm            (1U << 0) // PB0
#define PIN_SDA_bm            (1U << 1) // PB1
#define TWI_MBAUD_400KHZ      18U       // ~400 kHz I2C SCL @ 20 MHz

// FFT dual-band capture: 30,721.97 Hz (CCMP = 650), 1,536 ticks = 50.00 ms.
#define FFT_CAPTURE_TICKS     1536U

// Scope dual-trace capture: 25,608.2 Hz (CCMP = 780 -> 128 px = 5.00 ms = 1 cycle @ 200 Hz).
#define SCOPE_TCB0_CCMP       (781U - 1U)
#define TRIGGER_TIMEOUT_TICKS 320U
#define TRIGGER_MIN_SPAN      14U

// Bottom-half FFT bar geometry (rows y = 32..63):
//   - Bars: y = (56 - h) .. 55 for h in 1..23 (DUAL_MAX_BAR_PX = 23)
//   - Peak: y = (55 - pk) -> 54 .. 32
//   - Axis: y = 56, ticks at y = 57, 1px gap at y = 58, 3x5 labels at y = 59..63.
#define DUAL_MAX_BAR_PX       23U

// Shared 1,024-byte SRAM workspace (512 x int16_t FFT <-> 128x64 1-bpp OLED fb).
static union {
  int16_t fft[512];
  uint8_t fb[1024];
} g_work;

// Low-band decimated time samples (256 B); reused for mag_lo[0..127] after Low-Band FFT.
static uint8_t g_low_raw[256];

// Shared 256-byte buffer with non-overlapping per-frame lifetimes:
//   - Phase 2 (FFT): holds High-Band unpacked magnitudes mag_hi[0..255]
//   - Phase 3 (Scope): holds captured 128-sample sweeps samp_a[128] & samp_b[128]
static union {
  uint8_t mag_hi[256];
  struct {
    uint8_t a[128];
    uint8_t b[128];
  } scope;
} g_aux;

// Persistent FFT column ballistics across frames (0..23 px):
static uint8_t g_bar[128];
static uint8_t g_peak[128];

static uint8_t g_oled_addr7 = 0x3CU;

static void delay_ms_approx(uint16_t ms) {
  while (ms-- > 0U) {
    jerboa_delay_cycles_approx(5000U); // 1.0 ms @ 20 MHz
  }
}

// ---------------------------------------------------------------------------
// Fast Hardware 16x16 -> Q15 Signed Multiply (Atmel AVR201, zero libgcc calls)
// ---------------------------------------------------------------------------
static inline int16_t mul_q15(int16_t a, int16_t b) {
  int16_t res;
  uint8_t p1;
  uint8_t zero;
  __asm__(
      "clr   %[z]\n\t"
      "muls  %B[a], %B[b]\n\t"
      "movw  %A[res], r0\n\t"
      "mul   %A[a], %A[b]\n\t"
      "mov   %[p1], r1\n\t"
      "mulsu %B[a], %A[b]\n\t"
      "sbc   %B[res], %[z]\n\t"
      "add   %[p1], r0\n\t"
      "adc   %A[res], r1\n\t"
      "adc   %B[res], %[z]\n\t"
      "mulsu %B[b], %A[a]\n\t"
      "sbc   %B[res], %[z]\n\t"
      "add   %[p1], r0\n\t"
      "adc   %A[res], r1\n\t"
      "adc   %B[res], %[z]\n\t"
      "eor   r1, r1\n\t"
      "lsl   %[p1]\n\t"
      "rol   %A[res]\n\t"
      "rol   %B[res]\n\t"
      : [res] "=&r"(res), [p1] "=&r"(p1), [z] "=&r"(zero)
      : [a] "a"(a), [b] "a"(b)
      : "r0", "r1", "cc"
  );
  return res;
}

static inline int16_t mul_s16_u8_shr8(int16_t a, uint8_t w) {
  return mul_q15(a, (int16_t)((uint16_t)w << 7));
}

static inline uint16_t abs_s16(int16_t v) {
  if (v == -32768) {
    return 32768U;
  }
  return (v < 0) ? (uint16_t)(-v) : (uint16_t)v;
}

static uint16_t approx_hypot16(int16_t re, int16_t im) {
  uint16_t a = abs_s16(re);
  uint16_t b = abs_s16(im);
  if (a < b) {
    uint16_t t = a;
    a = b;
    b = t;
  }
  uint16_t m1 = a + (b >> 2);
  uint16_t m2 = (a - (a >> 3)) + (b >> 1);
  return (m2 > m1) ? m2 : m1;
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
  TWI0_MBAUD = TWI_MBAUD_400KHZ;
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
    if (!twi0_write_byte(g_work.fb[i])) {
      return;
    }
  }
  twi0_stop();
}

// ---------------------------------------------------------------------------
// ADC0 & TCB0 Helpers
// ---------------------------------------------------------------------------

static inline uint8_t adc_sample8(uint8_t muxpos) {
  ADC0_MUXPOS = muxpos;
  ADC0_INTFLAGS = ADC_RESRDY_bm;
  ADC0_COMMAND = ADC_STCONV_bm;
  while ((ADC0_INTFLAGS & ADC_RESRDY_bm) == 0U) {
  }
  uint8_t lo = ADC0_RESL;
  (void)ADC0_RESH;
  return lo;
}

static inline void tcb0_start_period(uint16_t ccmp) {
  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(ccmp & 0xFFU);
  TCB0_CCMPH = (uint8_t)(ccmp >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;
}

static inline void tcb0_wait_tick(void) {
  while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
  }
  TCB0_INTFLAGS = TCB_CAPT_bm;
}

// ---------------------------------------------------------------------------
// Phase 1 & 2: Combined (A + B) Dual-Band FFT (50 Hz .. 15 kHz)
// ---------------------------------------------------------------------------

static void capture_fft_dual_band(void) {
  uint16_t seed = (uint16_t)adc_sample8(JERBOA_AIN_A) + (uint16_t)adc_sample8(JERBOA_AIN_B);
  int16_t lp1 = (int16_t)(seed << 4);
  int16_t lp2 = lp1;

  uint16_t box6 = 0U;
  uint8_t dec_cnt = 0U;
  uint8_t low_idx = 0U;

  tcb0_start_period(FFT_TCB0_CCMP); // 30,721.97 Hz

  for (uint16_t tick = 0; tick < FFT_CAPTURE_TICKS; tick++) {
    tcb0_wait_tick();

    uint8_t va = adc_sample8(JERBOA_AIN_A);
    uint8_t vb = adc_sample8(JERBOA_AIN_B);
    uint16_t s = (uint16_t)va + (uint16_t)vb; // Combined A + B (0..510)

    if (tick >= (FFT_CAPTURE_TICKS - 512U)) {
      g_work.fft[tick - (FFT_CAPTURE_TICKS - 512U)] = (int16_t)s;
    }

    int16_t s_q4 = (int16_t)(s << 4);
    lp1 = (int16_t)(lp1 + ((s_q4 - lp1) >> 2));
    lp2 = (int16_t)(lp2 + ((lp1 - lp2) >> 2));
    if (lp2 > 0) {
      box6 += (uint16_t)(lp2 >> 4);
    }

    dec_cnt++;
    if (dec_cnt == FFT_LOW_DECIM) {
      dec_cnt = 0U;
      uint16_t scaled = ((box6 << 2) + box6) >> 6;
      g_low_raw[low_idx] = (scaled > 255U) ? 255U : (uint8_t)scaled;
      low_idx++;
      box6 = 0U;
    }
  }
  TCB0_CTRLA = 0x00;
}

static void compute_real_fft_mag(uint8_t log2_m, uint8_t *out_mag) {
  const uint16_t m = (uint16_t)1U << log2_m;

  uint16_t j = 0U;
  for (uint16_t i = 0U; i < m; i++) {
    if (i < j) {
      uint16_t i2 = i << 1;
      uint16_t j2 = j << 1;
      int16_t tr = g_work.fft[i2];
      int16_t ti = g_work.fft[i2 + 1U];
      g_work.fft[i2] = g_work.fft[j2];
      g_work.fft[i2 + 1U] = g_work.fft[j2 + 1U];
      g_work.fft[j2] = tr;
      g_work.fft[j2 + 1U] = ti;
    }
    uint16_t bit = m >> 1;
    while (bit > 0U && (j & bit) != 0U) {
      j ^= bit;
      bit >>= 1;
    }
    j |= bit;
  }

  const uint16_t n_real = m << 1;
  uint8_t shifts = 0U;

  for (uint8_t s = 1U; s <= log2_m; s++) {
    bool need_shift = false;
    for (uint16_t idx = 0U; idx < n_real; idx++) {
      int16_t v = g_work.fft[idx];
      if (v >= 8192 || v <= -8192) {
        need_shift = true;
        break;
      }
    }
    if (need_shift) {
      for (uint16_t idx = 0U; idx < n_real; idx++) {
        g_work.fft[idx] >>= 1;
      }
      shifts++;
    }

    uint16_t half = (uint16_t)1U << (s - 1U);
    uint16_t full = half << 1;
    uint8_t tw_step = (uint8_t)(256U >> s);

    uint8_t angle = 0U;
    for (uint16_t p = 0U; p < half; p++) {
      int16_t wr = SIN_Q15[(uint8_t)(angle + 64U)];
      int16_t wi = -SIN_Q15[angle];
      angle = (uint8_t)(angle + tw_step);

      for (uint16_t k = p; k < m; k += full) {
        uint16_t idx_a = k << 1;
        uint16_t idx_b = (k + half) << 1;

        int16_t br = g_work.fft[idx_b];
        int16_t bi = g_work.fft[idx_b + 1U];

        int16_t tr = (p == 0U) ? br : (int16_t)(mul_q15(br, wr) - mul_q15(bi, wi));
        int16_t ti = (p == 0U) ? bi : (int16_t)(mul_q15(br, wi) + mul_q15(bi, wr));

        int16_t ur = g_work.fft[idx_a];
        int16_t ui = g_work.fft[idx_a + 1U];

        g_work.fft[idx_a]      = (int16_t)(ur + tr);
        g_work.fft[idx_a + 1U] = (int16_t)(ui + ti);
        g_work.fft[idx_b]      = (int16_t)(ur - tr);
        g_work.fft[idx_b + 1U] = (int16_t)(ui - ti);
      }
    }
  }

  const uint8_t norm_shr = (uint8_t)(3U + (log2_m - shifts));
  out_mag[0] = 0U;

  const uint16_t half_m = m >> 1;
  for (uint16_t k = 1U; k <= half_m; k++) {
    uint16_t mk = m - k;
    uint16_t ik = k << 1;
    uint16_t imk = mk << 1;

    int16_t zkr  = g_work.fft[ik];
    int16_t zki  = g_work.fft[ik + 1U];
    int16_t zmkr = g_work.fft[imk];
    int16_t zmki = g_work.fft[imk + 1U];

    int16_t er  = (int16_t)(((int32_t)zkr + (int32_t)zmkr) >> 1);
    int16_t ei  = (int16_t)(((int32_t)zki - (int32_t)zmki) >> 1);
    int16_t or_ = (int16_t)(((int32_t)zki + (int32_t)zmki) >> 1);
    int16_t oi  = (int16_t)(((int32_t)zmkr - (int32_t)zkr) >> 1);

    int16_t c, s_tw;
    if (log2_m == 7U) {
      s_tw = SIN_Q15[k];
      c    = SIN_Q15[k + 64U];
    } else {
      uint8_t a0 = (uint8_t)(k >> 1);
      if ((k & 1U) == 0U) {
        s_tw = SIN_Q15[a0];
        c    = SIN_Q15[a0 + 64U];
      } else {
        s_tw = (int16_t)(((int32_t)SIN_Q15[a0] + (int32_t)SIN_Q15[a0 + 1U]) >> 1);
        c    = (int16_t)(((int32_t)SIN_Q15[a0 + 64U] + (int32_t)SIN_Q15[a0 + 65U]) >> 1);
      }
    }

    int16_t tr = (int16_t)(mul_q15(or_, c) + mul_q15(oi, s_tw));
    int16_t ti = (int16_t)(mul_q15(oi, c) - mul_q15(or_, s_tw));

    uint16_t mag_k = approx_hypot16((int16_t)(er + tr), (int16_t)(ei + ti)) >> norm_shr;
    out_mag[k] = (mag_k > 255U) ? 255U : (uint8_t)mag_k;

    if (mk != k) {
      uint16_t mag_mk = approx_hypot16((int16_t)(er - tr), (int16_t)(ti - ei)) >> norm_shr;
      out_mag[mk] = (mag_mk > 255U) ? 255U : (uint8_t)mag_mk;
    }
  }
}

static void run_ffts_and_update_bars(bool linear_axis, uint8_t frame_num) {
  // High Band (512 samples @ 30,722 Hz) -> g_aux.mag_hi[0..255]
  uint32_t sum_hi = 0U;
  for (uint16_t i = 0U; i < 512U; i++) {
    sum_hi += (uint16_t)g_work.fft[i];
  }
  int16_t mean_hi = (int16_t)(sum_hi >> 9);
  for (uint16_t i = 0U; i < 512U; i++) {
    int16_t d = (g_work.fft[i] - mean_hi) << 6;
    uint8_t w = (i < 256U) ? HANN_HALF_U8[i] : HANN_HALF_U8[511U - i];
    g_work.fft[i] = mul_s16_u8_shr8(d, w);
  }
  compute_real_fft_mag(8U, g_aux.mag_hi);

  // Low Band (256 samples @ 5,120 Hz) -> g_low_raw[0..127]
  uint16_t sum_lo = 0U;
  for (uint16_t i = 0U; i < 256U; i++) {
    sum_lo += g_low_raw[i];
  }
  int16_t mean_lo = (int16_t)(sum_lo >> 8);
  for (uint16_t i = 0U; i < 256U; i++) {
    int16_t d = ((int16_t)g_low_raw[i] - mean_lo) << 7;
    uint8_t w = (i < 128U) ? HANN_HALF_U8[i << 1] : HANN_HALF_U8[(255U - i) << 1];
    g_work.fft[i] = mul_s16_u8_shr8(d, w);
  }
  compute_real_fft_mag(7U, g_low_raw);

  // Map FFT bins -> 128 bottom-half display columns (scaled 0..23 px).
  const fft_col_map_t *cols = linear_axis ? FFT_LIN_COLS : FFT_LOG_COLS;
  bool decay_peaks = ((frame_num & 1U) == 0U);

  for (uint8_t x = 0U; x < 128U; x++) {
    fft_col_map_t c = cols[x];
    const uint8_t *src = (c.band == 0U) ? g_low_raw : g_aux.mag_hi;

    uint16_t val;
    if (c.frac8 != 0U) {
      uint16_t m0 = src[c.b0];
      uint16_t m1 = src[c.b0 + 1U];
      uint16_t w1 = c.frac8;
      uint16_t w0 = (uint16_t)(256U - w1);
      val = (m0 * w0 + m1 * w1 + 128U) >> 8;
    } else {
      uint8_t vmax = 0U;
      for (uint8_t b = c.b0; b <= c.b1; b++) {
        if (src[b] > vmax) {
          vmax = src[b];
        }
      }
      val = vmax;
    }

    if (c.gain_q6 != 64U) {
      val = (val * (uint16_t)c.gain_q6 + 32U) >> 6;
    }
    if (val > 255U) {
      val = 255U;
    }

    // Scale 0..53 dB LUT height cleanly onto 0..23 px without division:
    //   53 * 111 + 128 = 6011 -> 6011 >> 8 = 23.
    uint8_t h53 = DB_BAR_LUT[val];
    uint8_t target_h = 0U;
    if (h53 > 0U) {
      target_h = (uint8_t)(((uint16_t)h53 * 111U + 128U) >> 8);
      if (target_h == 0U) {
        target_h = 1U;
      } else if (target_h > DUAL_MAX_BAR_PX) {
        target_h = DUAL_MAX_BAR_PX;
      }
    }

    uint8_t cur = g_bar[x];
    if (target_h >= cur) {
      cur = target_h;
    } else {
      uint8_t drop = (uint8_t)(((cur - target_h) >> 2) + 1U);
      cur = (cur > target_h + drop) ? (uint8_t)(cur - drop) : target_h;
    }
    g_bar[x] = cur;

    uint8_t pk = g_peak[x];
    if (cur >= pk) {
      pk = cur;
    } else if (decay_peaks && pk > 0U) {
      pk--;
    }
    g_peak[x] = pk;
  }
}

// ---------------------------------------------------------------------------
// Phase 3: Separate Dual-Channel Oscilloscope Capture (25.6 kS/s, 200 Hz/screen)
// ---------------------------------------------------------------------------

static void capture_scope_sweep(bool trig_enable, uint8_t trig_mux, uint8_t trig_mid) {
  tcb0_start_period(SCOPE_TCB0_CCMP); // 25,608.2 Hz

  if (trig_enable) {
    uint8_t low_arm = (trig_mid > 6U) ? (uint8_t)(trig_mid - 6U) : 0U;
    bool armed = false;
    for (uint16_t t = 0; t < TRIGGER_TIMEOUT_TICKS; t++) {
      tcb0_wait_tick();
      uint8_t v = adc_sample8(trig_mux);
      if (!armed) {
        if (v <= low_arm) {
          armed = true;
        }
      } else if (v >= trig_mid) {
        if (trig_mux == JERBOA_AIN_A) {
          g_aux.scope.a[0] = v;
          g_aux.scope.b[0] = adc_sample8(JERBOA_AIN_B);
        } else {
          g_aux.scope.b[0] = v;
          g_aux.scope.a[0] = adc_sample8(JERBOA_AIN_A);
        }
        for (uint8_t x = 1U; x < 128U; x++) {
          tcb0_wait_tick();
          g_aux.scope.a[x] = adc_sample8(JERBOA_AIN_A);
          g_aux.scope.b[x] = adc_sample8(JERBOA_AIN_B);
        }
        TCB0_CTRLA = 0x00;
        return;
      }
    }
  }

  for (uint8_t x = 0; x < 128U; x++) {
    tcb0_wait_tick();
    g_aux.scope.a[x] = adc_sample8(JERBOA_AIN_A);
    g_aux.scope.b[x] = adc_sample8(JERBOA_AIN_B);
  }
  TCB0_CTRLA = 0x00;
}

// ---------------------------------------------------------------------------
// Phase 4: Split-Screen Framebuffer Rendering (Top Scope + Bottom FFT)
// ---------------------------------------------------------------------------

static inline void fb_clear(void) {
  for (uint16_t i = 0U; i < 1024U; i++) {
    g_work.fb[i] = 0x00U;
  }
}

static inline void fb_set_pixel(uint8_t x, uint8_t y) {
  if (x >= 128U || y >= 64U) {
    return;
  }
  uint16_t idx = ((uint16_t)(y >> 3) << 7) + (uint16_t)x;
  g_work.fb[idx] |= (uint8_t)(1U << (y & 7U));
}

// Maps 8-bit ADC reading (0..255 => 0.00V..+4.34V) into top-half rows y = 30..0.
static inline uint8_t scope_sample_to_y(uint8_t v) {
  uint8_t dy = (uint8_t)(((uint16_t)v * 30U + 128U) >> 8);
  return (uint8_t)(30U - dy);
}

static void draw_scope_trace(const uint8_t *samples, uint8_t *out_min, uint8_t *out_max) {
  uint8_t s0 = samples[0];
  uint8_t vmin = s0;
  uint8_t vmax = s0;
  uint8_t prev_y = scope_sample_to_y(s0);
  fb_set_pixel(0U, prev_y);

  for (uint8_t x = 1U; x < 128U; x++) {
    uint8_t s = samples[x];
    if (s < vmin) {
      vmin = s;
    }
    if (s > vmax) {
      vmax = s;
    }

    uint8_t cur_y = scope_sample_to_y(s);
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

enum {
  GLYPH_0 = 0,
  GLYPH_1 = 1,
  GLYPH_2 = 2,
  GLYPH_5 = 3,
  GLYPH_K = 4,
  GLYPH_L = 5,
  GLYPH_O = 6,
  GLYPH_G = 7,
  GLYPH_I = 8,
  GLYPH_N = 9,
};

static const uint8_t MICRO_FONT_3X5[10][3] = {
    {0x1FU, 0x11U, 0x1FU}, // 0
    {0x12U, 0x1FU, 0x10U}, // 1
    {0x1DU, 0x15U, 0x17U}, // 2
    {0x17U, 0x15U, 0x1DU}, // 5
    {0x1FU, 0x04U, 0x1BU}, // K
    {0x1FU, 0x10U, 0x10U}, // L
    {0x1FU, 0x11U, 0x1FU}, // O
    {0x1FU, 0x15U, 0x1DU}, // G
    {0x11U, 0x1FU, 0x11U}, // I
    {0x1FU, 0x06U, 0x1FU}, // N
};

static void draw_glyph_3x5(uint8_t x0, uint8_t y0, uint8_t g) {
  for (uint8_t dx = 0U; dx < 3U; dx++) {
    uint8_t col_bits = MICRO_FONT_3X5[g][dx];
    for (uint8_t dy = 0U; dy < 5U; dy++) {
      if ((col_bits & (uint8_t)(1U << dy)) != 0U) {
        fb_set_pixel((uint8_t)(x0 + dx), (uint8_t)(y0 + dy));
      }
    }
  }
}

static void draw_label(uint8_t x, uint8_t y, const uint8_t *glyphs, uint8_t count) {
  for (uint8_t i = 0U; i < count; i++) {
    draw_glyph_3x5(x, y, glyphs[i]);
    x = (uint8_t)(x + 4U);
  }
}

static void render_fft_bottom_half(bool linear_axis, uint8_t badge_frames) {
  // 1. Bars (y = 55 .. 33), peak-hold dots (y = 54 .. 32), baseline (y = 56).
  //    Row y = 31 remains blank as a crisp 1px separator below the top scope!
  for (uint8_t x = 0U; x < 128U; x++) {
    uint8_t h = g_bar[x];
    if (h > DUAL_MAX_BAR_PX) {
      h = DUAL_MAX_BAR_PX;
    }
    if (h > 0U) {
      uint8_t y_top = (uint8_t)(56U - h);
      for (uint8_t y = y_top; y <= 55U; y++) {
        fb_set_pixel(x, y);
      }
    }

    uint8_t pk = g_peak[x];
    if (pk > DUAL_MAX_BAR_PX) {
      pk = DUAL_MAX_BAR_PX;
    }
    if (pk > 0U) {
      fb_set_pixel(x, (uint8_t)(55U - pk));
    }

    fb_set_pixel(x, 56U);
  }

  // 2. Ticks at y = 57 (1px gap at y = 58) and 3x5 frequency labels at y = 59..63.
  static const uint8_t lbl_50[2]  = {GLYPH_5, GLYPH_0};
  static const uint8_t lbl_200[3] = {GLYPH_2, GLYPH_0, GLYPH_0};
  static const uint8_t lbl_1k[2]  = {GLYPH_1, GLYPH_K};
  static const uint8_t lbl_5k[2]  = {GLYPH_5, GLYPH_K};
  static const uint8_t lbl_10k[3] = {GLYPH_1, GLYPH_0, GLYPH_K};
  static const uint8_t lbl_15k[3] = {GLYPH_1, GLYPH_5, GLYPH_K};

  if (!linear_axis) {
    static const uint8_t maj_x[5] = {0U, 31U, 67U, 102U, 127U};
    for (uint8_t i = 0U; i < 5U; i++) {
      fb_set_pixel(maj_x[i], 57U);
    }
    draw_label(0U,   59U, lbl_50,  2U);
    draw_label(26U,  59U, lbl_200, 3U);
    draw_label(64U,  59U, lbl_1k,  2U);
    draw_label(99U,  59U, lbl_5k,  2U);
    draw_label(117U, 59U, lbl_15k, 3U);
  } else {
    static const uint8_t maj_x[4] = {0U, 42U, 85U, 127U};
    for (uint8_t i = 0U; i < 4U; i++) {
      fb_set_pixel(maj_x[i], 57U);
    }
    draw_label(0U,   59U, lbl_50,  2U);
    draw_label(39U,  59U, lbl_5k,  2U);
    draw_label(80U,  59U, lbl_10k, 3U);
    draw_label(117U, 59U, lbl_15k, 3U);
  }

  if (badge_frames > 0U) {
    static const uint8_t lbl_log[3] = {GLYPH_L, GLYPH_O, GLYPH_G};
    static const uint8_t lbl_lin[3] = {GLYPH_L, GLYPH_I, GLYPH_N};
    draw_label(117U, 33U, linear_axis ? lbl_lin : lbl_log, 3U);
  }
}

int main(void) {
  jerboa_init_clock_20mhz();

  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;
  PORTA_PIN7CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;

  VREF_CTRLA = VREF_ADC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_ADC0REFEN_bm;

  ADC0_CTRLB = 0x00;
  ADC0_CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV16_gc;
  ADC0_SAMPCTRL = 1U;
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_8BIT_gc;

  (void)adc_sample8(JERBOA_AIN_A);
  (void)adc_sample8(JERBOA_AIN_B);
  delay_ms_approx(50U);

  twi0_init();
  ssd1306_init();

  bool linear_axis = false;
  uint8_t badge_frames = 18U;
  uint8_t frame_num = 0U;

  bool trig_enable = false;
  uint8_t trig_mux = JERBOA_AIN_A;
  uint8_t trig_mid = 128U;

  for (;;) {
    if (jerboa_push_pressed()) {
      delay_ms_approx(20U);
      if (jerboa_push_pressed()) {
        uint8_t held_10ms = 2U;
        while (jerboa_push_pressed()) {
          delay_ms_approx(10U);
          if (held_10ms < 250U) {
            held_10ms++;
          }
        }
        delay_ms_approx(20U);
        if (held_10ms < 30U) {
          linear_axis = !linear_axis;
          badge_frames = 18U;
          for (uint8_t x = 0U; x < 128U; x++) {
            g_bar[x] = 0U;
            g_peak[x] = 0U;
          }
        }
      }
    }

    // 1. Capture & compute 50 Hz..15 kHz FFT on combined (A + B) inputs.
    capture_fft_dual_band();
    run_ffts_and_update_bars(linear_axis, frame_num);

    // 2. Capture triggered dual-trace oscilloscope sweeps on A and B separately.
    capture_scope_sweep(trig_enable, trig_mux, trig_mid);

    // 3. Render top-half Scope (y = 0..30) + bottom-half FFT (y = 32..63) & flush.
    fb_clear();
    uint8_t min_a, max_a, min_b, max_b;
    draw_scope_trace(g_aux.scope.a, &min_a, &max_a);
    draw_scope_trace(g_aux.scope.b, &min_b, &max_b);
    render_fft_bottom_half(linear_axis, badge_frames);
    ssd1306_flush();

    // Update rising-edge scope trigger for next frame.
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

    if (badge_frames > 0U) {
      badge_frames--;
    }
    frame_num++;
  }
}
