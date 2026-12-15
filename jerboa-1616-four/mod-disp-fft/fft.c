// fft.c - Real-time 50 Hz .. 15,000 Hz Dual-Band Audio FFT Spectrum Analyzer
// for Display MCU "D" (U5, ATtiny1616-MNR @ 20.000 MHz) driving the top-edge
// 180-deg rotated 128x64 SSD1306 I2C OLED on jerboa-1616-four.
//
// Inputs on J7 ("SCOPE IN"):
//   - A (Left 4 pins, PA7 / AIN7) + B (Right 4 pins, PA4 / AIN4):
//     Both inputs have 51k pulldowns to 0V and are summed on every sample tick,
//     so patching into A, B, or both A+B analyzes the spectrum automatically.
//   - PUSH (SW1 on PC0, active-low):
//       * Short press (< 300 ms): toggles Frequency Axis between Logarithmic
//         (default: 50, 200, 1K, 5K, 15K) and Linear (50, 5K, 10K, 15K).
//       * Hold (>= 300 ms): freezes/pauses the spectrum display until released.
//
// Dual-Band Block-Floating-Point Real-Valued FFT Architecture (fits in 2 KiB SRAM):
//   - Base sample clock = 20,000,000 / 651 = 30,721.97 Hz (Nyquist = 15,361 Hz).
//   - Single contiguous 1,536-tick (50.0 ms) capture feeds two bands simultaneously:
//       1. Low Band  (50 Hz .. 1,000 Hz): 2-pole anti-alias IIR + 6x decimation
//          to 5,120.3 Hz, 256-point Real Hann FFT -> 20.0 Hz bin resolution!
//       2. High Band (1,000 Hz .. 15,000 Hz): full-rate 30,722 Hz, 512-point
//          Real Hann FFT -> 60.0 Hz bin resolution up to 15.0 kHz!
//   - In-place M-point Complex Radix-2 FFT + Real-Unpack shares a 1,024-byte
//     SRAM union with the 128x64 SSD1306 framebuffer.

#include "../firmware/jerboa1616.h"
#include "generated_fft_tables.h"

#define PIN_SCL_bm       (1U << 0) // PB0
#define PIN_SDA_bm       (1U << 1) // PB1
#define TWI_MBAUD_400KHZ 18U       // ~400 kHz I2C SCL @ 20 MHz

#define CAPTURE_TICKS    1536U     // 256 * 6 ticks @ 30,722 Hz = 50.00 ms

// Shared 1,024-byte workspace in 2 KiB SRAM:
//   - During capture & FFT: 512 x int16_t real/complex samples (g_work.fft)
//   - During rendering & I2C flush: 128x64 1-bpp OLED framebuffer (g_work.fb)
static union {
  int16_t fft[512];
  uint8_t fb[1024];
} g_work;

// Low-band decimated time samples (256 B); also reused during bin-to-column
// mapping after Low-Band FFT unpacks magnitudes into g_mag_lo[0..127].
static uint8_t g_low_raw[256];

// Unpacked 8-bit normalized magnitudes (0..255):
//   g_mag_hi[0..255]: High-band bins 0..255 (0 .. 15,300 Hz @ 60 Hz/bin)
static uint8_t g_mag_hi[256];

// Persistent per-column display ballistics across frames:
static uint8_t g_bar[128];  // Smoothed bar height (0..53 px)
static uint8_t g_peak[128]; // Floating peak-hold indicator (0..53 px)

static uint8_t g_oled_addr7 = 0x3CU;

static void delay_ms_approx(uint16_t ms) {
  while (ms-- > 0U) {
    jerboa_delay_cycles_approx(5000U); // 1.0 ms @ 20 MHz
  }
}

// ---------------------------------------------------------------------------
// Fast Hardware 16x16 -> Q15 Signed Multiply (Atmel AVR201, zero libgcc calls!)
// Returns (int16_t)(((int32_t)a * (int32_t)b) >> 15).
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

// Computes (int16_t)(((int32_t)a * (uint32_t)w) >> 8) for w in 0..255.
static inline int16_t mul_s16_u8_shr8(int16_t a, uint8_t w) {
  return mul_q15(a, (int16_t)((uint16_t)w << 7));
}

static inline uint16_t abs_s16(int16_t v) {
  if (v == -32768) {
    return 32768U;
  }
  return (v < 0) ? (uint16_t)(-v) : (uint16_t)v;
}

// Fast 3-segment Euclidean magnitude approximation sqrt(re^2 + im^2) within +-2.5%.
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
// 30,722 Hz Dual-Band Audio Capture (SCOPE IN A + B)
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

static void capture_dual_band(void) {
  // Pre-seed the 2-pole anti-alias IIR filter with the live DC bias so the
  // start of the 50 ms window has zero filter-settling step transient.
  uint16_t seed = (uint16_t)adc_sample8(JERBOA_AIN_A) + (uint16_t)adc_sample8(JERBOA_AIN_B);
  int16_t lp1 = (int16_t)(seed << 4);
  int16_t lp2 = lp1;

  uint16_t box6 = 0U;
  uint8_t dec_cnt = 0U;
  uint8_t low_idx = 0U;

  TCB0_CTRLA = 0x00;
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  for (uint16_t tick = 0; tick < CAPTURE_TICKS; tick++) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }
    TCB0_INTFLAGS = TCB_CAPT_bm;

    uint8_t va = adc_sample8(JERBOA_AIN_A);
    uint8_t vb = adc_sample8(JERBOA_AIN_B);
    uint16_t s = (uint16_t)va + (uint16_t)vb; // 0..510

    // Record final 512 full-rate (30,722 Hz) samples for High-Band FFT.
    if (tick >= (CAPTURE_TICKS - 512U)) {
      g_work.fft[tick - (CAPTURE_TICKS - 512U)] = (int16_t)s;
    }

    // 2-pole anti-alias low-pass (alpha = 1/4, fc ~ 1.22 kHz) + 6-tap boxcar
    // decimation to 5,120.3 Hz for Low-Band FFT (50..1,000 Hz @ 20 Hz/bin).
    int16_t s_q4 = (int16_t)(s << 4);
    lp1 = (int16_t)(lp1 + ((s_q4 - lp1) >> 2));
    lp2 = (int16_t)(lp2 + ((lp1 - lp2) >> 2));
    if (lp2 > 0) {
      box6 += (uint16_t)(lp2 >> 4);
    }

    dec_cnt++;
    if (dec_cnt == FFT_LOW_DECIM) {
      dec_cnt = 0U;
      // Scale box6 (0..3060) * 5 / 64 -> 0..239 without division.
      uint16_t scaled = ((box6 << 2) + box6) >> 6;
      g_low_raw[low_idx] = (scaled > 255U) ? 255U : (uint8_t)scaled;
      low_idx++;
      box6 = 0U;
    }
  }
  TCB0_CTRLA = 0x00;
}

// ---------------------------------------------------------------------------
// In-Place Block-Floating-Point 2M-Point Real FFT (via M-Point Complex FFT)
//   log2_m = 8 -> 2M = 512 real samples (M = 256 complex pairs, High Band)
//   log2_m = 7 -> 2M = 256 real samples (M = 128 complex pairs, Low Band)
// Writes 8-bit normalized magnitudes (0..255) into out_mag[0 .. M-1].
// ---------------------------------------------------------------------------

static void compute_real_fft_mag(uint8_t log2_m, uint8_t *out_mag) {
  const uint16_t m = (uint16_t)1U << log2_m; // 256 or 128

  // 1. In-place bit-reversal permutation over M complex pairs (fft[2*i], fft[2*i+1]).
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

  // 2. Radix-2 Cooley-Tukey complex butterfly stages s = 1 .. log2_m, with
  //    block-floating-point scaling (only right-shift when max |val| >= 8192)
  //    so quiet signals retain full 14-bit precision without overflow.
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
    // SIN_Q15 uses a 256-step full circle -> stage twiddle stride is 256 / full.
    uint8_t tw_step = (uint8_t)(256U >> s);

    uint8_t angle = 0U;
    for (uint16_t p = 0U; p < half; p++) {
      // W = cos(angle) - j*sin(angle)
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

  // 3. Unpack 2M-point Real DFT bins k = 1 .. M-1 from M-point Complex DFT Z[k]
  //    using conjugate symmetry between k and M - k, and normalize to 0..255.
  const uint8_t norm_shr = (uint8_t)(3U + (log2_m - shifts));
  // Twiddle step for W_{2M}^k = exp(-j*pi*k/M) in 256-step circle:
  //   M = 256 -> angle_2m = k / 2 (half-step: interpolate or use 128-step half-circle!
  //   Wait: 2*pi * angle / 256 == pi * k / M  =>  angle = (128 * k) / M!
  //   For M = 128: angle = k (exact integer 0..64!).
  //   For M = 256: angle = k / 2, with midpoint average for odd k!).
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

    int16_t er = (int16_t)(((int32_t)zkr + (int32_t)zmkr) >> 1);
    int16_t ei = (int16_t)(((int32_t)zki - (int32_t)zmki) >> 1);
    int16_t or_ = (int16_t)(((int32_t)zki + (int32_t)zmki) >> 1);
    int16_t oi = (int16_t)(((int32_t)zmkr - (int32_t)zkr) >> 1);

    int16_t c, s_tw;
    if (log2_m == 7U) {
      // M = 128 -> angle = k in 0..64
      s_tw = SIN_Q15[k];
      c    = SIN_Q15[k + 64U];
    } else {
      // M = 256 -> angle = k / 2 in 0..64 (average adjacent entries for odd k)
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

    // Bin k: X[k] = (Er + Tr) + j*(Ei + Ti)
    uint16_t mag_k = approx_hypot16((int16_t)(er + tr), (int16_t)(ei + ti)) >> norm_shr;
    out_mag[k] = (mag_k > 255U) ? 255U : (uint8_t)mag_k;

    // Mirror bin M - k: X[M - k] = (Er - Tr) + j*(Ti - Ei)
    if (mk != k) {
      uint16_t mag_mk = approx_hypot16((int16_t)(er - tr), (int16_t)(ti - ei)) >> norm_shr;
      out_mag[mk] = (mag_mk > 255U) ? 255U : (uint8_t)mag_mk;
    }
  }
}

static void prepare_and_run_ffts(uint8_t *out_mag_lo) {
  // --- A. High Band (512 samples @ 30,722 Hz already in g_work.fft[0..511]) ---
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
  compute_real_fft_mag(8U, g_mag_hi);

  // --- B. Low Band (256 samples @ 5,120 Hz in g_low_raw[0..255]) ---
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
  compute_real_fft_mag(7U, out_mag_lo);
}

// ---------------------------------------------------------------------------
// Spectrum Ballistics & 128x64 Framebuffer Rendering (50 Hz .. 15 kHz)
// ---------------------------------------------------------------------------

static void update_columns(bool linear_axis, const uint8_t *mag_lo, uint8_t frame_num) {
  const fft_col_map_t *cols = linear_axis ? FFT_LIN_COLS : FFT_LOG_COLS;
  bool decay_peaks = ((frame_num & 1U) == 0U);

  for (uint8_t x = 0U; x < 128U; x++) {
    fft_col_map_t c = cols[x];
    const uint8_t *src = (c.band == 0U) ? mag_lo : g_mag_hi;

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

    // Apply analytical Low-Band IIR+boxcar frequency response compensation.
    if (c.gain_q6 != 64U) {
      val = (val * (uint16_t)c.gain_q6 + 32U) >> 6;
    }
    if (val > 255U) {
      val = 255U;
    }

    uint8_t target_h = DB_BAR_LUT[val];

    // Fast attack, smooth exponential/linear release for responsive, readable bars.
    uint8_t cur = g_bar[x];
    if (target_h >= cur) {
      cur = target_h;
    } else {
      uint8_t drop = (uint8_t)(((cur - target_h) >> 2) + 2U);
      cur = (cur > target_h + drop) ? (uint8_t)(cur - drop) : target_h;
    }
    g_bar[x] = cur;

    // Floating peak-hold dot glides smoothly downward at 1 px / 2 frames.
    uint8_t pk = g_peak[x];
    if (cur >= pk) {
      pk = cur;
    } else if (decay_peaks && pk > 0U) {
      pk--;
    }
    g_peak[x] = pk;
  }
}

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

// Compact 3x5 pixel micro-font glyphs (3 columns, LSB = top row y0, bit 4 = y4).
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

static void render_spectrum_frame(bool linear_axis, uint8_t badge_frames) {
  fb_clear();

  // 1. Vertical spectrum bars (baseline y = 54; bars grow upward across y = 53 .. 1)
  //    plus floating peak-hold dots (y = 53 - peak_h -> 52 .. 0).
  for (uint8_t x = 0U; x < 128U; x++) {
    uint8_t h = g_bar[x];
    if (h > FFT_MAX_BAR_PX) {
      h = FFT_MAX_BAR_PX;
    }
    if (h > 0U) {
      uint8_t y_top = (uint8_t)(54U - h);
      for (uint8_t y = y_top; y <= 53U; y++) {
        fb_set_pixel(x, y);
      }
    }

    uint8_t pk = g_peak[x];
    if (pk > FFT_MAX_BAR_PX) {
      pk = FFT_MAX_BAR_PX;
    }
    if (pk > 0U) {
      uint8_t y_pk = (uint8_t)(53U - pk);
      fb_set_pixel(x, y_pk);
    }

    // Horizontal frequency axis baseline at y = 54.
    fb_set_pixel(x, 54U);
  }

  // 2. Frequency ticks (y = 55..56) and micro-font labels (y = 58..62) for 50 Hz .. 15 kHz.
  static const uint8_t lbl_50[2]  = {GLYPH_5, GLYPH_0};
  static const uint8_t lbl_200[3] = {GLYPH_2, GLYPH_0, GLYPH_0};
  static const uint8_t lbl_1k[2]  = {GLYPH_1, GLYPH_K};
  static const uint8_t lbl_5k[2]  = {GLYPH_5, GLYPH_K};
  static const uint8_t lbl_10k[3] = {GLYPH_1, GLYPH_0, GLYPH_K};
  static const uint8_t lbl_15k[3] = {GLYPH_1, GLYPH_5, GLYPH_K};

  if (!linear_axis) {
    // Logarithmic 50 Hz .. 15 kHz ticks:
    //   Major: 50 Hz (0), 200 Hz (31), 1 kHz (67), 5 kHz (102), 15 kHz (127)
    //   Minor: 100 Hz (15), 500 Hz (51), 2 kHz (82), 10 kHz (118)
    static const uint8_t maj_x[5] = {0U, 31U, 67U, 102U, 127U};
    static const uint8_t min_x[4] = {15U, 51U, 82U, 118U};
    for (uint8_t i = 0U; i < 5U; i++) {
      fb_set_pixel(maj_x[i], 55U);
      fb_set_pixel(maj_x[i], 56U);
    }
    for (uint8_t i = 0U; i < 4U; i++) {
      fb_set_pixel(min_x[i], 55U);
    }
    draw_label(0U,   58U, lbl_50,  2U);
    draw_label(26U,  58U, lbl_200, 3U);
    draw_label(64U,  58U, lbl_1k,  2U);
    draw_label(99U,  58U, lbl_5k,  2U);
    draw_label(117U, 58U, lbl_15k, 3U);
  } else {
    // Linear 50 Hz .. 15 kHz ticks:
    //   Major: 50 Hz (0), 5 kHz (42), 10 kHz (85), 15 kHz (127)
    static const uint8_t maj_x[4] = {0U, 42U, 85U, 127U};
    static const uint8_t min_x[12] = {8U, 17U, 25U, 34U, 51U, 59U, 68U, 76U, 93U, 102U, 110U, 119U};
    for (uint8_t i = 0U; i < 4U; i++) {
      fb_set_pixel(maj_x[i], 55U);
      fb_set_pixel(maj_x[i], 56U);
    }
    for (uint8_t i = 0U; i < 12U; i++) {
      fb_set_pixel(min_x[i], 55U);
    }
    draw_label(0U,   58U, lbl_50,  2U);
    draw_label(39U,  58U, lbl_5k,  2U);
    draw_label(80U,  58U, lbl_10k, 3U);
    draw_label(117U, 58U, lbl_15k, 3U);
  }

  // 3. Brief top-right LOG / LIN mode badge on startup or mode toggle.
  if (badge_frames > 0U) {
    static const uint8_t lbl_log[3] = {GLYPH_L, GLYPH_O, GLYPH_G};
    static const uint8_t lbl_lin[3] = {GLYPH_L, GLYPH_I, GLYPH_N};
    draw_label(117U, 1U, linear_axis ? lbl_lin : lbl_log, 3U);
  }
}

int main(void) {
  jerboa_init_clock_20mhz();

  // Enable pull-up on Display D's PUSH button (SW1 on PC0).
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;

  // Disable digital input buffers on analog inputs PA7 (SCOPE IN A) and PA4 (SCOPE IN B).
  PORTA_PIN7CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;

  // Enable internal +4.34 V reference for ADC0 (matches voice DAC full-scale).
  VREF_CTRLA = VREF_ADC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_ADC0REFEN_bm;

  // Configure fast 8-bit ADC0 at 1.25 MHz ADC clock (20 MHz / 16 -> ~11.2 us/conv).
  ADC0_CTRLB = 0x00;
  ADC0_CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV16_gc;
  ADC0_SAMPCTRL = 1U;
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_8BIT_gc;

  // Configure TCB0 period for 30,721.97 Hz sample ticks (CCMP = 650; enabled during capture).
  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(FFT_TCB0_CCMP & 0xFFU);
  TCB0_CCMPH = (uint8_t)(FFT_TCB0_CCMP >> 8);

  // Warm up ADC0 and let SSD1306 power-on reset settle.
  (void)adc_sample8(JERBOA_AIN_A);
  (void)adc_sample8(JERBOA_AIN_B);
  delay_ms_approx(50U);

  twi0_init();
  ssd1306_init();

  bool linear_axis = false; // Default: Logarithmic 50 Hz .. 15 kHz audio axis
  uint8_t badge_frames = 18U;
  uint8_t frame_num = 0U;

  for (;;) {
    // PUSH button handling:
    //   - Short click (< ~300 ms): toggles LOG <-> LIN frequency scale.
    //   - Hold (>= ~300 ms): freezes the current spectrum frame until released.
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
        delay_ms_approx(20U); // release debounce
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

    capture_dual_band();

    // Reuse g_low_raw[0..127] as the output buffer for Low-Band magnitudes
    // right after prepare_and_run_ffts copies g_low_raw[0..255] into g_work.fft!
    prepare_and_run_ffts(g_low_raw);
    update_columns(linear_axis, g_low_raw, frame_num);
    render_spectrum_frame(linear_axis, badge_frames);
    ssd1306_flush();

    if (badge_frames > 0U) {
      badge_frames--;
    }
    frame_num++;
  }
}
