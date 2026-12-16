// vcf.c - Third-Generation State-Variable & Convolution Voltage-Controlled
// Filter Module (`third/vcf.hex`) for jerboa-1616-four
// (ATtiny1616-MNR @ 20.000 MHz, 32.0 kHz audio rate, 64.0 kHz 2x internal SVF).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g  ) : BPF  - 2-pole (+/-6 dB/oct) Resonant State-Variable Band-Pass (default)
//   2 (010, y  ) : LPF4 - 4-pole (-24 dB/oct) Cascaded Dual-SVF Moog/Roland Low-Pass
//   3 (011, yg ) : HPF  - 2-pole (+12 dB/oct) Resonant State-Variable High-Pass
//   4 (100, r  ) : CONV - Legacy 8-tap Wavelet Convolution Bandpass (31 Hz .. 4 kHz)
//   6 (110, ry ) : LPF  - 2-pole (-12 dB/oct) Resonant State-Variable Low-Pass
//
// Inputs (10-bit ADC0 against internal VREF = +4.34 V):
//   A (PA7 / AIN7): Full 32.0 kHz audio input (centered around +2.17 V mid-rail)
//   K + B (PA5 + PA4): Exponential cutoff frequency CV (35.0 Hz .. 8,960 Hz, 8 octaves)
//   C (PA1 / AIN1): Resonance Q CV (unpatched 0 V = warm Q=2.0 -> +4.34 V = Q=14.0 acid)
//
// Outputs:
//   F (PA6 / DAC0.OUT): Filtered 8-bit analog audio output (0 .. +4.34 V)
//   L (PB4 + White LED): Positive half-cycle zero-crossing square wave (out > mid-rail)

#include "../firmware/jerboa_third.h"
#include "generated_vcf_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)
#define CONV_RING_LEN     1024U
#define CONV_RING_MASK    1023U

// 16.16 integrator clamp limits (+/-28672 in upper 16-bit Q5 signal space = 7x full-scale)
// and soft-OTA saturation knee (+/-14336 = 3.5x full-scale).
#define SVF_ACC_MAX  (28672L << 16)
#define SVF_ACC_MIN  (-SVF_ACC_MAX)
#define SVF_KNEE_ACC (14336L << 16)

enum {
  VCF_MODE_BPF  = 1U, // 001: g   (default)
  VCF_MODE_LPF4 = 2U, // 010: y
  VCF_MODE_HPF  = 3U, // 011: yg
  VCF_MODE_CONV = 4U, // 100: r
  VCF_MODE_LPF  = 6U, // 110: ry
};

#define VCF_VALID_MASK \
  ((uint8_t)((1U << VCF_MODE_BPF) | (1U << VCF_MODE_LPF4) | \
             (1U << VCF_MODE_HPF) | (1U << VCF_MODE_CONV) | \
             (1U << VCF_MODE_LPF)))

static const uint8_t VCF_MODE_ORDER[5] = {
    VCF_MODE_BPF,
    VCF_MODE_LPF4,
    VCF_MODE_HPF,
    VCF_MODE_CONV,
    VCF_MODE_LPF,
};

// 1,024-sample history ring for legacy Mode 7 (CONV wavelet bandpass).
static uint8_t g_conv_buf[CONV_RING_LEN];

static void clear_conv_buf_midscale(void) {
  for (uint16_t i = 0U; i < CONV_RING_LEN; i++) {
    g_conv_buf[i] = 128U;
  }
}

static const uint8_t VCF_TAP_STEP[64] = {
    128, 118, 109, 101, 93, 86, 80, 74, 68, 63, 58, 54, 50, 46, 43, 39,
     36,  34,  31,  29, 27, 25, 23, 21, 19, 18, 17, 15, 14, 13, 12, 11,
     10,  10,   9,   8,  8,  7,  6,  6,  5,  5,  5,  4,  4,  4,  3,  3,
      3,   3,   2,   2,  2,  2,  2,  2,  1,  1,  1,  1,  1,  1,  1,  1,
};

// Exact hardware 16-bit signed `a` (-32768..32767) * 16-bit unsigned `b` (0..65535)
// -> 32-bit signed product (Atmel AVR201 mpy16su, 16 clock cycles, zero libgcc).
static inline int32_t mul_s16_u16_32(int16_t a, uint16_t b) {
  uint16_t lo;
  int16_t hi;
  uint8_t zero;
  __asm__(
      "clr   %[z]\n\t"
      "mulsu %B[a], %B[b]\n\t"
      "movw  %A[hi], r0\n\t"
      "mul   %A[a], %A[b]\n\t"
      "movw  %A[lo], r0\n\t"
      "mulsu %B[a], %A[b]\n\t"
      "sbc   %B[hi], %[z]\n\t"
      "add   %B[lo], r0\n\t"
      "adc   %A[hi], r1\n\t"
      "adc   %B[hi], %[z]\n\t"
      "mul   %A[a], %B[b]\n\t"
      "add   %B[lo], r0\n\t"
      "adc   %A[hi], r1\n\t"
      "adc   %B[hi], %[z]\n\t"
      "eor   r1, r1\n\t"
      : [lo] "=&r"(lo), [hi] "=&r"(hi), [z] "=&r"(zero)
      : [a] "a"(a), [b] "a"(b)
      : "r0", "r1", "cc"
  );
  return ((int32_t)hi << 16) | (int32_t)(uint32_t)lo;
}

static inline int16_t sat16(int32_t v) {
  if (v > 28672L) {
    return 28672;
  }
  if (v < -28672L) {
    return -28672;
  }
  return (int16_t)v;
}

static inline int32_t clamp_acc32(int32_t acc) {
  if (acc > SVF_ACC_MAX) {
    return SVF_ACC_MAX;
  }
  if (acc < SVF_ACC_MIN) {
    return SVF_ACC_MIN;
  }
  return acc;
}

// Gentle analog-OTA-style soft knee on the bandpass integrator above 3.5x full-scale
// so high-resonance (Q -> 14) peaks saturate smoothly instead of digital rail-clipping.
static inline int32_t ota_soft_clip_acc32(int32_t acc) {
  if (acc > SVF_KNEE_ACC) {
    acc = SVF_KNEE_ACC + ((acc - SVF_KNEE_ACC) >> 1);
    if (acc > SVF_ACC_MAX) {
      acc = SVF_ACC_MAX;
    }
  } else if (acc < -SVF_KNEE_ACC) {
    acc = -SVF_KNEE_ACC - ((-SVF_KNEE_ACC - acc) >> 1);
    if (acc < SVF_ACC_MIN) {
      acc = SVF_ACC_MIN;
    }
  }
  return acc;
}

typedef struct {
  int32_t lp_acc;
  int32_t bp_acc;
  int16_t lp;
  int16_t hp;
  int16_t bp;
} svf_stage_t;

static inline void svf_substep(svf_stage_t *st, int16_t x_q5, uint16_t f_u16, uint16_t q_u16) {
  int16_t bp_prev = (int16_t)(st->bp_acc >> 16);
  st->lp_acc = clamp_acc32(st->lp_acc + mul_s16_u16_32(bp_prev, f_u16));
  int16_t lp = (int16_t)(st->lp_acc >> 16);

  int16_t q_bp = (int16_t)(mul_s16_u16_32(bp_prev, q_u16) >> 16);
  int16_t hp = sat16((int32_t)x_q5 - (int32_t)lp - (int32_t)q_bp);

  st->bp_acc = ota_soft_clip_acc32(st->bp_acc + mul_s16_u16_32(hp, f_u16));

  st->lp = lp;
  st->hp = hp;
  st->bp = (int16_t)(st->bp_acc >> 16);
}

static inline uint16_t lookup_svf_f_u16(uint16_t kb10) {
  if (kb10 > 1023U) {
    kb10 = 1023U;
  }
  uint16_t idx = kb10 >> 1; // 0..511
  uint16_t f0 = SVF_F_U16[idx];
  if ((kb10 & 1U) != 0U) {
    uint16_t f1 = SVF_F_U16[idx + 1U];
    return (uint16_t)(f0 + ((f1 - f0) >> 1));
  }
  return f0;
}

static inline uint8_t q5_to_dac8(int16_t y_q5, bool *out_pos) {
  int16_t y8 = (y_q5 + 16) >> 5;
  if (y8 > 127) {
    y8 = 127;
  } else if (y8 < -127) {
    y8 = -127;
  }
  *out_pos = (y8 > 0);
  return (uint8_t)(128 + y8);
}

int main(void) {
  jerboa_init_clock_20mhz();

  VPORTC_OUT = PINS_RGB_gm;
  VPORTC_DIR = PINS_RGB_gm;
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;

  VPORTB_OUT &= (uint8_t)~PIN_L_bm;
  VPORTB_DIR |= PIN_L_bm;

  PORTA_PIN1CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN5CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN6CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN7CTRL = PORT_ISC_INPUT_DISABLE_gc;

  VREF_CTRLA = VREF_ADC0REFSEL_4V34_gc | VREF_DAC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_ADC0REFEN_bm | VREF_DAC0REFEN_bm;
  jerboa_delay_cycles_approx(400U);

  DAC0_DATA = 128U;
  DAC0_CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;

  // 10-bit ADC0 @ 1.25 MHz (SAMPCTRL=0 -> 13 ADC clocks = 10.4 us = 208 CPU clocks),
  // comfortably executing BOTH an audio A conversion (32.0 kHz) and a rotating CV
  // conversion (K -> B -> C -> K @ 10.67 kHz each) inside every 625-clock tick.
  ADC0_CTRLB = 0x00;
  ADC0_CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV16_gc;
  ADC0_SAMPCTRL = 0U;
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_10BIT_gc;

  (void)jerboa_adc_blocking_read10(JERBOA_AIN_A);
  uint16_t adc_a = jerboa_adc_blocking_read10(JERBOA_AIN_A);
  uint16_t adc_k = jerboa_adc_blocking_read10(JERBOA_AIN_K);
  uint16_t adc_b = jerboa_adc_blocking_read10(JERBOA_AIN_B);
  uint16_t adc_c = jerboa_adc_blocking_read10(JERBOA_AIN_C);

  clear_conv_buf_midscale();

  uint8_t mode = third_init_mode(THIRD_MOD_VCF, VCF_MODE_BPF, VCF_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  svf_stage_t svf1 = {0L, 0L, 0, 0, 0};
  svf_stage_t svf2 = {0L, 0L, 0, 0, 0};
  int16_t x_prev_q5 = ((int16_t)adc_a - 512) << 3;
  uint16_t conv_pos = 0U;

  // Prime first background CV conversion (slot 0 = K) before starting TCB0.
  uint8_t cv_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint8_t next_dac = 128U;
  bool next_l = false;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    // 1. Low-jitter audio output latch onto F (DAC0) and L.
    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    // 2. Harvest completed CV conversion from previous tick and immediately kick off
    //    full-rate 32.0 kHz Audio A conversion in hardware while CPU does UI + coeff prep.
    while ((ADC0_INTFLAGS & ADC_RESRDY_bm) == 0U) {
    }
    uint16_t cv_sample = jerboa_adc_read_res10();
    ADC0_MUXPOS = JERBOA_AIN_A;
    ADC0_COMMAND = ADC_STCONV_bm;

    if (cv_slot == 0U) {
      adc_k = cv_sample;
      cv_slot = 1U;
    } else if (cv_slot == 1U) {
      adc_b = cv_sample;
      cv_slot = 2U;
    } else {
      adc_c = cv_sample;
      cv_slot = 0U;
    }

    // 3. UI, UPDI mailbox, LED PWM, and SVF coefficient lookup (runs while ADC0 converts A).
    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, VCF_VALID_MASK);
    third_tick_rgb_pwm10(&rgb_pwm_phase, rgb_on_mask);
    if (third_poll_push_mode(
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, VCF_MODE_ORDER, 5U)) {
      changed = true;
    }

    if (changed) {
      svf1.lp_acc = 0L;
      svf1.bp_acc = 0L;
      svf2.lp_acc = 0L;
      svf2.bp_acc = 0L;
      if (mode == VCF_MODE_CONV) {
        clear_conv_buf_midscale();
        conv_pos = 0U;
        // Wait for in-flight A conversion, re-prime CV, and resync timer.
        while ((ADC0_INTFLAGS & ADC_RESRDY_bm) == 0U) {
        }
        adc_a = jerboa_adc_read_res10();
        ADC0_MUXPOS = (cv_slot == 0U) ? JERBOA_AIN_K :
                      ((cv_slot == 1U) ? JERBOA_AIN_B : JERBOA_AIN_C);
        ADC0_COMMAND = ADC_STCONV_bm;
        TCB0_INTFLAGS = TCB_CAPT_bm;
        continue;
      }
    }

    uint16_t kb10 = adc_k + adc_b;
    if (kb10 > 1023U) {
      kb10 = 1023U;
    }
    uint8_t c8 = (uint8_t)(adc_c >> 2);
    uint16_t f_u16 = lookup_svf_f_u16(kb10);

    // 4. Collect fresh 32.0 kHz Audio A sample and immediately start next CV conversion
    //    so ADC0 runs in parallel with our filter DSP!
    while ((ADC0_INTFLAGS & ADC_RESRDY_bm) == 0U) {
    }
    adc_a = jerboa_adc_read_res10();
    ADC0_MUXPOS = (cv_slot == 0U) ? JERBOA_AIN_K :
                  ((cv_slot == 1U) ? JERBOA_AIN_B : JERBOA_AIN_C);
    ADC0_COMMAND = ADC_STCONV_bm;

    if (mode == VCF_MODE_CONV) {
      // Mode 4 (CONV, r): Legacy 8-tap wavelet bandpass convolution (31.25 Hz .. 4,000 Hz).
      uint8_t in_a8 = (uint8_t)(adc_a >> 2);
      uint16_t n = (uint16_t)VCF_TAP_STEP[kb10 >> 4];

      conv_pos = (conv_pos + 1U) & CONV_RING_MASK;
      g_conv_buf[conv_pos] = in_a8;

      uint16_t p1 = (conv_pos - n) & CONV_RING_MASK;
      uint16_t p2 = (p1 - n) & CONV_RING_MASK;
      uint16_t p3 = (p2 - n) & CONV_RING_MASK;
      uint16_t p4 = (p3 - n) & CONV_RING_MASK;
      uint16_t p5 = (p4 - n) & CONV_RING_MASK;
      uint16_t p6 = (p5 - n) & CONV_RING_MASK;
      uint16_t p7 = (p6 - n) & CONV_RING_MASK;

      int16_t pos_sum = (int16_t)in_a8 +
                        ((int16_t)g_conv_buf[p1] << 1) +
                        ((int16_t)g_conv_buf[p2] << 1) +
                        (int16_t)g_conv_buf[p3];
      int16_t neg_sum = (int16_t)g_conv_buf[p4] +
                        ((int16_t)g_conv_buf[p5] << 1) +
                        ((int16_t)g_conv_buf[p6] << 1) +
                        (int16_t)g_conv_buf[p7];

      int16_t z = (pos_sum - neg_sum) >> 2;
      if (z > 127) {
        z = 127;
      } else if (z < -127) {
        z = -127;
      }
      next_dac = (uint8_t)(128 + z);
      next_l = (z > 0);
      continue;
    }

    // 5. 2x-Oversampled (64.0 kHz) 16.16 Chamberlin State-Variable Filter.
    int16_t x_cur_q5 = ((int16_t)adc_a - 512) << 3; // [-4096 .. +4088], +18 dB headroom
    int16_t x_mid_q5 = (int16_t)(((int32_t)x_prev_q5 + (int32_t)x_cur_q5) >> 1);
    x_prev_q5 = x_cur_q5;

    if (mode == VCF_MODE_LPF4) {
      uint16_t q4_u16 = SVF_Q4_U16[c8];
      svf_substep(&svf1, x_mid_q5, f_u16, q4_u16);
      svf_substep(&svf2, svf1.lp,  f_u16, q4_u16);
      svf_substep(&svf1, x_cur_q5, f_u16, q4_u16);
      svf_substep(&svf2, svf1.lp,  f_u16, q4_u16);
      next_dac = q5_to_dac8(svf2.lp, &next_l);
    } else {
      uint16_t q2_u16 = SVF_Q_U16[c8];
      svf_substep(&svf1, x_mid_q5, f_u16, q2_u16);
      svf_substep(&svf1, x_cur_q5, f_u16, q2_u16);

      int16_t out_q5;
      switch (mode) {
      case VCF_MODE_HPF:
        out_q5 = svf1.hp;
        break;
      case VCF_MODE_BPF:
        out_q5 = (int16_t)(mul_s16_u16_32(svf1.bp, SVF_BP_GAIN_U16[c8]) >> 16);
        break;
      default: // VCF_MODE_LPF
        out_q5 = svf1.lp;
        break;
      }
      next_dac = q5_to_dac8(out_q5, &next_l);
    }
  }
}
