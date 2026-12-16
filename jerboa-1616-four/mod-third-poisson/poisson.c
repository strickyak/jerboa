// poisson.c - Third-Generation Stochastic Poisson Arrival CV/Gate & Windchime
// Synthesizer (`third/poisson.hex`) for jerboa-1616-four
// (ATtiny1616-MNR @ 20.000 MHz, 32.000 kHz sample rate).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g ) : P1/3  - Poisson random CV (0..+4.34 V) + L gate = 1/3 scale (default)
//   2 (010, y ) : P1/5  - Poisson random CV (0..+4.34 V) + L gate = 1/5 scale
//   3 (011, yg) : WIND3 - P1/3 -> MIN6/9 -> TRI(+A) -> ADSR(C) -> VCA2 windchime
//   4 (100, r ) : P1/8  - Poisson random CV (0..+4.34 V) + L gate = 1/8 scale
//   5 (101, rg) : WIND5 - P1/5 -> MIN6/9 -> TRI(+A) -> ADSR(C) -> VCA2 windchime
//   6 (110, ry) : WIND8 - P1/8 -> MIN6/9 -> TRI(+A) -> ADSR(C) -> VCA2 windchime
//
// Lookahead 1/2-Tone-Gap Gate Rule:
//   At each arrival, the dimensionless exponential wait to the *next* arrival
//   (-ln U) is drawn in advance. If the next arrival will occur so soon that
//   L's normal duration (1/3, 1/5, or 1/8 of the time scale) would leave less
//   than 1/2 of the tone interval as a LOW gap, L drops halfway through the
//   tone (`min(L_norm, 0.5 * gap)`), guaranteeing >= 50% LOW release gap.
//
// Inputs (10-bit ADC0 @ 4.34 V internal VREF):
//   K + B (PA5 + PA4): Exponential Poisson time scale tau (4.0 s @ 0 V -> 0.50 s
//                      @ +2.17 V -> 62.5 ms @ +4.34 V -> 15.6 ms @ +5.8 V summed)
//   A     (PA7):       Optional 1.00 V/oct upward pitch transpose in WIND3/5/8
//   C     (PA1):       Optional ADSR decay/release lengthening CV in WIND3/5/8
//
// Outputs:
//   F (PA6 / DAC0.OUT): Latched random CV 0..+4.34 V (P1/*) or Windchime audio (WIND*)
//   L (PB4 + White LED): Lookahead-capped envelope gate matching each tone

#include "../firmware/jerboa_third.h"
#include "../mod-vfo1/generated_vfo1_tables.h"
#include "generated_poisson_tables.h"

#define TCB0_PERIOD_32KHZ  (625U - 1U)
#define ADDR_SIGROW_SERNUM 0x1103U

// Minimum 8-sample (0.25 ms) HIGH and LOW pulse floors so external 3-channel
// multiplexed ADC modules (e.g. MISC ADSR @ 10.67 kHz/ch) never miss an edge.
#define MIN_EDGE_TICKS 8U

enum {
  POISSON_MODE_P3    = 1U, // 001: g
  POISSON_MODE_P5    = 2U, // 010: y
  POISSON_MODE_WIND3 = 3U, // 011: yg
  POISSON_MODE_P8    = 4U, // 100: r
  POISSON_MODE_WIND5 = 5U, // 101: rg
  POISSON_MODE_WIND8 = 6U, // 110: ry
};

#define POISSON_VALID_MASK \
  ((uint8_t)((1U << POISSON_MODE_P3) | (1U << POISSON_MODE_P5) | \
             (1U << POISSON_MODE_WIND3) | (1U << POISSON_MODE_P8) | \
             (1U << POISSON_MODE_WIND5) | (1U << POISSON_MODE_WIND8)))

static const uint8_t POISSON_MODE_ORDER[6] = {
    POISSON_MODE_P3,
    POISSON_MODE_P5,
    POISSON_MODE_P8,
    POISSON_MODE_WIND3,
    POISSON_MODE_WIND5,
    POISSON_MODE_WIND8,
};

// Precomputed multiples k * POISSON_LN2_Q12 (k = 0..15) for multiply-free -ln(U).
static const uint16_t LN2_K_Q12[16] = {
    0U,     2839U,  5678U,  8517U,  11356U, 14195U, 17034U, 19873U,
    22712U, 25551U, 28390U, 31229U, 34068U, 36907U, 39746U, 42585U,
};

// Windchime ADSR envelope rates @ 32.0 kHz (full-scale env16 = 65535):
//   - Crisp mallet attack (~15 ms -> +137/tick)
//   - Singing decay (100% -> 25% sustain) & release (-> 0%), lengthened by C:
//     idx 0 (C = 0 V): ~190 ms decay, ~300 ms chime release
//     idx 15 (C = +4.34 V): ~1.5 s cathedral chime decay/release
#define WIND_ATTACK_STEP 137U
#define WIND_SUSTAIN16   (64U << 8)

static const uint8_t WIND_DECAY_STEP[16] = {
    8U, 7U, 6U, 6U, 5U, 5U, 4U, 4U,
    3U, 3U, 3U, 2U, 2U, 2U, 1U, 1U,
};

static const uint8_t WIND_RELEASE_STEP[16] = {
    5U, 5U, 4U, 4U, 4U, 3U, 3U, 3U,
    2U, 2U, 2U, 2U, 1U, 1U, 1U, 1U,
};

static uint8_t g_rc4_state[256];
static uint8_t g_rc4_x;
static uint8_t g_rc4_y;

// Seeds RC4 using both the standard key and this ATtiny1616's unique 80-bit
// factory silicon serial number (SIGROW 0x1103..0x110C) + boot ADC entropy,
// so multiple X/Y/Z/T modules running POISSON / WIND* produce independent,
// uncorrelated polyphonic windchime streams.
static void rc4_init_unique(uint16_t adc_seed) {
  static const uint8_t base_key[12] = {
      'P', 'o', 'i', 's', 's', 'o', 'n', 'C', 'h', 'i', 'm', 'e'
  };
  uint8_t key[12];
  for (uint8_t i = 0U; i < 10U; i++) {
    key[i] = (uint8_t)(base_key[i] ^ MMIO8(ADDR_SIGROW_SERNUM + i));
  }
  key[10] = (uint8_t)(base_key[10] ^ (uint8_t)(adc_seed & 0xFFU));
  key[11] = (uint8_t)(base_key[11] ^ (uint8_t)(adc_seed >> 8));

  for (uint16_t i = 0U; i < 256U; i++) {
    g_rc4_state[i] = (uint8_t)i;
  }
  g_rc4_x = 0U;
  g_rc4_y = 0U;
  uint8_t idx1 = 0U;
  uint8_t idx2 = 0U;
  for (uint16_t i = 0U; i < 256U; i++) {
    idx2 = (uint8_t)(key[idx1] + g_rc4_state[i] + idx2);
    uint8_t tmp = g_rc4_state[i];
    g_rc4_state[i] = g_rc4_state[idx2];
    g_rc4_state[idx2] = tmp;
    idx1++;
    if (idx1 >= 12U) {
      idx1 = 0U;
    }
  }
}

static inline uint8_t rc4_next_byte(void) {
  uint8_t x = (uint8_t)(g_rc4_x + 1U);
  uint8_t sx = g_rc4_state[x];
  uint8_t y = (uint8_t)(sx + g_rc4_y);
  uint8_t sy = g_rc4_state[y];
  g_rc4_state[x] = sy;
  g_rc4_state[y] = sx;
  g_rc4_x = x;
  g_rc4_y = y;
  return g_rc4_state[(uint8_t)(sx + sy)];
}

// Draws an exact exponentially distributed variate -ln(U) in Q12 (mean = 4096,
// range 32 .. 45424 = 0.0078 .. 11.09 * tau) via clz16 + 6-bit mantissa LUT.
static uint16_t draw_poisson_exp_q12(void) {
  uint16_t u = ((uint16_t)rc4_next_byte() << 8) | (uint16_t)rc4_next_byte();
  if (u == 0U) {
    u = 1U;
  }
  uint8_t k = 0U;
  while ((u & 0x8000U) == 0U) {
    u <<= 1;
    k++;
  }
  uint8_t mant6 = (uint8_t)((u >> 9) & 0x3FU);
  uint16_t exp_q12 = LN2_K_Q12[k] + NEG_LN_MANT_Q12[mant6];
  if (exp_q12 < 8U) {
    exp_q12 = 8U;
  }
  return exp_q12;
}

static inline uint16_t gate_norm_q12_for_mode(uint8_t mode) {
  if (mode == POISSON_MODE_P3 || mode == POISSON_MODE_WIND3) {
    return POISSON_GATE3_Q12;
  }
  if (mode == POISSON_MODE_P5 || mode == POISSON_MODE_WIND5) {
    return POISSON_GATE5_Q12;
  }
  return POISSON_GATE8_Q12;
}

static inline bool is_wind_mode(uint8_t mode) {
  return (mode == POISSON_MODE_WIND3) ||
         (mode == POISSON_MODE_WIND5) ||
         (mode == POISSON_MODE_WIND8);
}

static inline uint32_t lookup_tau_step(uint16_t kb10) {
  if (kb10 > 2047U) {
    kb10 = 2047U;
  }
  uint16_t idx = kb10 >> 2;
  uint8_t frac = (uint8_t)(kb10 & 3U);

  uint32_t d0 = POISSON_TAU_STEP[idx];
  uint32_t d1 = POISSON_TAU_STEP[idx + 1U];
  uint32_t diff = d1 - d0;
  uint32_t step = d0;
  if (frac & 2U) {
    step += (diff >> 1);
  }
  if (frac & 1U) {
    step += (diff >> 2);
  }
  return step;
}

static inline uint32_t lookup_vfo_step(uint16_t sum10) {
  if (sum10 > 3071U) {
    sum10 = 3071U;
  }
  uint16_t idx = sum10 >> 2;
  uint8_t frac = (uint8_t)(sum10 & 3U);

  uint32_t d0 = VFO_STEP_TABLE[idx];
  uint32_t d1 = VFO_STEP_TABLE[idx + 1U];
  uint32_t diff = d1 - d0;
  uint32_t step = d0;
  if (frac & 2U) {
    step += (diff >> 1);
  }
  if (frac & 1U) {
    step += (diff >> 2);
  }
  return step;
}

static inline uint8_t synth_triangle(uint32_t phase) {
  uint16_t top = (uint16_t)(phase >> 16);
  if (top & 0x8000U) {
    return (uint8_t)((uint16_t)(~top) >> 7);
  }
  return (uint8_t)(top >> 7);
}

static inline uint8_t eval_vca2(uint8_t audio8, uint8_t gain8) {
  int16_t a = (int16_t)audio8 - 128;
  int16_t g = (int16_t)gain8;
  int16_t z = (int16_t)((a * g + 128) >> 8);
  return (uint8_t)(128 + z);
}

static inline uint16_t adc_read10(void) {
  uint8_t lo = ADC0_RESL;
  uint8_t hi = ADC0_RESH;
  return (uint16_t)lo | ((uint16_t)hi << 8);
}

static uint16_t adc_blocking_read10(uint8_t muxpos) {
  ADC0_MUXPOS = muxpos;
  ADC0_INTFLAGS = ADC_RESRDY_bm;
  ADC0_COMMAND = ADC_STCONV_bm;
  while ((ADC0_INTFLAGS & ADC_RESRDY_bm) == 0U) {
  }
  return adc_read10();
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

  ADC0_CTRLB = 0x00;
  ADC0_CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV16_gc;
  ADC0_SAMPCTRL = 2U;
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_10BIT_gc;

  (void)adc_blocking_read10(JERBOA_AIN_K);
  uint16_t in_k10 = adc_blocking_read10(JERBOA_AIN_K);
  uint16_t in_b10 = adc_blocking_read10(JERBOA_AIN_B);
  uint16_t in_a10 = adc_blocking_read10(JERBOA_AIN_A);
  uint16_t in_c10 = adc_blocking_read10(JERBOA_AIN_C);

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  uint8_t mode = third_init_mode(THIRD_MOD_POISSON, POISSON_MODE_P3, POISSON_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  rc4_init_unique(in_k10 ^ (in_a10 << 3) ^ (in_b10 << 5) ^ ((uint16_t)mode << 8));

  // Initial tone arrival + lookahead gap to the second tone:
  uint8_t latched_dac8 = rc4_next_byte();
  uint16_t quant_cv10 = MIN69_QUANT_CV10[latched_dac8];
  uint16_t smooth_a10 = in_a10;

  uint16_t gap_q12 = draw_poisson_exp_q12();
  uint16_t half_q12 = gap_q12 >> 1;
  uint16_t norm_q12 = gate_norm_q12_for_mode(mode);
  uint16_t gate_q12 = (norm_q12 <= half_q12) ? norm_q12 : half_q12;
  uint32_t target_acc = (uint32_t)gap_q12 << 16;
  uint32_t gate_end_acc = (uint32_t)gate_q12 << 16;
  uint32_t tau_acc = 0UL;

  bool gate_high = true;
  uint8_t high_ticks = 0U;
  uint8_t low_ticks = 0U;

  // Windchime voice state (TRI + ADSR + VCA2):
  uint32_t vco_phase = 0UL;
  uint32_t vco_step = lookup_vfo_step(quant_cv10 + smooth_a10);
  uint8_t env_phase = 1U;
  uint16_t env16 = 0U;

  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint8_t next_dac = is_wind_mode(mode) ? 128U : latched_dac8;
  bool next_l = true;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, POISSON_VALID_MASK);
    third_tick_rgb_pwm10(&rgb_pwm_phase, rgb_on_mask);

    if ((ADC0_INTFLAGS & ADC_RESRDY_bm) != 0U) {
      uint16_t s = adc_read10();
      if (adc_slot == 0U) {
        in_k10 = s;
        adc_slot = 1U;
        ADC0_MUXPOS = JERBOA_AIN_B;
      } else if (adc_slot == 1U) {
        in_b10 = s;
        adc_slot = 2U;
        ADC0_MUXPOS = JERBOA_AIN_A;
      } else if (adc_slot == 2U) {
        in_a10 = s;
        smooth_a10 = (uint16_t)((int16_t)smooth_a10 + (((int16_t)s - (int16_t)smooth_a10) >> 2));
        adc_slot = 3U;
        ADC0_MUXPOS = JERBOA_AIN_C;
      } else {
        in_c10 = s;
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

    if (third_poll_push_mode(
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, POISSON_MODE_ORDER, 6U)) {
      changed = true;
    }

    if (changed) {
      // Re-compute gate_end_acc for the new mode's 1/3, 1/5, or 1/8 ratio,
      // and strike a fresh note immediately so switching modes gives instant feedback.
      latched_dac8 = rc4_next_byte();
      quant_cv10 = MIN69_QUANT_CV10[latched_dac8];
      gap_q12 = draw_poisson_exp_q12();
      half_q12 = gap_q12 >> 1;
      norm_q12 = gate_norm_q12_for_mode(mode);
      gate_q12 = (norm_q12 <= half_q12) ? norm_q12 : half_q12;
      target_acc = (uint32_t)gap_q12 << 16;
      gate_end_acc = (uint32_t)gate_q12 << 16;
      tau_acc = 0UL;
      gate_high = true;
      high_ticks = 0U;
      low_ticks = 0U;
      env_phase = 1U;
      env16 = 0U;
    }

    // 1. Advance dimensionless Poisson tau accumulator at rate set by (K + B).
    uint32_t step_tau = lookup_tau_step(in_k10 + in_b10);
    if ((uint32_t)(0xFFFFFFFFUL - tau_acc) <= step_tau) {
      tau_acc = 0xFFFFFFFFUL;
    } else {
      tau_acc += step_tau;
    }

    // 2. Lookahead gate & Poisson arrival state machine:
    if (gate_high) {
      if (high_ticks < 255U) {
        high_ticks++;
      }
      if (tau_acc >= gate_end_acc && high_ticks >= MIN_EDGE_TICKS) {
        gate_high = false;
        low_ticks = 0U;
        env_phase = 0U; // Begin ADSR Release phase when L drops
      }
    } else {
      if (low_ticks < 255U) {
        low_ticks++;
      }
      if (tau_acc >= target_acc && low_ticks >= MIN_EDGE_TICKS) {
        uint32_t rem = tau_acc - target_acc;
        if (rem >= step_tau) {
          rem = 0UL;
        }
        tau_acc = rem;

        // Latch new random voltage (0 .. +4.34 V) & look ahead to next gap:
        latched_dac8 = rc4_next_byte();
        quant_cv10 = MIN69_QUANT_CV10[latched_dac8];
        gap_q12 = draw_poisson_exp_q12();
        half_q12 = gap_q12 >> 1;
        norm_q12 = gate_norm_q12_for_mode(mode);
        gate_q12 = (norm_q12 <= half_q12) ? norm_q12 : half_q12;
        target_acc = (uint32_t)gap_q12 << 16;
        gate_end_acc = (uint32_t)gate_q12 << 16;

        gate_high = true;
        high_ticks = 0U;
        low_ticks = 0U;
        env_phase = 1U; // Re-strike chime attack smoothly from current env16
      }
    }

    next_l = gate_high;

    // 3. Output stage: direct latched CV (P1/3, P1/5, P1/8) or Windchime voice
    //    MIN6/9 + TRI(+A) + ADSR(C) + VCA2 (WIND3, WIND5, WIND8).
    if (!is_wind_mode(mode)) {
      next_dac = latched_dac8;
    } else {
      vco_step = lookup_vfo_step(quant_cv10 + smooth_a10);
      vco_phase += vco_step;
      uint8_t tri8 = synth_triangle(vco_phase);

      uint8_t c_idx = (uint8_t)(in_c10 >> 6);
      if (env_phase == 1U) {
        if ((uint16_t)(0xFFFFU - env16) <= WIND_ATTACK_STEP) {
          env16 = 0xFFFFU;
          env_phase = 2U;
        } else {
          env16 += WIND_ATTACK_STEP;
        }
      } else if (env_phase == 2U) {
        uint16_t dec = WIND_DECAY_STEP[c_idx];
        if (env16 > WIND_SUSTAIN16) {
          if ((uint16_t)(env16 - WIND_SUSTAIN16) <= dec) {
            env16 = WIND_SUSTAIN16;
          } else {
            env16 -= dec;
          }
        } else {
          env16 = WIND_SUSTAIN16;
        }
      } else {
        uint16_t rel = WIND_RELEASE_STEP[c_idx];
        if (env16 <= rel) {
          env16 = 0U;
        } else {
          env16 -= rel;
        }
      }

      next_dac = eval_vca2(tri8, (uint8_t)(env16 >> 8));
    }
  }
}
