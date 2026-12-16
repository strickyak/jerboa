// combo.c - Third-Generation Multi-Stage Chain Module (`third/combo.hex`)
// for jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32.0 kHz sample rate).
//
// Combines common multi-module signal chains on a single ATtiny1616.
// '*' marks which internal stage is controlled by physical Knob K (all other
// stages receive K = 0.0 V, and downstream stages receive B = 0.0 V unless
// routed internally from ADSR or via Mode 7's C -> LFO_SIN:B special rule):
//
//   1 (001, g  ) : TRI+E*+VCA - tri(A+C) -> vca2(B = adsr*(gate=B, K))  [default]
//   2 (010, y  ) : SIN+E*+VCA - sin(A+C) -> vca2(B = adsr*(gate=B, K))
//   3 (011, yg ) : ADSR*+VCA2 - external audio A -> vca2(B = adsr*(gate=B, K))
//   4 (100, r  ) : RAND+VCF*  - rand(32 kHz white noise) -> vcf*(cutoff = K+B)
//   5 (101, rg ) : TRI+ECHO*  - tri(A+B) -> echo*(delay = K)
//   6 (110, ry ) : VCA2+ECHO* - vca2(audio=A, gain=B) -> echo*(delay = K)
//   7 (111, ryg) : LFO:T+T*+S - lfo_tri(A+B) -> lfo_tri*(K) -> lfo_sin(B=C)

#include "../firmware/jerboa_third.h"
#include "../mod-vfo1/generated_vfo1_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

#define ECHO_BUF_LEN  1500U
#define VCF_RING_LEN  1024U
#define VCF_RING_MASK 1023U

enum {
  COMBO_MODE_TRI_ENV = 1U, // 001: g   -> tri + adsr* + vca2
  COMBO_MODE_SIN_ENV = 2U, // 010: y   -> sin + adsr* + vca2
  COMBO_MODE_ENV_VCA = 3U, // 011: yg  -> adsr* + vca2
  COMBO_MODE_RND_VCF = 4U, // 100: r   -> rand + vcf*
  COMBO_MODE_TRI_ECH = 5U, // 101: rg  -> tri + echo*
  COMBO_MODE_VCA_ECH = 6U, // 110: ry  -> vca2 + echo*
  COMBO_MODE_3LFO    = 7U, // 111: ryg -> lfo_tri + lfo_tri* + lfo_sin(B=C)
};

#define COMBO_VALID_MASK ((uint8_t)0xFEU) // All 7 octal modes 1..7 active

static const uint8_t COMBO_MODE_ORDER[7] = {
    COMBO_MODE_TRI_ENV,
    COMBO_MODE_SIN_ENV,
    COMBO_MODE_ENV_VCA,
    COMBO_MODE_RND_VCF,
    COMBO_MODE_TRI_ECH,
    COMBO_MODE_VCA_ECH,
    COMBO_MODE_3LFO,
};

// Shared 1,500-byte SRAM workspace:
//   - Modes 5 & 6 (ECHO*) use g_buf[0..1499].
//   - Mode 4 (RAND+VCF*) uses g_buf[0..1023] for the 1,024-sample VCF ring and
//     g_buf[1024..1279] for the 256-byte RC4 permutation state.
static uint8_t g_buf[ECHO_BUF_LEN];
#define g_rc4_state (&g_buf[VCF_RING_LEN])
static uint8_t g_rc4_x;
static uint8_t g_rc4_y;

static void clear_echo_buf_midscale(void) {
  for (uint16_t i = 0U; i < ECHO_BUF_LEN; i++) {
    g_buf[i] = 128U;
  }
}

static void clear_vcf_buf_midscale(void) {
  for (uint16_t i = 0U; i < VCF_RING_LEN; i++) {
    g_buf[i] = 128U;
  }
}

static void rc4_init(void) {
  static const uint8_t key[12] = {'R', 'a', 'n', 'd', 'o', 'm', 'S', 'e', 't', 'u', 'p', 0};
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

// Exponential tap spacing n (128..1) for the 8-tap [+1,+2,+2,+1,-1,-2,-2,-1]
// wavelet bandpass VCF @ 32 kHz (31.25 Hz .. 4,000 Hz).
static const uint8_t VCF_TAP_STEP[64] = {
    128, 118, 109, 101, 93, 86, 80, 74, 68, 63, 58, 54, 50, 46, 43, 39,
     36,  34,  31,  29, 27, 25, 23, 21, 19, 18, 17, 15, 14, 13, 12, 11,
     10,  10,   9,   8,  8,  7,  6,  6,  5,  5,  5,  4,  4,  4,  3,  3,
      3,   3,   2,   2,  2,  2,  2,  2,  1,  1,  1,  1,  1,  1,  1,  1,
};

// ADSR attack increment per 32 kHz tick (idx 0 ~ 10 ms .. idx 15 ~ 410 ms).
static const uint16_t ENV_ATTACK_STEP[16] = {
    205U, 150U, 112U, 84U, 64U, 50U, 41U, 32U,
    25U,  19U,  15U,  12U, 9U,  7U,  6U,  5U,
};

static uint32_t lookup_step_table(const uint32_t *table, uint16_t sum10) {
  if (sum10 > 3071U) {
    sum10 = 3071U;
  }
  uint16_t idx = sum10 >> 2;
  uint8_t frac = (uint8_t)(sum10 & 3U);

  uint32_t d0 = table[idx];
  uint32_t d1 = table[idx + 1U];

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

static inline uint8_t synth_sine(uint32_t phase) {
  uint8_t q = (uint8_t)(phase >> 30);
  uint8_t x = (uint8_t)((phase >> 22) & 0xFFU);
  uint8_t idx = (q & 1U) ? (uint8_t)(255U - x) : x;
  uint8_t half_amp = SIN_TABLE[idx] >> 1;
  return (q & 2U) ? (uint8_t)(127U - half_amp) : (uint8_t)(128U + half_amp);
}

static inline uint8_t synth_triangle(uint32_t phase) {
  uint16_t top = (uint16_t)(phase >> 16);
  if (top & 0x8000U) {
    return (uint8_t)((uint16_t)(~top) >> 7);
  }
  return (uint8_t)(top >> 7);
}

static uint8_t step_adsr(
    bool gate,
    uint8_t k8,
    uint8_t *env_phase,
    uint16_t *env16,
    bool *env_prev_gate) {
  const uint16_t sustain16 = 64U << 8;
  uint16_t atk_step = ENV_ATTACK_STEP[k8 >> 4];
  uint16_t dec_step = (uint16_t)(((atk_step << 1) + atk_step) >> 3);
  if (dec_step == 0U) {
    dec_step = 1U;
  }
  uint16_t rel_step = atk_step >> 3;
  if (rel_step == 0U) {
    rel_step = 1U;
  }

  uint8_t ph = *env_phase;
  uint16_t ev = *env16;
  if (gate && !(*env_prev_gate)) {
    ph = 1U;
  } else if (!gate) {
    ph = 0U;
  }
  *env_prev_gate = gate;

  if (ph == 1U) {
    if ((uint16_t)(0xFFFFU - ev) <= atk_step) {
      ev = 0xFFFFU;
      ph = 2U;
    } else {
      ev += atk_step;
    }
  } else if (ph == 2U) {
    if (ev > sustain16) {
      if ((uint16_t)(ev - sustain16) <= dec_step) {
        ev = sustain16;
      } else {
        ev -= dec_step;
      }
    } else {
      ev = sustain16;
    }
  } else {
    if (ev <= rel_step) {
      ev = 0U;
    } else {
      ev -= rel_step;
    }
  }

  *env_phase = ph;
  *env16 = ev;
  return (uint8_t)(ev >> 8);
}

static inline uint8_t eval_vca2(uint8_t audio_a, uint8_t gain_b, bool *out_pos) {
  int16_t a = (int16_t)audio_a - 128;
  int16_t g = (int16_t)gain_b - 4;
  if (g < 0) {
    g = 0;
  } else if (g > 255) {
    g = 255;
  }
  int16_t z = (int16_t)((a * g + 128) >> 8);
  *out_pos = (z > 0);
  return (uint8_t)(128 + z);
}

static uint8_t step_echo(
    uint8_t audio_a,
    uint8_t delay_k,
    uint16_t *echo_pos,
    uint8_t *echo_stretch,
    uint8_t *echo_out,
    bool *out_l) {
  uint8_t stretch_n = (uint8_t)(1U + (delay_k >> 3)); // 1..32
  uint8_t st = (uint8_t)(*echo_stretch + 1U);
  uint16_t pos = *echo_pos;
  if (st >= stretch_n) {
    st = 0U;
    uint8_t mix = (uint8_t)(((uint16_t)audio_a + (uint16_t)g_buf[pos]) >> 1);
    g_buf[pos] = mix;
    *echo_out = mix;
    pos++;
    if (pos >= ECHO_BUF_LEN) {
      pos = 0U;
    }
    *echo_pos = pos;
  }
  *echo_stretch = st;
  *out_l = (pos < (ECHO_BUF_LEN >> 3));
  return *echo_out;
}

static void reset_mode_state(
    uint8_t mode,
    uint8_t *env_phase,
    uint16_t *env16,
    bool *env_prev_gate,
    uint16_t *echo_pos,
    uint8_t *echo_stretch,
    uint8_t *echo_out,
    uint16_t *vcf_pos) {
  *env_phase = 0U;
  *env16 = 0U;
  *env_prev_gate = false;
  if (mode == COMBO_MODE_TRI_ECH || mode == COMBO_MODE_VCA_ECH) {
    clear_echo_buf_midscale();
    *echo_pos = 0U;
    *echo_stretch = 0U;
    *echo_out = 128U;
  } else if (mode == COMBO_MODE_RND_VCF) {
    clear_vcf_buf_midscale();
    rc4_init();
    *vcf_pos = 0U;
  }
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

  (void)jerboa_adc_blocking_read10(JERBOA_AIN_K);
  uint16_t adc_k = jerboa_adc_blocking_read10(JERBOA_AIN_K);
  uint16_t adc_a = jerboa_adc_blocking_read10(JERBOA_AIN_A);
  uint16_t adc_b = jerboa_adc_blocking_read10(JERBOA_AIN_B);
  uint16_t adc_c = jerboa_adc_blocking_read10(JERBOA_AIN_C);

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  uint8_t mode = third_init_mode(THIRD_MOD_COMBO, COMBO_MODE_TRI_ENV, COMBO_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  uint32_t phase1 = 0U;
  uint32_t phase2 = 0U;
  uint32_t phase3 = 0U;

  uint8_t env_phase = 0U;
  uint16_t env16 = 0U;
  bool env_prev_gate = false;

  uint16_t echo_pos = 0U;
  uint8_t echo_stretch = 0U;
  uint8_t echo_out = 128U;
  uint16_t vcf_pos = 0U;

  reset_mode_state(
      mode, &env_phase, &env16, &env_prev_gate,
      &echo_pos, &echo_stretch, &echo_out, &vcf_pos);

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

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, COMBO_VALID_MASK);
    third_tick_rgb_pwm10(&rgb_pwm_phase, rgb_on_mask);

    if ((ADC0_INTFLAGS & ADC_RESRDY_bm) != 0U) {
      uint16_t sample = jerboa_adc_read_res10();
      if (adc_slot == 0U) {
        adc_k = sample;
        adc_slot = 1U;
        ADC0_MUXPOS = JERBOA_AIN_A;
      } else if (adc_slot == 1U) {
        adc_a = sample;
        adc_slot = 2U;
        ADC0_MUXPOS = JERBOA_AIN_B;
      } else if (adc_slot == 2U) {
        adc_b = sample;
        adc_slot = 3U;
        ADC0_MUXPOS = JERBOA_AIN_C;
      } else {
        adc_c = sample;
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

    if (third_poll_push_mode(
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, COMBO_MODE_ORDER, 7U)) {
      changed = true;
    }

    if (changed) {
      reset_mode_state(
          mode, &env_phase, &env16, &env_prev_gate,
          &echo_pos, &echo_stretch, &echo_out, &vcf_pos);
      TCB0_INTFLAGS = TCB_CAPT_bm;
    }

    uint8_t in_k = (uint8_t)(adc_k >> 2);
    uint8_t in_a = (uint8_t)(adc_a >> 2);
    uint8_t in_b = (uint8_t)(adc_b >> 2);

    switch (mode) {
    case COMBO_MODE_TRI_ENV: {
      // 1 = tri + adsr* + vca2:
      //   tri(pitch = A + C) -> vca2:A, adsr*(gate = B > 2.17 V, speed = K) -> vca2:B.
      phase1 += lookup_step_table(VFO_STEP_TABLE, adc_a + adc_c);
      uint8_t osc_f = synth_triangle(phase1);
      uint8_t env_f = step_adsr(in_b > 128U, in_k, &env_phase, &env16, &env_prev_gate);
      next_dac = eval_vca2(osc_f, env_f, &next_l);
      break;
    }

    case COMBO_MODE_SIN_ENV: {
      // 2 = sin + adsr* + vca2:
      //   sin(pitch = A + C) -> vca2:A, adsr*(gate = B > 2.17 V, speed = K) -> vca2:B.
      phase1 += lookup_step_table(VFO_STEP_TABLE, adc_a + adc_c);
      uint8_t osc_f = synth_sine(phase1);
      uint8_t env_f = step_adsr(in_b > 128U, in_k, &env_phase, &env16, &env_prev_gate);
      next_dac = eval_vca2(osc_f, env_f, &next_l);
      break;
    }

    case COMBO_MODE_ENV_VCA: {
      // 3 = adsr* + vca2:
      //   physical A (external audio) -> vca2:A, adsr*(gate = B > 2.17 V, speed = K) -> vca2:B.
      uint8_t env_f = step_adsr(in_b > 128U, in_k, &env_phase, &env16, &env_prev_gate);
      next_dac = eval_vca2(in_a, env_f, &next_l);
      break;
    }

    case COMBO_MODE_RND_VCF: {
      // 4 = rand + vcf*:
      //   full 32 kHz RC4 white noise -> vcf:A, cutoff = K + B.
      uint8_t noise_f = rc4_next_byte();
      uint16_t cutoff = (uint16_t)in_k + (uint16_t)in_b;
      if (cutoff > 255U) {
        cutoff = 255U;
      }
      uint16_t n = (uint16_t)VCF_TAP_STEP[cutoff >> 2];

      vcf_pos = (vcf_pos + 1U) & VCF_RING_MASK;
      g_buf[vcf_pos] = noise_f;

      uint16_t p1 = (vcf_pos - n) & VCF_RING_MASK;
      uint16_t p2 = (p1 - n) & VCF_RING_MASK;
      uint16_t p3 = (p2 - n) & VCF_RING_MASK;
      uint16_t p4 = (p3 - n) & VCF_RING_MASK;
      uint16_t p5 = (p4 - n) & VCF_RING_MASK;
      uint16_t p6 = (p5 - n) & VCF_RING_MASK;
      uint16_t p7 = (p6 - n) & VCF_RING_MASK;

      int16_t pos_sum = (int16_t)noise_f +
                        ((int16_t)g_buf[p1] << 1) +
                        ((int16_t)g_buf[p2] << 1) +
                        (int16_t)g_buf[p3];
      int16_t neg_sum = (int16_t)g_buf[p4] +
                        ((int16_t)g_buf[p5] << 1) +
                        ((int16_t)g_buf[p6] << 1) +
                        (int16_t)g_buf[p7];

      int16_t z = (pos_sum - neg_sum) >> 2;
      if (z > 127) {
        z = 127;
      } else if (z < -127) {
        z = -127;
      }
      next_dac = (uint8_t)(128 + z);
      next_l = (z > 0);
      break;
    }

    case COMBO_MODE_TRI_ECH: {
      // 5 = tri + echo*:
      //   tri(pitch = A + B, K = 0) -> echo*(delay = K, B = 0).
      phase1 += lookup_step_table(VFO_STEP_TABLE, adc_a + adc_b);
      uint8_t tri_f = synth_triangle(phase1);
      next_dac = step_echo(tri_f, in_k, &echo_pos, &echo_stretch, &echo_out, &next_l);
      break;
    }

    case COMBO_MODE_VCA_ECH: {
      // 6 = vca2 + echo*:
      //   vca2(audio = A, gain = B, K = 0) -> echo*(delay = K, B = 0).
      bool vca_pos = false;
      uint8_t vca_f = eval_vca2(in_a, in_b, &vca_pos);
      next_dac = step_echo(vca_f, in_k, &echo_pos, &echo_stretch, &echo_out, &next_l);
      break;
    }

    default: { // COMBO_MODE_3LFO (7: ryg)
      // 7 = lfo_tri(A+B) -> lfo_tri*(K) -> lfo_sin(B=C):
      phase1 += lookup_step_table(LFO_STEP_TABLE, adc_a + adc_b);
      uint8_t f1 = synth_triangle(phase1);
      uint16_t f1_10 = ((uint16_t)f1 << 2) | (uint16_t)(f1 >> 6);

      phase2 += lookup_step_table(LFO_STEP_TABLE, f1_10 + adc_k);
      uint8_t f2 = synth_triangle(phase2);
      uint16_t f2_10 = ((uint16_t)f2 << 2) | (uint16_t)(f2 >> 6);

      phase3 += lookup_step_table(LFO_STEP_TABLE, f2_10 + adc_c);
      next_dac = synth_sine(phase3);
      next_l = ((phase3 & 0x80000000UL) == 0U);
      break;
    }
    }
  }
}
