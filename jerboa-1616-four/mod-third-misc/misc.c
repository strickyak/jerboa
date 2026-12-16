// misc.c - Third-Generation Slew, Sample-Hold, ADSR Envelope, Random Noise,
// & Self-Clocked Random Sample-and-Hold (`third/misc.hex`)
// for jerboa-1616-four (ATtiny1616-MNR @ 20 MHz, 32.0 kHz sample rate).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g  ) : SLEW     - Slew limiter / portamento glide (default)
//   2 (010, y  ) : HOLD     - Track & Hold (tracks A while K+B is high; holds while K+B is low)
//   3 (011, yg ) : HOLDE    - Rising-Edge Sample & Hold (latches A on K+B rising edge)
//   4 (100, r  ) : ADSR     - Gate-triggered Attack-Decay-Sustain-Release envelope
//   5 (101, rg ) : RAND     - RC4 White Noise & Variable-Rate Stepped Random CV
//   7 (111, ryg) : RND_HOLD - RAND(A) + LFO_SQUARE(K+B; /2 if C > 2.5V) + HOLDE(A=RAND, B=LFO_SQUARE)

#include "../firmware/jerboa_third.h"
#include "../mod-vfo1/generated_vfo1_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

enum {
  MISC_MODE_SLEW     = 1U, // 001: g
  MISC_MODE_HOLD     = 2U, // 010: y
  MISC_MODE_HOLDE    = 3U, // 011: yg
  MISC_MODE_ADSR     = 4U, // 100: r
  MISC_MODE_RAND     = 5U, // 101: rg
  MISC_MODE_RND_HOLD = 7U, // 111: ryg
};

#define MISC_VALID_MASK \
  ((uint8_t)((1U << MISC_MODE_SLEW) | (1U << MISC_MODE_HOLD) | \
             (1U << MISC_MODE_HOLDE) | (1U << MISC_MODE_ADSR) | \
             (1U << MISC_MODE_RAND) | (1U << MISC_MODE_RND_HOLD)))

static const uint8_t MISC_MODE_ORDER[6] = {
    MISC_MODE_SLEW,
    MISC_MODE_HOLD,
    MISC_MODE_HOLDE,
    MISC_MODE_ADSR,
    MISC_MODE_RAND,
    MISC_MODE_RND_HOLD,
};

// RC4 Pseudo-Random Byte Generator (from mod2.c / jerboa-attiny85 random.h).
static uint8_t g_rc4_state[256];
static uint8_t g_rc4_x;
static uint8_t g_rc4_y;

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

static uint8_t rc4_next_byte(void) {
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

static inline uint32_t lookup_lfo_step(uint16_t sum10) {
  if (sum10 > 3071U) {
    sum10 = 3071U;
  }
  uint16_t idx = sum10 >> 2;
  uint8_t frac = (uint8_t)(sum10 & 3U);

  uint32_t d0 = LFO_STEP_TABLE[idx];
  uint32_t d1 = LFO_STEP_TABLE[idx + 1U];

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

// Maximum 8.8 fixed-point slew change per 32 kHz tick (full-scale = 65280):
//   idx 0 = 3 (~680 ms glide) -> idx 7 = 96 (~21 ms) -> idx 15 = 8192 (0.25 ms).
static const uint16_t SLEW_MAX_DELTA16[16] = {
    3U,   5U,   9U,    16U,   28U,   52U,   96U,   176U,
    320U, 576U, 1024U, 1792U, 2816U, 4352U, 6144U, 8192U,
};

// Attack increment per 32 kHz tick (0..65535 full-scale):
//   idx 0 (~10 ms), idx 6 (~50 ms), idx 15 (~410 ms).
static const uint16_t ENV_ATTACK_STEP[16] = {
    205U, 150U, 112U, 84U, 64U, 50U, 41U, 32U,
    25U,  19U,  15U,  12U, 9U,  7U,  6U,  5U,
};

static inline uint8_t adc_read8(void) {
  uint8_t lo = ADC0_RESL;
  (void)ADC0_RESH;
  return lo;
}

static uint8_t adc_blocking_read8(uint8_t muxpos) {
  ADC0_MUXPOS = muxpos;
  ADC0_INTFLAGS = ADC_RESRDY_bm;
  ADC0_COMMAND = ADC_STCONV_bm;
  while ((ADC0_INTFLAGS & ADC_RESRDY_bm) == 0U) {
  }
  return adc_read8();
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

  DAC0_DATA = 0U;
  DAC0_CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;

  ADC0_CTRLB = 0x00;
  ADC0_CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV16_gc;
  ADC0_SAMPCTRL = 2U;
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_8BIT_gc;

  (void)adc_blocking_read8(JERBOA_AIN_K);
  uint8_t in_k = adc_blocking_read8(JERBOA_AIN_K);
  uint8_t in_a = adc_blocking_read8(JERBOA_AIN_A);
  uint8_t in_b = adc_blocking_read8(JERBOA_AIN_B);
  uint8_t in_c = adc_blocking_read8(JERBOA_AIN_C);
  bool c_halve = (in_c >= THIRD_C_SUBOCT_MID8);

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  rc4_init();

  uint8_t mode = third_init_mode(THIRD_MOD_MISC, MISC_MODE_SLEW, MISC_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  uint16_t slew16 = (uint16_t)in_a << 8;
  uint8_t hold_val = in_a;
  bool holde_high = (((uint16_t)in_b + (uint16_t)in_k) >= 0xE0U);
  uint8_t env_phase = 0U;
  uint16_t env16 = 0U;
  bool env_prev_gate = false;
  uint16_t rand_wait = 0U;
  uint8_t rand_val = rc4_next_byte();
  uint32_t lfo_phase = 0U;
  uint8_t sh_val = rand_val;

  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint8_t next_dac = 0U;
  bool next_l = false;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, MISC_VALID_MASK);
    third_tick_rgb_pwm10(&rgb_pwm_phase, rgb_on_mask);

    if ((ADC0_INTFLAGS & ADC_RESRDY_bm) != 0U) {
      uint8_t s = adc_read8();
      if (adc_slot == 0U) {
        in_k = s;
        adc_slot = 1U;
        ADC0_MUXPOS = JERBOA_AIN_A;
      } else if (adc_slot == 1U) {
        in_a = s;
        adc_slot = 2U;
        ADC0_MUXPOS = JERBOA_AIN_B;
      } else if (adc_slot == 2U) {
        in_b = s;
        adc_slot = 3U;
        ADC0_MUXPOS = JERBOA_AIN_C;
      } else {
        c_halve = third_update_c_suboct8(s, c_halve);
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

    if (third_poll_push_mode(
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, MISC_MODE_ORDER, 6U)) {
      changed = true;
    }

    if (changed) {
      if (mode == MISC_MODE_SLEW) {
        slew16 = (uint16_t)in_a << 8;
      } else if (mode == MISC_MODE_HOLD) {
        hold_val = in_a;
      } else if (mode == MISC_MODE_HOLDE) {
        hold_val = in_a;
        holde_high = (((uint16_t)in_b + (uint16_t)in_k) >= 0xE0U);
      } else if (mode == MISC_MODE_ADSR) {
        env_phase = 0U;
        env16 = 0U;
        env_prev_gate = false;
      } else if (mode == MISC_MODE_RAND) {
        rand_wait = 0U;
        rand_val = rc4_next_byte();
      } else {
        rand_wait = 0U;
        rand_val = rc4_next_byte();
        lfo_phase = 0U;
        sh_val = rand_val;
      }
    }

    switch (mode) {
    case MISC_MODE_SLEW: {
      uint16_t k_sum = (uint16_t)in_k + (uint16_t)in_b;
      if (k_sum > 255U) {
        k_sum = 255U;
      }
      uint16_t max_d16 = SLEW_MAX_DELTA16[k_sum >> 4];
      uint16_t target16 = (uint16_t)in_a << 8;
      bool slewing = false;

      if (target16 < slew16) {
        uint16_t diff = slew16 - target16;
        if (diff > max_d16) {
          slew16 -= max_d16;
          slewing = true;
        } else {
          slew16 = target16;
        }
      } else if (target16 > slew16) {
        uint16_t diff = target16 - slew16;
        if (diff > max_d16) {
          slew16 += max_d16;
          slewing = true;
        } else {
          slew16 = target16;
        }
      }

      next_dac = (uint8_t)(slew16 >> 8);
      next_l = slewing;
      break;
    }

    case MISC_MODE_HOLD: {
      // Track & Hold: tracks A while (K + B) >= 0xE0, holds while (K + B) is low.
      bool sample_now = ((uint16_t)in_b + (uint16_t)in_k) >= 0xE0U;
      if (sample_now) {
        hold_val = in_a;
        next_l = false;
      } else {
        next_l = true;
      }
      next_dac = hold_val;
      break;
    }

    case MISC_MODE_HOLDE: {
      // Rising-edge Sample & Hold: latches one snapshot of A onto F when (K + B)
      // rises >= 0xE0, and re-arms once (K + B) falls < 0xD0 (Schmitt hysteresis
      // prevents chatter on slow analog LFO waves). L emits the Schmitt gate.
      uint16_t kb = (uint16_t)in_b + (uint16_t)in_k;
      if (!holde_high) {
        if (kb >= 0xE0U) {
          holde_high = true;
          hold_val = in_a;
        }
      } else if (kb < 0xD0U) {
        holde_high = false;
      }
      next_dac = hold_val;
      next_l = holde_high;
      break;
    }

    case MISC_MODE_RAND: {
      // K <= 32 runs at full 32 kHz white noise; higher K slows down to ~48 Hz S&H noise.
      uint16_t wait_limit = 0U;
      if (in_k > 32U) {
        uint16_t d = (uint16_t)(in_k - 32U);
        wait_limit = d + (d << 1); // 3 * (in_k - 32)
      }
      if (rand_wait >= wait_limit) {
        rand_wait = 0U;
        rand_val = rc4_next_byte();
      } else {
        rand_wait++;
      }
      next_dac = rand_val;
      next_l = (rand_val > 240U);
      break;
    }

    case MISC_MODE_RND_HOLD: {
      // ryg = RAND(A) + LFO_SQUARE(K+B) + HOLD(A from RAND, B from LFO_SQUARE):
      //   1. RAND(A): RC4 random byte generator with rate divider controlled by physical A
      //      (unpatched A = 0 V -> full 32 kHz uniform random stream).
      uint16_t wait_limit = 0U;
      if (in_a > 32U) {
        uint16_t d = (uint16_t)(in_a - 32U);
        wait_limit = d + (d << 1); // 3 * (in_a - 32)
      }
      if (rand_wait >= wait_limit) {
        rand_wait = 0U;
        rand_val = rc4_next_byte();
      } else {
        rand_wait++;
      }

      //   2. LFO_SQUARE(K+B): 1.00 V/oct LFO clock (0.25 Hz @ 0 V, 5.06 Hz @ +4.34 V,
      //      up to 102.5 Hz @ +8.68 V summed; halved by -1 octave if C > 2.50 V).
      uint16_t k10 = ((uint16_t)in_k << 2) | (uint16_t)(in_k >> 6);
      uint16_t b10 = ((uint16_t)in_b << 2) | (uint16_t)(in_b >> 6);
      uint32_t prev_phase = lfo_phase;
      uint32_t step = lookup_lfo_step(k10 + b10);
      if (c_halve) {
        step >>= 1;
        if (step == 0U) {
          step = 1U;
        }
      }
      lfo_phase += step;

      //   3. Rising-edge HOLD: latch one clean random voltage from RAND(A) onto F at
      //      each LFO_SQUARE rising edge, and emit the 50:50 LFO_SQUARE gate on L!
      if (lfo_phase < prev_phase) {
        sh_val = rand_val;
      }
      next_dac = sh_val;
      next_l = ((lfo_phase & 0x80000000UL) == 0U);
      break;
    }

    default: { // MISC_MODE_ADSR (r)
      const uint16_t sustain16 = 64U << 8;
      bool gate = (in_b > 128U);
      uint16_t atk_step = ENV_ATTACK_STEP[in_k >> 4];
      uint16_t dec_step = (uint16_t)(((atk_step << 1) + atk_step) >> 3);
      if (dec_step == 0U) {
        dec_step = 1U;
      }
      uint16_t rel_step = atk_step >> 3;
      if (rel_step == 0U) {
        rel_step = 1U;
      }

      if (gate && !env_prev_gate) {
        env_phase = 1U;
      } else if (!gate) {
        env_phase = 0U;
      }
      env_prev_gate = gate;

      if (env_phase == 1U) {
        if ((uint16_t)(0xFFFFU - env16) <= atk_step) {
          env16 = 0xFFFFU;
          env_phase = 2U;
        } else {
          env16 += atk_step;
        }
      } else if (env_phase == 2U) {
        if (env16 > sustain16) {
          if ((uint16_t)(env16 - sustain16) <= dec_step) {
            env16 = sustain16;
          } else {
            env16 -= dec_step;
          }
        } else {
          env16 = sustain16;
        }
      } else {
        if (env16 <= rel_step) {
          env16 = 0U;
        } else {
          env16 -= rel_step;
        }
      }

      next_dac = (uint8_t)(env16 >> 8);
      next_l = gate;
      break;
    }
    }
  }
}
