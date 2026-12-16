// quantizer.c - Third-Generation 6-Mode 1.00 V/Oct Pitch Quantizer
// (`third/quantizer.hex`) for jerboa-1616-four (ATtiny1616-MNR @ 20 MHz, 32 kHz).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g  ) : MAJ      - Major scale            {0,2,4,5,7,9,11} (default)
//   2 (010, y  ) : MIN      - Natural Minor scale    {0,2,3,5,7,8,10}
//   3 (011, yg ) : CHRO     - Chromatic scale        {0..11}
//   5 (101, rg ) : 5MAJ     - Major Pentatonic       {0,2,4,7,9}
//   6 (110, ry ) : 5MIN     - Minor Pentatonic       {0,3,5,7,10}
//   7 (111, ryg) : 12356MIN - Minor 1,2,b3,5,b6      {0,2,3,7,8}
//
// Inputs (10-bit ADC0 against internal VREF = +4.34 V = 53 semitones @ 1.00 V/oct):
//   A + B (PA7 + PA4): Input 1.00 V/octave tone CV (0.00 V .. +4.34 V)
//   K + C (PA5 + PA1): Tonic key root (0..11 semitones) in all non-chromatic modes
//
// Outputs:
//   F (PA6 / DAC0.OUT): Quantized 1.00 V/octave tone CV (0.00 V .. +4.34 V)
//   L (PB4 + White LED): 15 ms note-change trigger pulse (with 2 ms re-trigger gap)

#include "../firmware/jerboa_third.h"
#include "../mod-mod3/generated_mod3_tables.h"

#define TCB0_PERIOD_32KHZ  (625U - 1U)
#define TRIG_PULSE_SAMPLES 480U
#define TRIG_GAP_SAMPLES   64U

enum {
  QUANT_MODE_MAJ      = 1U, // 001: g
  QUANT_MODE_MIN      = 2U, // 010: y
  QUANT_MODE_CHRO     = 3U, // 011: yg
  QUANT_MODE_5MAJ     = 5U, // 101: rg
  QUANT_MODE_5MIN     = 6U, // 110: ry
  QUANT_MODE_12356MIN = 7U, // 111: ryg
};

#define QUANT_VALID_MASK \
  ((uint8_t)((1U << QUANT_MODE_MAJ) | (1U << QUANT_MODE_MIN) | \
             (1U << QUANT_MODE_CHRO) | (1U << QUANT_MODE_5MAJ) | \
             (1U << QUANT_MODE_5MIN) | (1U << QUANT_MODE_12356MIN)))

static const uint8_t QUANT_MODE_ORDER[6] = {
    QUANT_MODE_MAJ,
    QUANT_MODE_MIN,
    QUANT_MODE_CHRO,
    QUANT_MODE_5MAJ,
    QUANT_MODE_5MIN,
    QUANT_MODE_12356MIN,
};

// 12-bit scale degree bitmasks (bit d = 1 if interval d semitones above tonic is in scale).
#define MASK12_MAJ      0x0AB5U // {0,2,4,5,7,9,11}
#define MASK12_MIN      0x05ADU // {0,2,3,5,7,8,10}
#define MASK12_CHRO     0x0FFFU // {0,1,2,3,4,5,6,7,8,9,10,11}
#define MASK12_5MAJ     0x0295U // {0,2,4,7,9}
#define MASK12_5MIN     0x04A9U // {0,3,5,7,10}
#define MASK12_12356MIN 0x018DU // {0,2,3,7,8}

static uint8_t g_allowed[MOD3_NUM_SEMITONES];

static uint16_t scale_mask12_for_mode(uint8_t mode) {
  switch (mode) {
  case QUANT_MODE_MAJ:
    return MASK12_MAJ;
  case QUANT_MODE_MIN:
    return MASK12_MIN;
  case QUANT_MODE_5MAJ:
    return MASK12_5MAJ;
  case QUANT_MODE_5MIN:
    return MASK12_5MIN;
  case QUANT_MODE_12356MIN:
    return MASK12_12356MIN;
  default:
    return MASK12_CHRO;
  }
}

static void rebuild_allowed_notes(uint8_t mode, uint8_t tonic) {
  uint16_t mask12 = scale_mask12_for_mode(mode);
  uint8_t deg = (tonic == 0U || tonic >= 12U) ? 0U : (uint8_t)(12U - tonic);
  for (uint8_t s = 0U; s < MOD3_NUM_SEMITONES; s++) {
    g_allowed[s] = ((mask12 & ((uint16_t)1U << deg)) != 0U) ? 1U : 0U;
    deg++;
    if (deg >= 12U) {
      deg = 0U;
    }
  }
}

static inline uint16_t abs_diff16(uint16_t a, uint16_t b) {
  return (a >= b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
}

// Updates tonic (0..11) from 10-bit parameter CV (0..1023) with hysteresis.
static uint8_t update_tonic_hyst(uint16_t kc10, uint8_t cur_tonic) {
  if (cur_tonic < 12U) {
    uint16_t center = (uint16_t)cur_tonic * 85U + 42U;
    if (abs_diff16(kc10, center) <= 49U) {
      return cur_tonic;
    }
  }
  uint8_t kc8 = (uint8_t)(kc10 >> 2);
  uint8_t t = (uint8_t)(((uint16_t)kc8 * 12U) >> 8);
  if (t > 11U) {
    t = 11U;
  }
  return t;
}

// Fast O(1) nearest-note quantizer in continuous 10-bit ADC voltage space,
// applying +-2 ADC counts (~10 cents) of hysteresis around midpoint boundaries.
static uint8_t quantize_cv10(uint16_t cv10, uint8_t prev_semi, bool is_chromatic) {
  uint8_t c = CHROMATIC_NEAREST_ADC10[cv10];
  uint8_t best_s = c;
  uint16_t best_d;

  if (is_chromatic) {
    best_d = abs_diff16(cv10, SEMI_CENTER_ADC10[c]);
  } else {
    best_d = 0xFFFFU;
    uint8_t s_dn = c;
    for (;;) {
      if (g_allowed[s_dn] != 0U) {
        best_s = s_dn;
        best_d = abs_diff16(cv10, SEMI_CENTER_ADC10[s_dn]);
        break;
      }
      if (s_dn == 0U) {
        break;
      }
      s_dn--;
    }

    uint8_t s_up = (g_allowed[c] != 0U && c < MOD3_MAX_SEMITONE) ? (uint8_t)(c + 1U) : c;
    while (s_up <= MOD3_MAX_SEMITONE) {
      if (g_allowed[s_up] != 0U) {
        uint16_t d_up = abs_diff16(cv10, SEMI_CENTER_ADC10[s_up]);
        if (d_up < best_d) {
          best_d = d_up;
          best_s = s_up;
        }
        break;
      }
      s_up++;
    }
  }

  if (prev_semi <= MOD3_MAX_SEMITONE && g_allowed[prev_semi] != 0U && best_s != prev_semi) {
    uint16_t prev_d = abs_diff16(cv10, SEMI_CENTER_ADC10[prev_semi]);
    if ((uint16_t)(best_d + 2U) >= prev_d) {
      return prev_semi;
    }
  }
  return best_s;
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
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_10BIT_gc;

  (void)jerboa_adc_blocking_read10(JERBOA_AIN_K);
  uint16_t adc_k = jerboa_adc_blocking_read10(JERBOA_AIN_K);
  uint16_t adc_a = jerboa_adc_blocking_read10(JERBOA_AIN_A);
  uint16_t adc_b = jerboa_adc_blocking_read10(JERBOA_AIN_B);
  uint16_t adc_c = jerboa_adc_blocking_read10(JERBOA_AIN_C);

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  uint8_t mode = third_init_mode(THIRD_MOD_QUANTIZER, QUANT_MODE_MAJ, QUANT_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  uint16_t init_kc = adc_k + adc_c;
  if (init_kc > 1023U) {
    init_kc = 1023U;
  }
  uint8_t tonic = update_tonic_hyst(init_kc, 0xFFU);
  rebuild_allowed_notes(mode, (mode == QUANT_MODE_CHRO) ? 0U : tonic);

  uint16_t init_cv = adc_a + adc_b;
  if (init_cv > 1023U) {
    init_cv = 1023U;
  }
  uint8_t cur_semi = quantize_cv10(init_cv, 0U, mode == QUANT_MODE_CHRO);
  uint8_t prev_out_semi = cur_semi;
  uint16_t trig_rem = 0U;
  uint8_t trig_gap = 0U;

  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint8_t next_dac = SEMI_DAC8[cur_semi];
  bool next_l = false;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, QUANT_VALID_MASK);
    third_tick_rgb_pwm10(&rgb_pwm_phase, rgb_on_mask);

    if ((ADC0_INTFLAGS & ADC_RESRDY_bm) != 0U) {
      uint16_t s = jerboa_adc_read_res10();
      if (adc_slot == 0U) {
        adc_k = s;
        adc_slot = 1U;
        ADC0_MUXPOS = JERBOA_AIN_A;
      } else if (adc_slot == 1U) {
        adc_a = s;
        adc_slot = 2U;
        ADC0_MUXPOS = JERBOA_AIN_B;
      } else if (adc_slot == 2U) {
        adc_b = s;
        adc_slot = 3U;
        ADC0_MUXPOS = JERBOA_AIN_C;
      } else {
        adc_c = s;
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

    if (third_poll_push_mode(
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, QUANT_MODE_ORDER, 6U)) {
      changed = true;
    }

    uint16_t cv10 = adc_a + adc_b;
    if (cv10 > 1023U) {
      cv10 = 1023U;
    }
    uint16_t kc10 = adc_k + adc_c;
    if (kc10 > 1023U) {
      kc10 = 1023U;
    }

    if (changed) {
      tonic = update_tonic_hyst(kc10, tonic);
      rebuild_allowed_notes(mode, (mode == QUANT_MODE_CHRO) ? 0U : tonic);
      trig_rem = 0U;
      trig_gap = 0U;
    } else if (mode != QUANT_MODE_CHRO) {
      uint8_t new_tonic = update_tonic_hyst(kc10, tonic);
      if (new_tonic != tonic) {
        tonic = new_tonic;
        rebuild_allowed_notes(mode, tonic);
      }
    }

    cur_semi = quantize_cv10(cv10, cur_semi, mode == QUANT_MODE_CHRO);
    next_dac = SEMI_DAC8[cur_semi];

    if (cur_semi != prev_out_semi) {
      prev_out_semi = cur_semi;
      if (trig_rem > 0U) {
        trig_gap = TRIG_GAP_SAMPLES;
      }
      trig_rem = TRIG_PULSE_SAMPLES;
    }

    if (trig_gap > 0U) {
      trig_gap--;
      next_l = false;
    } else if (trig_rem > 0U) {
      trig_rem--;
      next_l = true;
    } else {
      next_l = false;
    }
  }
}
