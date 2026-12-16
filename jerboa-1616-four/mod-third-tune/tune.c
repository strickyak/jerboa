// tune.c - Third-Generation Melody CV + Gate Sequencer (`third/tune.hex`)
// for jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32.0 kHz sample rate).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g) : JESU   - J. S. Bach, "Jesu, Joy of Man's Desiring" (BWV 147, default)
//   2 (010, y) : FREUDE - L. van Beethoven, "An die Freude / Ode to Joy" (Symphony No. 9)
//   4 (100, r) : NACHT  - W. A. Mozart, "Eine kleine Nachtmusik" (K. 525, I. Allegro)
//
// Inputs (8-bit ADC0 against internal VREF = +4.34 V):
//   K (PA5 / AIN5): Tempo knob (summed with B)
//   B (PA4 / AIN4): Tempo modulation CV (summed with K)
//   A (PA7 / AIN7): Optional 1.00 V/oct transposition CV (0 V unpatched = G major)
//
// Outputs:
//   F (PA6 / DAC0.OUT): Calibrated 1.00 V/oct melody pitch CV (0.00 V .. +4.34 V;
//                       held across rests so ADSR release tails decay cleanly)
//   L (PB4 + White LED): Gate pulse output (sustained across multi-beat notes with
//                        crisp articulation release before the next note; LOW on rests)

#include "../firmware/jerboa_third.h"
#include "generated_tune_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

enum {
  TUNE_MODE_JESU   = 1U, // 001: g
  TUNE_MODE_FREUDE = 2U, // 010: y
  TUNE_MODE_NACHT  = 4U, // 100: r
};

#define TUNE_VALID_MASK \
  ((uint8_t)((1U << TUNE_MODE_JESU) | (1U << TUNE_MODE_FREUDE) | (1U << TUNE_MODE_NACHT)))

static const uint8_t TUNE_MODE_ORDER[3] = {
    TUNE_MODE_JESU,
    TUNE_MODE_FREUDE,
    TUNE_MODE_NACHT,
};

static const tune_event_t *table_for_mode(uint8_t mode, uint8_t *out_len) {
  if (mode == TUNE_MODE_FREUDE) {
    *out_len = TUNE_FREUDE_LEN;
    return TUNE_FREUDE;
  }
  if (mode == TUNE_MODE_NACHT) {
    *out_len = TUNE_NACHT_LEN;
    return TUNE_NACHT;
  }
  *out_len = TUNE_JESU_LEN;
  return TUNE_JESU;
}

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

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  uint8_t mode = third_init_mode(THIRD_MOD_TUNE, TUNE_MODE_JESU, TUNE_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  uint8_t tbl_len = 0U;
  const tune_event_t *tbl = table_for_mode(mode, &tbl_len);
  uint8_t idx = 0U;
  uint8_t tune_div = 0U;
  uint16_t tune_phase = 0U;
  uint8_t cur_dur = tbl[0].dur;
  uint8_t rem_units = cur_dur;
  bool cur_is_rest = (tbl[0].dac == TUNE_REST);
  uint8_t base_dac = cur_is_rest ? 93U : tbl[0].dac;

  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint8_t next_dac = base_dac;
  bool next_l = !cur_is_rest;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, TUNE_VALID_MASK);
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
      } else {
        in_b = s;
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

    if (third_poll_push_mode(
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, TUNE_MODE_ORDER, 3U)) {
      changed = true;
    }

    if (changed) {
      tbl = table_for_mode(mode, &tbl_len);
      idx = 0U;
      tune_div = 0U;
      tune_phase = 0U;
      cur_dur = tbl[0].dur;
      rem_units = cur_dur;
      cur_is_rest = (tbl[0].dac == TUNE_REST);
      if (!cur_is_rest) {
        base_dac = tbl[0].dac;
      }
    } else {
      tune_div++;
      if (tune_div >= 3U) {
        tune_div = 0U;
        uint16_t inc = (uint16_t)(2U + (uint16_t)in_k + (uint16_t)in_b);
        uint16_t next_phase = (uint16_t)(tune_phase + inc);
        if (next_phase < tune_phase) {
          if (rem_units > 1U) {
            rem_units--;
          } else {
            idx++;
            if (idx >= tbl_len) {
              idx = 0U;
            }
            tune_event_t ev = tbl[idx];
            cur_dur = ev.dur;
            rem_units = ev.dur;
            if (ev.dac == TUNE_REST) {
              cur_is_rest = true;
            } else {
              cur_is_rest = false;
              base_dac = ev.dac;
            }
          }
        }
        tune_phase = next_phase;
      }
    }

    if (cur_is_rest) {
      next_l = false;
    } else if (rem_units > 1U) {
      next_l = true;
    } else {
      uint16_t gate_off = (cur_dur == 1U) ? 0xC000U : 0x8000U;
      next_l = (tune_phase < gate_off);
    }

    uint8_t trans = (in_a >= 4U) ? in_a : 0U;
    uint16_t d = (uint16_t)base_dac + (uint16_t)trans;
    if (d > 255U) {
      d = 255U;
    }
    next_dac = (uint8_t)d;
  }
}
