// fm.c - Third-Generation Through-Zero Phase-Modulated FM Synthesizer
// (`third/fm.hex`) for jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32 kHz).
//
// Implements John Chowning / Yamaha DX7 Phase Modulation (PM):
//   y(t) = sin(phase_c(t) + I(K+B) * sin(phase_m(t)))
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g  ) : FM1:1 - 1:1 Mod:Car ratio (all harmonics 1,2,3..; DX7 brass/saw, default)
//   2 (010, y  ) : FM2:1 - 2:1 Mod:Car ratio (odd harmonics 1,3,5..; clarinet/hollow FM)
//   3 (011, yg ) : FM3:1 - 3:1 Mod:Car ratio (glassy harmonics 1,2,4,5..; DX7 electric piano)
//   5 (101, rg ) : FM3:2 - 3:2 Mod:Car ratio (1.5x mod -> sub-octave + fifth growl)
//   6 (110, ry ) : BELL  - sqrt(2):1 Chowning inharmonic ratio (tubular bell / chime)
//   7 (111, ryg) : FBK   - Single-operator DX7 self-feedback PM (sine -> saw -> feedback roar)
//
// Inputs (10-bit ADC0 against internal VREF = +4.34 V):
//   A     (PA7):       1.00 V/oct base carrier frequency CV (55.0 Hz @ 0 V, 440 Hz @ +3.00 V)
//   K + B (PA5 + PA4): Modulation Index I (0 .. 6.21 rad in 2-op modes; 0 .. 3.11 rad in FBK)
//   C     (PA1):       Sub-octave gate input: if C > 2.50 V, halve carrier & modulator frequency (-1.00 octave)
//
// Outputs:
//   F (PA6 / DAC0.OUT): 8-bit through-zero FM analog audio output (0 .. +4.34 V)
//   L (PB4 + White LED): 50:50 fundamental carrier square wave (0 .. +5.0 V)

#include "../firmware/jerboa_third.h"
#include "generated_fm_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

enum {
  FM_MODE_1_1  = 1U, // 001: g
  FM_MODE_2_1  = 2U, // 010: y
  FM_MODE_3_1  = 3U, // 011: yg
  FM_MODE_3_2  = 5U, // 101: rg
  FM_MODE_BELL = 6U, // 110: ry
  FM_MODE_FBK  = 7U, // 111: ryg
};

#define FM_VALID_MASK \
  ((uint8_t)((1U << FM_MODE_1_1) | (1U << FM_MODE_2_1) | \
             (1U << FM_MODE_3_1) | (1U << FM_MODE_3_2) | \
             (1U << FM_MODE_BELL) | (1U << FM_MODE_FBK)))

static const uint8_t FM_MODE_ORDER[6] = {
    FM_MODE_1_1,
    FM_MODE_2_1,
    FM_MODE_3_1,
    FM_MODE_3_2,
    FM_MODE_BELL,
    FM_MODE_FBK,
};

__attribute__((noinline)) static uint32_t add_u32(uint32_t a, uint32_t b) {
  return a + b;
}

static inline uint32_t lookup_carrier_step(uint16_t sum10) {
  if (sum10 > 3071U) {
    sum10 = 3071U;
  }
  uint16_t idx = sum10 >> 2;
  uint8_t frac = (uint8_t)(sum10 & 3U);

  uint32_t d0 = FM_STEP_TABLE[idx];
  uint32_t d1 = FM_STEP_TABLE[idx + 1U];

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
  bool c_halve = (adc_c > THIRD_C_SUBOCT_MID10);

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  uint8_t mode = third_init_mode(THIRD_MOD_FM, FM_MODE_1_1, FM_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint32_t phase_c = 0U;
  uint32_t phase_m = 0U;
  int8_t fb1 = 0;
  int8_t fb2 = 0;

  uint8_t next_dac = 128U;
  bool next_sq = true;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_sq);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, FM_VALID_MASK);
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
        c_halve = third_update_c_suboct10(sample, c_halve);
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

    if (third_poll_push_mode(
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, FM_MODE_ORDER, 6U)) {
      changed = true;
    }

    if (changed) {
      phase_m = phase_c;
      fb1 = 0;
      fb2 = 0;
    }

    // Base carrier frequency CV = A (1.00 V/oct, 55.0 Hz @ 0.00 V; halved to 27.5 Hz if C > 2.50 V).
    uint32_t step_c = lookup_carrier_step(adc_a);
    if (c_halve) {
      step_c >>= 1;
    }
    phase_c += step_c;
    next_sq = ((phase_c & 0x80000000UL) == 0U);

    // Modulation index CV = K + B (clamped 0..1023 -> 0..255 curved depth).
    uint16_t kb10 = adc_k + adc_b;
    if (kb10 > 1023U) {
      kb10 = 1023U;
    }
    uint8_t depth = FM_DEPTH_CURVE[kb10 >> 2];

    if (mode == FM_MODE_FBK) {
      // Single-operator DX7 self-feedback PM with 2-sample anti-hunting average.
      uint16_t c_hi = (uint16_t)(step_c >> 16);
      if (c_hi >= 16384U) {
        depth = 0U;
      } else if (c_hi >= 8192U) {
        depth >>= 1;
      }
      int8_t mod_s = (int8_t)(((int16_t)fb1 + (int16_t)fb2) >> 1);
      int16_t prod = (int16_t)mod_s * (int16_t)depth; // beta in 0 .. 3.11 rad
      uint16_t out_p16 = (uint16_t)((uint16_t)(phase_c >> 16) + (uint16_t)prod);
      uint16_t idx10 = out_p16 >> 6;
      fb2 = fb1;
      fb1 = FM_MOD_SIN1024[idx10];
      next_dac = FM_DAC_SIN1024[idx10];
    } else {
      uint32_t step_m;
      switch (mode) {
      case FM_MODE_2_1:
        if (step_c >= 0x38000000UL) {
          depth = 0U;
          step_m = 0U;
        } else {
          step_m = step_c << 1;
        }
        break;
      case FM_MODE_3_1:
        if (step_c >= 0x25555555UL) {
          depth = 0U;
          step_m = 0U;
        } else {
          step_m = add_u32(step_c << 1, step_c);
        }
        break;
      case FM_MODE_3_2:
        step_m = add_u32(step_c, step_c >> 1);
        break;
      case FM_MODE_BELL: {
        // sqrt(2) = 1.41421509 (1.08 ppm accuracy) via shift-and-add:
        uint32_t acc = add_u32(step_c, step_c >> 2);
        acc = add_u32(acc, step_c >> 3);
        acc = add_u32(acc, step_c >> 5);
        acc = add_u32(acc, step_c >> 7);
        acc = add_u32(acc, step_c >> 13);
        acc = add_u32(acc, step_c >> 15);
        step_m = acc;
        break;
      }
      default: // FM_MODE_1_1
        step_m = step_c;
        break;
      }

      uint16_t m_hi = (uint16_t)(step_m >> 16);
      if (m_hi >= 24576U) {
        depth >>= 2;
      } else if (m_hi >= 12288U) {
        depth >>= 1;
      }

      phase_m += step_m;
      int8_t mod_s = FM_MOD_SIN1024[(uint16_t)(phase_m >> 22)];
      int16_t prod = (int16_t)mod_s * (int16_t)depth;
      uint16_t pm16 = (uint16_t)prod << 1; // I in 0 .. 6.21 rad (~2*pi)
      uint16_t out_p16 = (uint16_t)((uint16_t)(phase_c >> 16) + pm16);
      next_dac = FM_DAC_SIN1024[out_p16 >> 6];
    }
  }
}
