// harmonics.c - Third-Generation Additive Sine Multi-VCO (`third/harmonics.hex`)
// for jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32.0 kHz sample rate).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g) : ODD  - Composes 1, 3, 5, 7th sine harmonics (1 loudest, 7 softest; default)
//   2 (010, y) : EVEN - Composes 1, 2, 4, 6, 8th sine harmonics (1 loudest, 8 softest)
//   4 (100, r) : ALL  - Composes 1, 2, 3, 4, 5, 6, 7, 8th sine harmonics (1 loudest, 8 softest)
//
// Inputs (10-bit ADC0 against internal VREF = +4.34 V):
//   K (PA5 / AIN5): Fundamental pitch knob + patch CV (1.00 V/oct, summed with A+B)
//   A (PA7 / AIN7): 1.00 V/oct pitch CV input
//   B (PA4 / AIN4): 1.00 V/oct pitch / FM CV input
//   C (PA1 / AIN1): Pulse duty-cycle CV for L (0 V = 50:50, +4.34 V = 1:99)
//
// Outputs:
//   F (PA6 / DAC0.OUT): 8-bit composite harmonic analog audio (0 .. +4.34 V,
//                       automatically Nyquist band-limited above 2.0 kHz)
//   L (PB4 + White LED): Fundamental-frequency variable-duty pulse wave (0 .. +5.0 V)

#include "../firmware/jerboa_third.h"
#include "generated_harmonics_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

enum {
  HARM_MODE_ODD  = 1U, // 001: g
  HARM_MODE_EVEN = 2U, // 010: y
  HARM_MODE_ALL  = 4U, // 100: r
};

#define HARM_VALID_MASK \
  ((uint8_t)((1U << HARM_MODE_ODD) | (1U << HARM_MODE_EVEN) | (1U << HARM_MODE_ALL)))

static const uint8_t HARM_MODE_ORDER[3] = {
    HARM_MODE_ODD,
    HARM_MODE_EVEN,
    HARM_MODE_ALL,
};

static inline uint32_t lookup_phase_step(uint16_t sum10) {
  if (sum10 > 3071U) {
    sum10 = 3071U;
  }
  uint16_t idx = sum10 >> 2;
  uint8_t frac = (uint8_t)(sum10 & 3U);

  uint32_t d0 = HARM_STEP_TABLE[idx];
  uint32_t d1 = HARM_STEP_TABLE[idx + 1U];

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

static inline uint16_t compute_pulse_threshold(uint16_t adc_c) {
  if (adc_c > 1023U) {
    adc_c = 1023U;
  }
  uint16_t sub = (uint16_t)((adc_c << 5) - adc_c) +
                 (adc_c >> 2) +
                 (adc_c >> 3) +
                 (adc_c >> 6);
  return (uint16_t)(32768U - sub);
}

static inline const uint8_t *select_wave_table(uint8_t mode, uint16_t step_hi16) {
  // Band 0: f1 < 2,000 Hz (8 * f1 < 16 kHz Nyquist -> full harmonics up to 8th).
  if (step_hi16 < 4096U) {
    if (mode == HARM_MODE_ODD) {
      return WAVE_ODD_B0;
    }
    if (mode == HARM_MODE_EVEN) {
      return WAVE_EVEN_B0;
    }
    return WAVE_ALL_B0;
  }
  // Band 1: 2,000 Hz <= f1 < 3,200 Hz (5 * f1 < 16 kHz -> harmonics <= 5th).
  if (step_hi16 < 6553U) {
    if (mode == HARM_MODE_ODD) {
      return WAVE_ODD_B1;
    }
    if (mode == HARM_MODE_EVEN) {
      return WAVE_EVEN_B1;
    }
    return WAVE_ALL_B1;
  }
  // Band 2: 3,200 Hz <= f1 < 5,333 Hz (3 * f1 < 16 kHz -> harmonics <= 3rd).
  if (step_hi16 < 10922U) {
    if (mode == HARM_MODE_ODD) {
      return WAVE_ODD_B2;
    }
    if (mode == HARM_MODE_EVEN) {
      return WAVE_EVEN_B2;
    }
    return WAVE_ALL_B2;
  }
  // Band 3: f1 >= 5,333 Hz (fundamental sine only below 16 kHz Nyquist).
  return WAVE_PURE_B3;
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
  uint16_t pulse_thresh = compute_pulse_threshold(adc_c);

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  uint8_t mode = third_init_mode(THIRD_MOD_HARMONICS, HARM_MODE_ODD, HARM_VALID_MASK);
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

  uint32_t phase = 0U;
  uint8_t next_dac = 128U;
  bool next_sq = true;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_sq);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    (void)third_poll_updi_mode(&mode, &rgb_on_mask, HARM_VALID_MASK);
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
        pulse_thresh = compute_pulse_threshold(sample);
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

    (void)third_poll_push_mode(
        &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, HARM_MODE_ORDER, 3U);

    uint16_t sum10 = adc_k + adc_a + adc_b;
    uint32_t step = lookup_phase_step(sum10);
    phase += step;

    uint16_t top16 = (uint16_t)(phase >> 16);
    next_sq = (top16 < pulse_thresh);

    const uint8_t *wave = select_wave_table(mode, (uint16_t)(step >> 16));
    next_dac = wave[(uint16_t)(phase >> 22)];
  }
}
