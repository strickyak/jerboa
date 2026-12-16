// triangle.c - Third-Generation 7-Range Triangle VCO / LFO Module
// (`third/triangle.hex`) for jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32.0 kHz).
//
// Contains 7 identical 1.00 V/oct Triangle VCOs/LFOs spaced 2 octaves apart:
//   f_0(mode) = 880 / 2^(2 * (mode - 1)) Hz   for mode in 1..7:
//
//   1 (001, g  ) : 880Hz   - 880.00000000 Hz (A5;  440.00000000 Hz if C > 2.5V, default)
//   2 (010, y  ) : 220Hz   - 220.00000000 Hz (A3;  110.00000000 Hz if C > 2.5V)
//   3 (011, yg ) : 55Hz    -  55.00000000 Hz (A1;   27.50000000 Hz if C > 2.5V)
//   4 (100, r  ) : 13.75Hz -  13.75000000 Hz (       6.87500000 Hz if C > 2.5V)
//   5 (101, rg ) : 3.44Hz  -   3.43750000 Hz (       1.71875000 Hz if C > 2.5V)
//   6 (110, ry ) : 0.86Hz  -   0.85937500 Hz (       0.42968750 Hz if C > 2.5V)
//   7 (111, ryg) : 0.21Hz  -   0.21484375 Hz (       0.10742188 Hz if C > 2.5V)
//
// Inputs (10-bit ADC0 against internal VREF = +4.34 V):
//   K (PA5 / AIN5): 1.00 V/oct pitch / rate knob + patch CV (summed with A + B)
//   A (PA7 / AIN7): 1.00 V/oct pitch / rate CV input
//   B (PA4 / AIN4): 1.00 V/oct pitch / rate CV input
//   C (PA1 / AIN1): Special sub-octave gate input: if C > 2.50 V, halve the
//                   triangle wave frequency (-1.00 octave, exact /2 division)
//
// Outputs:
//   F (PA6 / DAC0.OUT): 8-bit analog Triangle wave (0 .. +4.34 V)
//   L (PB4 + White LED): 50:50 square/clock wave at the same frequency (0 .. +5.0 V)

#include "../firmware/jerboa_third.h"
#include "generated_triangle_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

// 2.50 V threshold on 10-bit ADC0 against VREF = +4.34 V:
//   (2.50 / 4.34) * 1023 = 589.29 counts.
// +/-3 counts (+/-13 mV) Schmitt hysteresis prevents chatter on slow C inputs.
#define C_THRESH_MID_10BIT 589U
#define C_THRESH_HI_10BIT  592U // >= 2.511 V -> halve frequency (-1 octave)
#define C_THRESH_LO_10BIT  586U // <= 2.486 V -> normal frequency

enum {
  TRI_MODE_880   = 1U, // 001: g   -> 880 Hz
  TRI_MODE_220   = 2U, // 010: y   -> 220 Hz
  TRI_MODE_55    = 3U, // 011: yg  -> 55 Hz
  TRI_MODE_13_75 = 4U, // 100: r   -> 13.75 Hz
  TRI_MODE_3_44  = 5U, // 101: rg  -> 3.4375 Hz
  TRI_MODE_0_86  = 6U, // 110: ry  -> 0.859375 Hz
  TRI_MODE_0_21  = 7U, // 111: ryg -> 0.21484375 Hz
};

#define TRI_VALID_MASK ((uint8_t)0xFEU) // All 7 octal modes 1..7 enabled

static const uint8_t TRI_MODE_ORDER[7] = {
    TRI_MODE_880,
    TRI_MODE_220,
    TRI_MODE_55,
    TRI_MODE_13_75,
    TRI_MODE_3_44,
    TRI_MODE_0_86,
    TRI_MODE_0_21,
};

static inline uint32_t lookup_triangle_step(uint8_t mode, bool c_halve, uint16_t sum10) {
  if (sum10 > 3071U) {
    sum10 = 3071U;
  }
  uint16_t idx = sum10 >> 2;
  uint8_t frac = (uint8_t)(sum10 & 3U);

  uint32_t d0 = TRI_STEP_D8_TABLE[idx];
  uint32_t d1 = TRI_STEP_D8_TABLE[idx + 1U];

  uint32_t diff = d1 - d0;
  uint32_t raw = d0;
  if (frac & 2U) {
    raw += (diff >> 1);
  }
  if (frac & 1U) {
    raw += (diff >> 2);
  }

  // Total octave division below 880 Hz:
  //   div_oct = 2 * (mode - 1) + (c_halve ? 1 : 0) in 0..13.
  // TRI_STEP_D8_TABLE is anchored at div_oct = 8 (3.4375 Hz).
  uint8_t div_oct = (uint8_t)(((uint8_t)(mode - 1U) << 1) + (c_halve ? 1U : 0U));

  if (div_oct < 8U) {
    uint8_t lshift = (uint8_t)(8U - div_oct);
    uint32_t limit = TRI_MAX_STEP_10KHZ;
    for (uint8_t s = 0U; s < lshift; s++) {
      limit >>= 1;
    }
    if (raw >= limit) {
      return TRI_MAX_STEP_10KHZ;
    }
    for (uint8_t s = 0U; s < lshift; s++) {
      raw <<= 1;
    }
    return raw;
  }

  uint8_t rshift = (uint8_t)(div_oct - 8U);
  if (rshift > 0U) {
    for (uint8_t s = 1U; s < rshift; s++) {
      raw >>= 1;
    }
    raw = (raw + 1U) >> 1;
  }
  if (raw > TRI_MAX_STEP_10KHZ) {
    return TRI_MAX_STEP_10KHZ;
  }
  return (raw == 0U) ? 1U : raw;
}

static inline uint8_t synth_triangle(uint32_t phase) {
  uint16_t top = (uint16_t)(phase >> 16);
  if (top & 0x8000U) {
    return (uint8_t)((uint16_t)(~top) >> 7);
  }
  return (uint8_t)(top >> 7);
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
  bool c_halve = (adc_c > C_THRESH_MID_10BIT);

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  uint8_t mode = third_init_mode(THIRD_MOD_TRIANGLE, TRI_MODE_880, TRI_VALID_MASK);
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

    // Instant UPDI mode switch check via g_updi_mailbox.req_mode @ 0x3800.
    (void)third_poll_updi_mode(&mode, &rgb_on_mask, TRI_VALID_MASK);

    // Steady continuous 10% PWM octal R/Y/G LED display.
    third_tick_rgb_pwm10(&rgb_pwm_phase, rgb_on_mask);

    // Non-blocking 10-bit ADC round-robin: K -> A -> B -> C -> K (8.0 kHz per pin).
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
        if (c_halve) {
          if (sample <= C_THRESH_LO_10BIT) {
            c_halve = false;
          }
        } else {
          if (sample >= C_THRESH_HI_10BIT) {
            c_halve = true;
          }
        }
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

    // Debounced PUSH button cycles 880 -> 220 -> 55 -> 13.75 -> 3.44 -> 0.86 -> 0.21 Hz.
    (void)third_poll_push_mode(
        &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, TRI_MODE_ORDER, 7U);

    uint16_t sum10 = adc_k + adc_a + adc_b;
    phase += lookup_triangle_step(mode, c_halve, sum10);

    next_sq = ((phase & 0x80000000UL) == 0U);
    next_dac = synth_triangle(phase);
  }
}
