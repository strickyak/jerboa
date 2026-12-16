// vco.c - Third-Generation VCO / LFO Oscillator Module (`third/vco.hex`)
// for jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32.0 kHz sample rate).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g ) : TRI     - Audio-rate 1.00 V/oct Triangle VCO (default)
//   2 (010, y ) : SIN     - Audio-rate 1.00 V/oct Sine VCO
//   5 (101, rg) : LFO_TRI - Low-frequency 1.00 V/oct Triangle LFO
//   6 (110, ry) : LFO_SIN - Low-frequency 1.00 V/oct Sine LFO
//
// Inputs (10-bit ADC0 against internal VREF = +4.34 V):
//   K (PA5 / AIN5): Pitch / rate knob + patch CV (1.00 V/oct, summed with A+B)
//   A (PA7 / AIN7): 1.00 V/oct pitch / rate CV input
//   B (PA4 / AIN4): 1.00 V/oct pitch / rate / FM CV input
//   C (PA1 / AIN1): Pulse duty-cycle CV for L (0 V = 50:50, +4.34 V = 1:99)
//
// Outputs:
//   F (PA6 / DAC0.OUT): 8-bit analog Triangle or Sine (0 .. +4.34 V)
//   L (PB4 + White LED): Variable-duty pulse/clock wave (0 .. +5.0 V)

#include "../firmware/jerboa_third.h"
#include "../mod-vfo1/generated_vfo1_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

enum {
  VCO_MODE_TRI     = 1U, // 001: g
  VCO_MODE_SIN     = 2U, // 010: y
  VCO_MODE_LFO_TRI = 5U, // 101: rg
  VCO_MODE_LFO_SIN = 6U, // 110: ry
};

#define VCO_VALID_MASK \
  ((uint8_t)((1U << VCO_MODE_TRI) | (1U << VCO_MODE_SIN) | \
             (1U << VCO_MODE_LFO_TRI) | (1U << VCO_MODE_LFO_SIN)))

static const uint8_t VCO_MODE_ORDER[4] = {
    VCO_MODE_TRI,
    VCO_MODE_SIN,
    VCO_MODE_LFO_TRI,
    VCO_MODE_LFO_SIN,
};

static inline uint32_t lookup_phase_step(uint8_t mode, uint16_t sum10) {
  if (sum10 > 3071U) {
    sum10 = 3071U;
  }
  uint16_t idx = sum10 >> 2;
  uint8_t frac = (uint8_t)(sum10 & 3U);

  // Red bit (4) selects LFO table (modes 5=rg, 6=ry); otherwise audio VCO table (1=g, 2=y).
  const uint32_t *table = ((mode & 4U) != 0U) ? LFO_STEP_TABLE : VFO_STEP_TABLE;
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
  (void)adc_c;

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  uint8_t mode = third_init_mode(THIRD_MOD_VCO, VCO_MODE_TRI, VCO_VALID_MASK);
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
    (void)third_poll_updi_mode(&mode, &rgb_on_mask, VCO_VALID_MASK);

    // Steady continuous 10% PWM octal R/Y/G LED display.
    third_tick_rgb_pwm10(&rgb_pwm_phase, rgb_on_mask);

    // Non-blocking 10-bit ADC round-robin: K -> A -> B -> C -> K.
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

    // Debounced PUSH button cycles TRI (g) -> SIN (y) -> LFO_TRI (rg) -> LFO_SIN (ry).
    (void)third_poll_push_mode(
        &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, VCO_MODE_ORDER, 4U);

    uint16_t sum10 = adc_k + adc_a + adc_b;
    phase += lookup_phase_step(mode, sum10);

    uint16_t top16 = (uint16_t)(phase >> 16);
    next_sq = (top16 < pulse_thresh);

    // Green bit (1) selects Triangle (modes 1=g, 5=rg); Yellow bit (2) selects Sine (2=y, 6=ry).
    if ((mode & 1U) != 0U) {
      next_dac = synth_triangle(phase);
    } else {
      next_dac = synth_sine(phase);
    }
  }
}
