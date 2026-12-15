// vfo1.c - Four-mode LFO/VFO Sine & Triangle + Variable-Duty Pulse synth module
// for jerboa-1616-four (ATtiny1616-MNR @ 20 MHz, 32.0 kHz sample rate).
//
// Modes (cycled on debounced PUSH button press on PC0; R/Y/G LEDs PWM'd at 1/5 duty):
//   0: LFO Sine     -> Red + Yellow LEDs (20% duty @ 6.4 kHz)
//   1: LFO Triangle -> Red LED           (20% duty @ 6.4 kHz)
//   2: VFO Sine     -> Yellow + Green    (20% duty @ 6.4 kHz)
//   3: VFO Triangle -> Green LED         (20% duty @ 6.4 kHz)
//
// Inputs (10-bit ADC0 against internal VREF = +4.34 V):
//   K (PA5 / AIN5): Channel potentiometer + K patch input (pitch, 1.00 V/oct)
//   A (PA7 / AIN7): Patch input A (pitch, 1.00 V/oct; 51k pulldown to 0V)
//   B (PA4 / AIN4): Patch input B (pitch, 1.00 V/oct; 51k pulldown to 0V)
//   C (PA1 / AIN1): Pulse duty-cycle CV for L (0V -> 50:50, +4.34V -> 1:99; 51k pulldown to 0V)
//
// Outputs:
//   F (PA6 / DAC0.OUT -> MCP6002 buffer): 8-bit analog Sine or Triangle (0 .. +4.34 V)
//   L (PB4 -> 330R + White LED L):        Pulse/square wave (0 .. +5.0 V) at the same
//                                         frequency, with duty cycle controlled by C (50%..1%).

#include "../firmware/jerboa1616.h"
#include "generated_vfo1_tables.h"

// TCB0 period for 32,000 Hz sample rate at 20.000 MHz: 20,000,000 / 32,000 = 625 clocks.
#define TCB0_PERIOD_32KHZ (625U - 1U)

// 20 ms pushbutton debounce window at 32,000 Hz = 640 consecutive samples.
#define DEBOUNCE_SAMPLES 640U

// Activate R, Y, G status LEDs only 1/5 of the time (6.4 kHz flicker-free 20% PWM).
#define RGB_PWM_PERIOD 5U

enum {
  MODE_LFO_SINE = 0, // Red + Yellow
  MODE_LFO_TRI  = 1, // Red
  MODE_VFO_SINE = 2, // Yellow + Green
  MODE_VFO_TRI  = 3, // Green
};

#ifndef FIXED_MODE
// Returns the active-low PORTC bit pattern (bits 1..3) for when the R/Y/G LEDs are ON.
static uint8_t mode_rgb_on_mask(uint8_t mode) {
  switch (mode & 3U) {
  case MODE_LFO_SINE: // Red + Yellow ON (0), Green OFF (1)
    return PIN_LG_bm;
  case MODE_LFO_TRI:  // Red ON (0), Yellow + Green OFF (1)
    return PIN_LY_bm | PIN_LG_bm;
  case MODE_VFO_SINE: // Yellow + Green ON (0), Red OFF (1)
    return PIN_LR_bm;
  default:            // Green ON (0), Red + Yellow OFF (1)
    return PIN_LR_bm | PIN_LY_bm;
  }
}
#endif

static inline uint32_t lookup_phase_step(uint8_t mode, uint16_t sum10) {
  if (sum10 > 3071U) {
    sum10 = 3071U;
  }
  uint16_t idx = sum10 >> 2; // 0..767
  uint8_t frac = (uint8_t)(sum10 & 3U);

  const uint32_t *table = (mode < 2U) ? LFO_STEP_TABLE : VFO_STEP_TABLE;
  uint32_t d0 = table[idx];
  uint32_t d1 = table[idx + 1U];

  // Shift-add 2-bit linear interpolation (avoids 32-bit multiply libgcc call).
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

// Maps 10-bit C input (0..1023 across 0..4.34V) to a 16-bit high-time phase
// threshold:
//   adc_c == 0    -> 32768 / 65536 = 50.00% duty cycle (50-50)
//   adc_c == 1023 ->   658 / 65536 =  1.00% duty cycle (1-99)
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
  uint8_t q = (uint8_t)(phase >> 30);          // quadrant 0..3
  uint8_t x = (uint8_t)((phase >> 22) & 0xFF); // index 0..255 within quadrant
  uint8_t idx = (q & 1U) ? (uint8_t)(255U - x) : x;
  uint8_t half_amp = SIN_TABLE[idx] >> 1;      // 0..127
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
  // 1. Run CPU & peripherals at full 20 MHz.
  jerboa_init_clock_20mhz();

  // 2. Configure status LEDs (PC1..PC3 outputs), PUSH button (PC0 pull-up), and L (PB4 output).
  VPORTC_OUT = PINS_RGB_gm; // all active-low RGB LEDs initially OFF
  VPORTC_DIR = PINS_RGB_gm;
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;

  VPORTB_OUT &= (uint8_t)~PIN_L_bm;
  VPORTB_DIR |= PIN_L_bm;

  // 3. Disable digital input buffers on analog pins PA1(C), PA4(B), PA5(K), PA6(F), PA7(A).
  PORTA_PIN1CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN5CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN6CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN7CTRL = PORT_ISC_INPUT_DISABLE_gc;

  // 4. Enable internal +4.34 V voltage reference for both ADC0 and DAC0.
  VREF_CTRLA = VREF_ADC0REFSEL_4V34_gc | VREF_DAC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_ADC0REFEN_bm | VREF_DAC0REFEN_bm;
  jerboa_delay_cycles_approx(400); // ~80 us settle (> 25 us datasheet startup spec)

  // 5. Enable 8-bit DAC0 output on PA6 (F), starting at mid-scale (2.17 V).
  DAC0_DATA = 128U;
  DAC0_CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;

  // 6. Enable 10-bit ADC0 using internal 4.34 V reference and 1.25 MHz ADC clock (20 MHz / 16).
  ADC0_CTRLB = 0x00;
  ADC0_CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV16_gc;
  ADC0_SAMPCTRL = 2U;
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_10BIT_gc;

  // Discard dummy first conversion after VREF/ADC enable, then seed K, A, B, C.
  (void)jerboa_adc_blocking_read10(JERBOA_AIN_K);
  uint16_t adc_k = jerboa_adc_blocking_read10(JERBOA_AIN_K);
  uint16_t adc_a = jerboa_adc_blocking_read10(JERBOA_AIN_A);
  uint16_t adc_b = jerboa_adc_blocking_read10(JERBOA_AIN_B);
  uint16_t adc_c = jerboa_adc_blocking_read10(JERBOA_AIN_C);
  uint16_t pulse_thresh = compute_pulse_threshold(adc_c);

  // Start first non-blocking round-robin conversion on K (0=K, 1=A, 2=B, 3=C).
  uint8_t adc_slot = 0;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  // 7. Initialize mode, RGB LED PWM state, and pushbutton debouncer.
#ifdef FIXED_MODE
  const uint8_t mode = (uint8_t)(FIXED_MODE);
  uint8_t rgb_pwm_phase = 0;
#else
  uint8_t mode = MODE_LFO_SINE;
  uint8_t rgb_on_mask = mode_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0;
#endif

  // 8. Configure TCB0 for 32.000 kHz periodic ticks (write CCMPL before CCMPH).
  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint32_t phase = 0;
  uint8_t next_dac = 128U;
  bool next_sq = true;

  for (;;) {
    // Wait for exact 32.000 kHz timer tick.
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0) {
    }

    // Output precomputed DAC sample on F and pulse wave on L immediately
    // at the start of the tick for minimal timing jitter.
    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_sq);
    TCB0_INTFLAGS = TCB_CAPT_bm;

#ifdef FIXED_MODE
    jerboa_tick_single_green_led(&rgb_pwm_phase);
#else
    // Drive R, Y, G LEDs at 1/5 duty cycle (active 1 tick out of every 5 @ 6.4 kHz).
    if (rgb_pwm_phase == 0U) {
      VPORTC_OUT = (VPORTC_OUT & (uint8_t)~PINS_RGB_gm) | rgb_on_mask;
    } else if (rgb_pwm_phase == 1U) {
      VPORTC_OUT |= PINS_RGB_gm; // active-low LEDs OFF for ticks 1..4
    }
    rgb_pwm_phase++;
    if (rgb_pwm_phase >= RGB_PWM_PERIOD) {
      rgb_pwm_phase = 0;
    }
#endif

    // Collect non-blocking ADC conversion and rotate K -> A -> B -> C -> K.
    if (ADC0_INTFLAGS & ADC_RESRDY_bm) {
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
        pulse_thresh = compute_pulse_threshold(sample);
        adc_slot = 0U;
        ADC0_MUXPOS = JERBOA_AIN_K;
      }
      ADC0_COMMAND = ADC_STCONV_bm;
    }

#ifndef FIXED_MODE
    // Debounce active-low PUSH button (20 ms = 640 samples) and advance mode on press.
    bool raw_pressed = jerboa_push_pressed();
    if (raw_pressed == btn_stable) {
      debounce_cnt = 0;
    } else {
      debounce_cnt++;
      if (debounce_cnt >= DEBOUNCE_SAMPLES) {
        debounce_cnt = 0;
        btn_stable = raw_pressed;
        if (btn_stable) {
          mode = (mode + 1U) & 3U;
          rgb_on_mask = mode_rgb_on_mask(mode);
        }
      }
    }
#endif

    // Advance 32-bit phase accumulator from sum of K + A + B.
    uint16_t sum10 = adc_k + adc_a + adc_b;
    phase += lookup_phase_step(mode, sum10);

    // Variable-duty pulse wave on L controlled by C:
    //   C = 0V (0)      -> top16 < 32768 (50:50 duty cycle)
    //   C = +4.34V (max)-> top16 <   658 ( 1:99 duty cycle)
    uint16_t top16 = (uint16_t)(phase >> 16);
    next_sq = (top16 < pulse_thresh);

    // Analog output waveform for F (Sine in modes 0 & 2, Triangle in modes 1 & 3).
    if ((mode & 1U) == 0U) {
      next_dac = synth_sine(phase);
    } else {
      next_dac = synth_triangle(phase);
    }
  }
}
