// mod3.c - Seven-mode 1.00 V/octave Pitch Quantizer & Arpeggiator (modes 1..7)
// for jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32.0 kHz sample rate, +4.34 V VREF).
//
// Inputs:
//   - A (+ B) : Input 1.00 V/octave tone control voltage (0.00 V .. +4.34 V = 53 semitones)
//   - K (+ C) : Tonic key (0..11 semitones) in Modes 2..5; Arpeggio rate (1..24 notes/s) in Modes 6..7
//   - PUSH    : Debounced pushbutton steps Modes 1 -> 2 -> 3 -> 4 -> 5 -> 6 -> 7 -> 1
//
// Outputs:
//   - F (PA6) : Quantized / arpeggiated 1.00 V/octave tone CV via 8-bit DAC0 (+4.34 V ref)
//   - L (PB4) : 15 ms note-change trigger pulse in Modes 1..5; 75% envelope gate in Modes 6..7
//   - R, Y, G : Flashes 3-bit binary mode number 001..111 at 2.0 Hz (100 ms ON / 400 ms OFF,
//               dimmed to 10% PWM brightness while ON)
//
// Modes:
//   1 (001, ..G): Chromatic scale          {0,1,2,3,4,5,6,7,8,9,10,11}
//   2 (010, .Y.): Major scale              {0,2,4,5,7,9,11}        (K = tonic)
//   3 (011, .YG): Major Pentatonic         {0,2,4,7,9}             (K = tonic)
//   4 (100, R..): Minor Pentatonic         {0,3,5,7,10}            (K = tonic)
//   5 (101, R.G): Minor 1,2,3,5,6th notes  {0,2,3,7,8}             (K = tonic)
//   6 (110, RY.): Major Arpeggio           root + {0, 4, 7, 12}    (K = arpeggio rate)
//   7 (111, RYG): Minor Arpeggio           root + {0, 3, 7, 12}    (K = arpeggio rate)

#include "../firmware/jerboa1616.h"
#include "generated_mod3_tables.h"

// 32,000 Hz sample rate at 20.000 MHz: 20,000,000 / 32,000 = 625 clocks.
#define TCB0_PERIOD_32KHZ    (625U - 1U)

// 20 ms pushbutton debounce window at 32,000 Hz = 640 ticks.
#define DEBOUNCE_SAMPLES     640U

// 2.0 Hz binary RYG mode blink (100 ms ON / 400 ms OFF, 10% PWM duty while ON).
#define BLINK_PERIOD_SAMPLES 16000U
#define BLINK_ON_SAMPLES     3200U
#define RGB_PWM_PERIOD       10U

// 15 ms note-change trigger pulse on L (with 2 ms re-trigger low gap if rapid).
#define TRIG_PULSE_SAMPLES   480U
#define TRIG_GAP_SAMPLES     64U

enum {
  MODE_CHROMATIC = 1, // 001 (Green)
  MODE_MAJOR     = 2, // 010 (Yellow)
  MODE_MAJ_PENTA = 3, // 011 (Yellow + Green)
  MODE_MIN_PENTA = 4, // 100 (Red)
  MODE_MIN_12356 = 5, // 101 (Red + Green)
  MODE_MAJ_ARP   = 6, // 110 (Red + Yellow)
  MODE_MIN_ARP   = 7, // 111 (Red + Yellow + Green)
};

// 12-bit scale degree bitmasks (bit d = 1 if interval d semitones above tonic is in scale).
#define MASK12_CHROMATIC 0x0FFFU // {0,1,2,3,4,5,6,7,8,9,10,11}
#define MASK12_MAJOR     0x0AB5U // {0,2,4,5,7,9,11}
#define MASK12_MAJ_PENTA 0x0295U // {0,2,4,7,9}
#define MASK12_MIN_PENTA 0x04A9U // {0,3,5,7,10}
#define MASK12_MIN_12356 0x018DU // {0,2,3,7,8} (1st, 2nd, b3rd, 5th, b6th of natural minor)

#if !defined(FIXED_MODE) || (FIXED_MODE == 6)
static const uint8_t ARP_MAJ_OFFSETS[4] = {0U, 4U, 7U, 12U};
#endif
#if !defined(FIXED_MODE) || (FIXED_MODE == 7)
static const uint8_t ARP_MIN_OFFSETS[4] = {0U, 3U, 7U, 12U};
#endif

// Precomputed allowed-semitone table (1 = in active scale+tonic, 0 = excluded)
// across all 53 chromatic notes (0..52), rebuilt whenever mode or tonic changes.
static uint8_t g_allowed[MOD3_NUM_SEMITONES];

#ifndef FIXED_MODE
static uint8_t mode_rgb_on_mask(uint8_t mode) {
  uint8_t mask = PINS_RGB_gm;
  if ((mode & 4U) != 0U) {
    mask &= (uint8_t)~PIN_LR_bm;
  }
  if ((mode & 2U) != 0U) {
    mask &= (uint8_t)~PIN_LY_bm;
  }
  if ((mode & 1U) != 0U) {
    mask &= (uint8_t)~PIN_LG_bm;
  }
  return mask;
}
#endif

static uint16_t scale_mask12_for_mode(uint8_t mode) {
  if (mode == MODE_MAJOR) {
    return MASK12_MAJOR;
  }
  if (mode == MODE_MAJ_PENTA) {
    return MASK12_MAJ_PENTA;
  }
  if (mode == MODE_MIN_PENTA) {
    return MASK12_MIN_PENTA;
  }
  if (mode == MODE_MIN_12356) {
    return MASK12_MIN_12356;
  }
  return MASK12_CHROMATIC; // Mode 1, plus chromatic root snapping for Modes 6 & 7
}

static void rebuild_allowed_notes(uint8_t mode, uint8_t tonic) {
  uint16_t mask12 = scale_mask12_for_mode(mode);
  uint8_t deg = (tonic == 0U || tonic >= 12U) ? 0U : (uint8_t)(12U - tonic);
  for (uint8_t s = 0; s < MOD3_NUM_SEMITONES; s++) {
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

#if !defined(FIXED_MODE) || (FIXED_MODE >= 2 && FIXED_MODE <= 5)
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
#endif

// Fast O(1) nearest-note quantizer in continuous 10-bit ADC voltage space,
// applying +-2 ADC counts (~10 cents) of hysteresis around midpoint boundaries.
static uint8_t quantize_cv10(uint16_t cv10, uint8_t prev_semi, bool is_chromatic) {
  uint8_t c = CHROMATIC_NEAREST_ADC10[cv10];
  uint8_t best_s = c;
  uint16_t best_d;

  if (is_chromatic) {
    best_d = abs_diff16(cv10, SEMI_CENTER_ADC10[c]);
  } else {
    // Bracket cv10 with the closest allowed scale tone <= c and >= c (at most 1..3 steps).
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
  // 1. Full 20.000 MHz system clock.
  jerboa_init_clock_20mhz();

  // 2. Status LEDs (PC1..PC3 active-low), PUSH button (PC0 pull-up), L (PB4).
  VPORTC_OUT = PINS_RGB_gm;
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

  // 4. Enable internal +4.34 V reference for both ADC0 and DAC0.
  VREF_CTRLA = VREF_ADC0REFSEL_4V34_gc | VREF_DAC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_ADC0REFEN_bm | VREF_DAC0REFEN_bm;
  jerboa_delay_cycles_approx(400U);

  // 5. Enable 8-bit DAC0 output on PA6 (F).
  DAC0_DATA = 0U;
  DAC0_CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;

  // 6. Enable 10-bit ADC0 at 1.25 MHz ADC clock (20 MHz / 16).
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

  // 7. Initialize mode, scale mask, and UI / trigger / arpeggio state.
#ifdef FIXED_MODE
  const uint8_t mode = (uint8_t)(FIXED_MODE);
  uint8_t rgb_pwm = 0U;
#if FIXED_MODE >= 6
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;
#endif
#else
  uint8_t mode = MODE_CHROMATIC;
  uint8_t rgb_on_mask = mode_rgb_on_mask(mode);
  uint16_t blink_tick = 0U;
  uint8_t rgb_pwm = 0U;

  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE >= 2 && FIXED_MODE <= 5)
  uint16_t init_kc = adc_k + adc_c;
  if (init_kc > 1023U) {
    init_kc = 1023U;
  }
  uint8_t tonic = update_tonic_hyst(init_kc, 0xFFU);
#endif
#if defined(FIXED_MODE) && (FIXED_MODE >= 2 && FIXED_MODE <= 5)
  rebuild_allowed_notes(mode, tonic);
#else
  rebuild_allowed_notes(mode, 0U);
#endif

  uint16_t init_cv = adc_a + adc_b;
  if (init_cv > 1023U) {
    init_cv = 1023U;
  }
  uint8_t cur_semi = quantize_cv10(init_cv, 0U, (mode == MODE_CHROMATIC) || (mode >= MODE_MAJ_ARP));
  uint8_t prev_out_semi = cur_semi;

#if !defined(FIXED_MODE) || (FIXED_MODE <= 5)
  uint16_t trig_rem = 0U;
  uint8_t trig_gap = 0U;
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE >= 6)
  uint8_t arp_div = 0U;
  uint16_t arp_phase = 0U;
  uint8_t arp_step = 0U;
  bool arp_gate = true;
#endif

  // 8. Start 32.000 kHz periodic timer on TCB0.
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

    // 1. Immediate low-jitter output on F (DAC0) and L (Trigger / Gate).
    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

#ifdef FIXED_MODE
    jerboa_tick_single_green_led(&rgb_pwm);
#else
    // 2. Flash binary mode number 001..111 on RYG at 2.0 Hz (100 ms ON / 400 ms OFF,
    //    10% PWM duty @ 3.2 kHz while ON).
    if (blink_tick < BLINK_ON_SAMPLES) {
      if (rgb_pwm == 0U) {
        VPORTC_OUT = (VPORTC_OUT & (uint8_t)~PINS_RGB_gm) | rgb_on_mask;
      } else if (rgb_pwm == 1U) {
        VPORTC_OUT |= PINS_RGB_gm;
      }
      rgb_pwm++;
      if (rgb_pwm >= RGB_PWM_PERIOD) {
        rgb_pwm = 0U;
      }
    } else if (blink_tick == BLINK_ON_SAMPLES) {
      VPORTC_OUT |= PINS_RGB_gm;
      rgb_pwm = 0U;
    }
    blink_tick++;
    if (blink_tick >= BLINK_PERIOD_SAMPLES) {
      blink_tick = 0U;
    }
#endif

    // 3. Non-blocking 10-bit ADC round-robin: K -> A -> B -> C -> K (8 kHz / ch).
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

#ifndef FIXED_MODE
    // 4. Debounce PUSH button (20 ms = 640 ticks) to step modes 1 -> 2 -> ... -> 7 -> 1.
    bool raw_pressed = jerboa_push_pressed();
    if (raw_pressed == btn_stable) {
      debounce_cnt = 0U;
    } else {
      debounce_cnt++;
      if (debounce_cnt >= DEBOUNCE_SAMPLES) {
        debounce_cnt = 0U;
        btn_stable = raw_pressed;
        if (btn_stable) {
          mode++;
          if (mode > MODE_MIN_ARP) {
            mode = MODE_CHROMATIC;
          }
          rgb_on_mask = mode_rgb_on_mask(mode);
          blink_tick = 0U;
          rgb_pwm = 0U;

          uint8_t eff_tonic = (mode >= MODE_MAJOR && mode <= MODE_MIN_12356) ? tonic : 0U;
          rebuild_allowed_notes(mode, eff_tonic);

          if (mode >= MODE_MAJ_ARP) {
            arp_div = 0U;
            arp_phase = 0U;
            arp_step = 0U;
            arp_gate = true;
          } else {
            trig_rem = 0U;
            trig_gap = 0U;
          }
        }
      }
    }
#elif FIXED_MODE >= 6
    // In standalone arpeggiator modes, PUSH resets arpeggio to step 0.
    bool raw_pressed = jerboa_push_pressed();
    if (raw_pressed == btn_stable) {
      debounce_cnt = 0U;
    } else {
      debounce_cnt++;
      if (debounce_cnt >= DEBOUNCE_SAMPLES) {
        debounce_cnt = 0U;
        btn_stable = raw_pressed;
        if (btn_stable) {
          arp_div = 0U;
          arp_phase = 0U;
          arp_step = 0U;
          arp_gate = true;
        }
      }
    }
#endif

    // 5. Compute clamped input CV (A + B) and parameter CV (K + C) in 0..1023.
    uint16_t cv10 = adc_a + adc_b;
    if (cv10 > 1023U) {
      cv10 = 1023U;
    }
    uint16_t kc10 = adc_k + adc_c;
    if (kc10 > 1023U) {
      kc10 = 1023U;
    }
    (void)kc10;

    // 6. Execute quantizer (Modes 1..5) or arpeggiator (Modes 6..7).
#if !defined(FIXED_MODE) || (FIXED_MODE <= 5)
    if (mode <= MODE_MIN_12356) {
#if !defined(FIXED_MODE) || (FIXED_MODE >= 2)
      if (mode >= MODE_MAJOR) {
        uint8_t new_tonic = update_tonic_hyst(kc10, tonic);
        if (new_tonic != tonic) {
          tonic = new_tonic;
          rebuild_allowed_notes(mode, tonic);
        }
      }
#endif

      cur_semi = quantize_cv10(cv10, cur_semi, mode == MODE_CHROMATIC);
      next_dac = SEMI_DAC8[cur_semi];

      if (cur_semi != prev_out_semi) {
        prev_out_semi = cur_semi;
        if (trig_rem > 0U) {
          trig_gap = TRIG_GAP_SAMPLES; // Brief low gap so back-to-back notes re-trigger envelopes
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
#endif
#if !defined(FIXED_MODE)
    else
#endif
#if !defined(FIXED_MODE) || (FIXED_MODE >= 6)
    {
      // Modes 6 & 7: Major / Minor Arpeggiator (root quantized chromatically from A + B).
      cur_semi = quantize_cv10(cv10, cur_semi, true);

      arp_div++;
      if (arp_div >= 8U) {
        arp_div = 0U;
        uint16_t inc = ARP_PHASE_INC[kc10 >> 4];
        uint16_t next_phase = (uint16_t)(arp_phase + inc);
        if (next_phase < arp_phase) {
          arp_step = (uint8_t)((arp_step + 1U) & 3U);
          arp_gate = true;
        } else if (next_phase >= 0xC000U) {
          arp_gate = false;
        }
        arp_phase = next_phase;
      }

#if defined(FIXED_MODE) && (FIXED_MODE == 6)
      uint8_t off = ARP_MAJ_OFFSETS[arp_step];
#elif defined(FIXED_MODE) && (FIXED_MODE == 7)
      uint8_t off = ARP_MIN_OFFSETS[arp_step];
#else
      uint8_t off = (mode == MODE_MAJ_ARP) ? ARP_MAJ_OFFSETS[arp_step] : ARP_MIN_OFFSETS[arp_step];
#endif
      uint8_t out_s = (uint8_t)(cur_semi + off);
      if (out_s > MOD3_MAX_SEMITONE) {
        out_s = (uint8_t)(out_s - 12U);
      }
      next_dac = SEMI_DAC8[out_s];
      next_l = arp_gate;
      prev_out_semi = out_s;
      (void)prev_out_semi;
    }
#endif
  }
}
