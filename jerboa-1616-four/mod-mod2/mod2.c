// mod2.c - Eight-mode audio processor & CV generator module (modes 0..7)
// for jerboa-1616-four (ATtiny1616-MNR @ 20 MHz, 32.0 kHz sample rate).
//
// Modes 0..7 (stepped via debounced PUSH button on PC0; 3-bit binary 000..111
// flashed on R, Y, G LEDs at 2.0 Hz [100 ms ON / 400 ms OFF], dimmed to 10%
// PWM duty cycle [3.2 kHz] while ON):
//   0 (000, ...): Echo                   (A=audio, K+B=delay 47ms..1.5s -> F=echo, L=loop pulse)
//   1 (001, ..G): Random Noise           (K=rate divider -> F=RC4 noise, L=b>240)
//   2 (010, .Y.): VCF (Wavelet Bandpass) (A=audio, K+B=cutoff 31Hz..4kHz -> F=filtered, L=z>0)
//   3 (011, .YG): 4-Quadrant VCA         (A=AC audio, B-K=signed gain -> F=out, L=z>0)
//   4 (100, R..): Envelope (ADSR)        (B=gate>128, K=ADR time -> F=ADSR CV, L=gate)
//   5 (101, R.G): Sample-Hold            (A=in, B+K>=0xE0=sample -> F=held A, L=holding)
//   6 (110, RY.): Slew                   (A=in, K+B=max rate -> F=slewed A, L=slewing)
//   7 (111, RYG): Jesu Voltage Generator (K+B=tempo -> F=1V/oct 4.34V CV, L=75% gate)

#include "../firmware/jerboa1616.h"
#include "generated_jesu_table.h"

// 32,000 Hz sample rate at 20.000 MHz: 20,000,000 / 32,000 = 625 clocks.
#define TCB0_PERIOD_32KHZ (625U - 1U)

// 20 ms pushbutton debounce window at 32,000 Hz = 640 consecutive samples.
#define DEBOUNCE_SAMPLES 640U

// 2.000 Hz RYG binary flash = 16,000 samples (500 ms), 20% blink window = 3,200 samples (100 ms ON).
// While inside the 100 ms ON window, PWM the LEDs at 1/10 duty (3.2 kHz) to reduce brightness to 10%.
#define BLINK_PERIOD_SAMPLES 16000U
#define BLINK_ON_SAMPLES     3200U
#define RGB_PWM_PERIOD       10U

// Shared audio buffer in 2 KiB SRAM:
//   - Mode 0 (Echo) uses all 1,500 bytes (46.9 ms .. 1.50 s delay @ 32 kHz).
//   - Mode 2 (VCF) uses the first 1,024 bytes as a power-of-2 history ring.
#define ECHO_BUF_LEN 1500U
#define VCF_RING_MASK 1023U

enum {
  MODE_ECHO     = 0, // 000 (all RYG off)
  MODE_RANDOM   = 1, // 001 (Green)
  MODE_VCF      = 2, // 010 (Yellow)
  MODE_VCA_4Q   = 3, // 011 (Yellow + Green)
  MODE_ENVELOPE = 4, // 100 (Red)
  MODE_SAMPHOLD = 5, // 101 (Red + Green)
  MODE_SLEW     = 6, // 110 (Red + Yellow)
  MODE_JESU     = 7, // 111 (Red + Yellow + Green)
  MODE_VCA_2Q   = 8, // Single-purpose 2-Quadrant Unsigned VCA (-DFIXED_MODE=8)
};

#if !defined(FIXED_MODE) || (FIXED_MODE == 0) || (FIXED_MODE == 2)
static uint8_t g_buf[ECHO_BUF_LEN];

static void clear_audio_buf_midscale(void) {
  for (uint16_t i = 0; i < ECHO_BUF_LEN; i++) {
    g_buf[i] = 128U;
  }
}
#endif

// ---------------------------------------------------------------------------
// Mode 1: RC4 Pseudo-Random Byte Generator (from jerboa-attiny85 random.h)
// ---------------------------------------------------------------------------
#if !defined(FIXED_MODE) || (FIXED_MODE == 1)
static uint8_t g_rc4_state[256];
static uint8_t g_rc4_x;
static uint8_t g_rc4_y;

static void rc4_init(void) {
  static const uint8_t key[12] = {'R', 'a', 'n', 'd', 'o', 'm', 'S', 'e', 't', 'u', 'p', 0};
  for (uint16_t i = 0; i < 256U; i++) {
    g_rc4_state[i] = (uint8_t)i;
  }
  g_rc4_x = 0;
  g_rc4_y = 0;
  uint8_t idx1 = 0;
  uint8_t idx2 = 0;
  for (uint16_t i = 0; i < 256U; i++) {
    idx2 = (uint8_t)(key[idx1] + g_rc4_state[i] + idx2);
    uint8_t tmp = g_rc4_state[i];
    g_rc4_state[i] = g_rc4_state[idx2];
    g_rc4_state[idx2] = tmp;
    idx1++;
    if (idx1 >= 12U) {
      idx1 = 0;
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
#endif

// ---------------------------------------------------------------------------
// Lookup Tables for Mode 2 (VCF), Mode 4 (ADSR Envelope), and Mode 6 (Slew)
// ---------------------------------------------------------------------------

#if !defined(FIXED_MODE) || (FIXED_MODE == 2)
// Exponential tap spacing n (128..1) for the 8-tap [+1,+2,+2,+1,-1,-2,-2,-1]
// wavelet bandpass VCF @ 32 kHz (resonant peak = 32000 / (8*n) = 31.25 Hz .. 4000 Hz).
static const uint8_t VCF_TAP_STEP[64] = {
    128, 118, 109, 101, 93, 86, 80, 74, 68, 63, 58, 54, 50, 46, 43, 39,
     36,  34,  31,  29, 27, 25, 23, 21, 19, 18, 17, 15, 14, 13, 12, 11,
     10,  10,   9,   8,  8,  7,  6,  6,  5,  5,  5,  4,  4,  4,  3,  3,
      3,   3,   2,   2,  2,  2,  2,  2,  1,  1,  1,  1,  1,  1,  1,  1,
};
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 4)
// Attack increment per 32 kHz tick (0..65535 full-scale):
//   idx 0 (~10 ms), idx 6 (~50 ms, matching mod-env-basic), idx 15 (~410 ms).
static const uint16_t ENV_ATTACK_STEP[16] = {
    205U, 150U, 112U, 84U, 64U, 50U, 41U, 32U,
    25U,  19U,  15U,  12U,  9U,  7U,  6U,  5U,
};
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 6)
// Maximum 8.8 fixed-point slew change per 32 kHz tick (full-scale = 65280):
//   idx 0 = 3 (~680 ms glide) -> idx 7 = 96 (~21 ms) -> idx 15 = 8192 (0.25 ms).
static const uint16_t SLEW_MAX_DELTA16[16] = {
    3U,   5U,   9U,    16U,   28U,   52U,   96U,   176U,
    320U, 576U, 1024U, 1792U, 2816U, 4352U, 6144U, 8192U,
};
#endif

#ifndef FIXED_MODE
// Active-low PORTC bit pattern (bits 1..3) for mode 0..7 binary [R=4, Y=2, G=1].
static uint8_t mode_rgb_on_mask(uint8_t mode) {
  uint8_t mask = PINS_RGB_gm; // 1 = OFF (so mode 0 = 000 keeps all 3 OFF)
  if ((mode & 4U) != 0U) {
    mask &= (uint8_t)~PIN_LR_bm; // Red = bit 2 (MSB)
  }
  if ((mode & 2U) != 0U) {
    mask &= (uint8_t)~PIN_LY_bm; // Yellow = bit 1
  }
  if ((mode & 1U) != 0U) {
    mask &= (uint8_t)~PIN_LG_bm; // Green = bit 0 (LSB)
  }
  return mask;
}
#endif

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
  // 1. Full 20 MHz system clock.
  jerboa_init_clock_20mhz();

  // 2. Configure status LEDs (PC1..PC3), PUSH button (PC0 pull-up), and L (PB4).
  VPORTC_OUT = PINS_RGB_gm;
  VPORTC_DIR = PINS_RGB_gm;
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;

  VPORTB_OUT &= (uint8_t)~PIN_L_bm;
  VPORTB_DIR |= PIN_L_bm;

  // 3. Disable digital input buffers on analog pins PA4(B), PA5(K), PA6(F), PA7(A).
  PORTA_PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN5CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN6CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN7CTRL = PORT_ISC_INPUT_DISABLE_gc;

  // 4. Enable internal +4.34 V reference for both ADC0 and DAC0.
  VREF_CTRLA = VREF_ADC0REFSEL_4V34_gc | VREF_DAC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_ADC0REFEN_bm | VREF_DAC0REFEN_bm;
  jerboa_delay_cycles_approx(400U);

  // 5. Enable 8-bit DAC0 output on PA6 (F).
  DAC0_DATA = 128U;
  DAC0_CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;

  // 6. Enable 8-bit ADC0 at 1.25 MHz ADC clock (20 MHz / 16).
  ADC0_CTRLB = 0x00;
  ADC0_CTRLC = ADC_SAMPCAP_bm | ADC_REFSEL_INTREF_gc | ADC_PRESC_DIV16_gc;
  ADC0_SAMPCTRL = 2U;
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_8BIT_gc;

  (void)adc_blocking_read8(JERBOA_AIN_K);
  uint8_t in_k = adc_blocking_read8(JERBOA_AIN_K);
  uint8_t in_a = adc_blocking_read8(JERBOA_AIN_A);
  uint8_t in_b = adc_blocking_read8(JERBOA_AIN_B);

  uint8_t adc_slot = 0;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  // 7. Initialize shared audio buffer, RC4 PRNG, and per-mode states.
#if !defined(FIXED_MODE) || (FIXED_MODE == 0) || (FIXED_MODE == 2)
  clear_audio_buf_midscale();
#endif
#if !defined(FIXED_MODE) || (FIXED_MODE == 1)
  rc4_init();
#endif

#ifdef FIXED_MODE
  const uint8_t mode = (uint8_t)(FIXED_MODE);
  uint8_t rgb_pwm = 0;
#if FIXED_MODE == 7
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0;
#endif
#else
  uint8_t mode = MODE_ECHO; // Start in Mode 0 (000: Echo)
  uint8_t rgb_on_mask = mode_rgb_on_mask(mode);
  uint16_t blink_tick = 0;
  uint8_t rgb_pwm = 0;

  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0;
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 0)
  // Mode 0 (Echo) state
  uint16_t echo_pos = 0;
  uint8_t echo_stretch = 0;
  uint8_t echo_out = 128U;
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 1)
  // Mode 1 (Random) state
  uint16_t rand_wait = 0;
  uint8_t rand_val = rc4_next_byte();
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 2)
  // Mode 2 (VCF) state
  uint16_t vcf_pos = 0;
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 4)
  // Mode 4 (ADSR Envelope) state: 0=Idle/Release, 1=Attack, 2=Decay/Sustain
  uint8_t env_phase = 0;
  uint16_t env16 = 0;
  bool env_prev_gate = false;
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 5)
  // Mode 5 (Sample-Hold) state
  uint8_t hold_val = in_a;
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 6)
  // Mode 6 (Slew) state (8.8 fixed-point)
  uint16_t slew16 = (uint16_t)in_a << 8;
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 7)
  // Mode 7 (Jesu) state
  uint16_t jesu_phase = 0;
  uint8_t jesu_div = 0;
  uint8_t jesu_idx = 0;
  uint8_t jesu_dac = JESU_TABLE[0];
  bool jesu_gate = true;
  bool jesu_first = true;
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

  uint8_t next_dac = 128U;
  bool next_l = false;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    // Immediate low-jitter output on F and L.
    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

#ifdef FIXED_MODE
    jerboa_tick_single_green_led(&rgb_pwm);
#else
    // Flash binary mode number 000..111 on RYG at 2.0 Hz (100 ms ON = ticks 0..3199,
    // 400 ms OFF = ticks 3200..15999), using 10% PWM duty (1/10 @ 3.2 kHz) while ON.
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
      blink_tick = 0;
    }
#endif

    // Non-blocking ADC round-robin: K -> A -> B -> K.
    if (ADC0_INTFLAGS & ADC_RESRDY_bm) {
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
    (void)in_a;
    (void)in_b;

#ifndef FIXED_MODE
    // Debounce PUSH button (20 ms = 640 ticks) to step modes 0 -> 1 -> ... -> 7 -> 0.
    bool raw_pressed = jerboa_push_pressed();
    if (raw_pressed == btn_stable) {
      debounce_cnt = 0;
    } else {
      debounce_cnt++;
      if (debounce_cnt >= DEBOUNCE_SAMPLES) {
        debounce_cnt = 0;
        btn_stable = raw_pressed;
        if (btn_stable) {
          mode = (uint8_t)((mode + 1U) & 7U);
          rgb_on_mask = mode_rgb_on_mask(mode);
          blink_tick = 0; // Flash the newly selected binary mode code immediately!
          rgb_pwm = 0;

          if (mode == MODE_ECHO) {
            clear_audio_buf_midscale();
            echo_pos = 0;
            echo_stretch = 0;
            echo_out = 128U;
          } else if (mode == MODE_VCF) {
            clear_audio_buf_midscale();
            vcf_pos = 0;
          } else if (mode == MODE_ENVELOPE) {
            env_phase = 0;
            env16 = 0;
            env_prev_gate = false;
          } else if (mode == MODE_SAMPHOLD) {
            hold_val = in_a;
          } else if (mode == MODE_SLEW) {
            slew16 = (uint16_t)in_a << 8;
          } else if (mode == MODE_JESU) {
            jesu_phase = 0;
            jesu_div = 0;
            jesu_idx = 0;
            jesu_gate = true;
            jesu_first = true;
          }
        }
      }
    }
#elif FIXED_MODE == 7
    // In standalone single/jesu.hex, PUSH restarts Jesu from note 0.
    bool raw_pressed = jerboa_push_pressed();
    if (raw_pressed == btn_stable) {
      debounce_cnt = 0;
    } else {
      debounce_cnt++;
      if (debounce_cnt >= DEBOUNCE_SAMPLES) {
        debounce_cnt = 0;
        btn_stable = raw_pressed;
        if (btn_stable) {
          jesu_phase = 0;
          jesu_div = 0;
          jesu_idx = 0;
          jesu_gate = true;
          jesu_first = true;
        }
      }
    }
#endif

    // Execute active synthesis/processing mode (0..8).
    switch (mode) {
#if !defined(FIXED_MODE) || (FIXED_MODE == 0)
    case MODE_ECHO: {
      // Digital feedback delay line (1,500 samples @ 32 kHz -> 46.9 ms .. 1.50 s):
      //   stretch n = 1..32 controlled by K (+ B).
      uint16_t kb = (uint16_t)in_k + (uint16_t)in_b;
      if (kb > 255U) {
        kb = 255U;
      }
      uint8_t stretch_n = (uint8_t)(1U + (kb >> 3)); // 1..32
      echo_stretch++;
      if (echo_stretch >= stretch_n) {
        echo_stretch = 0;
        uint8_t mix = (uint8_t)(((uint16_t)in_a + (uint16_t)g_buf[echo_pos]) >> 1);
        g_buf[echo_pos] = mix;
        echo_out = mix;
        echo_pos++;
        if (echo_pos >= ECHO_BUF_LEN) {
          echo_pos = 0;
        }
      }
      next_dac = echo_out;
      // L pulses HIGH for the first 1/8th of each echo buffer cycle (delay tempo clock!).
      next_l = (echo_pos < (ECHO_BUF_LEN >> 3));
      break;
    }
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 1)
    case MODE_RANDOM: {
      // K <= 32 runs at full 32 kHz white noise; higher K slows down to ~48 Hz S&H noise.
      uint16_t wait_limit = 0;
      if (in_k > 32U) {
        uint16_t d = (uint16_t)(in_k - 32U);
        wait_limit = d + (d << 1); // 3 * (in_k - 32)
      }
      if (rand_wait >= wait_limit) {
        rand_wait = 0;
        rand_val = rc4_next_byte();
      } else {
        rand_wait++;
      }
      next_dac = rand_val;
      next_l = (rand_val > 240U);
      break;
    }
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 2)
    case MODE_VCF: {
      // Wavelet bandpass convolution VCF (from jerboa-attiny85 mod-vcf):
      //   8-tap kernel [+1, +2, +2, +1, -1, -2, -2, -1] spaced by n = 128..1
      //   inside a 1,024-sample history ring (cutoff 31.25 Hz .. 4,000 Hz).
      uint16_t cutoff = (uint16_t)in_k + (uint16_t)in_b;
      if (cutoff > 255U) {
        cutoff = 255U;
      }
      uint16_t n = (uint16_t)VCF_TAP_STEP[cutoff >> 2];

      vcf_pos = (vcf_pos + 1U) & VCF_RING_MASK;
      g_buf[vcf_pos] = in_a;

      uint16_t p1 = (vcf_pos - n) & VCF_RING_MASK;
      uint16_t p2 = (p1 - n) & VCF_RING_MASK;
      uint16_t p3 = (p2 - n) & VCF_RING_MASK;
      uint16_t p4 = (p3 - n) & VCF_RING_MASK;
      uint16_t p5 = (p4 - n) & VCF_RING_MASK;
      uint16_t p6 = (p5 - n) & VCF_RING_MASK;
      uint16_t p7 = (p6 - n) & VCF_RING_MASK;

      int16_t pos_sum = (int16_t)in_a +
                        ((int16_t)g_buf[p1] << 1) +
                        ((int16_t)g_buf[p2] << 1) +
                        (int16_t)g_buf[p3];
      int16_t neg_sum = (int16_t)g_buf[p4] +
                        ((int16_t)g_buf[p5] << 1) +
                        ((int16_t)g_buf[p6] << 1) +
                        (int16_t)g_buf[p7];

      // Center zero-mean bandpass response around mid-rail 128 with resonant gain.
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
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 3)
    case MODE_VCA_4Q: {
      // 4-quadrant (ring modulator / bipolar) VCA: audio on A, signed gain (B - K).
      int16_t a = (int16_t)in_a - 128;
      int16_t b = (int16_t)in_b - (int16_t)in_k;
      int16_t z = (int16_t)((a * b) >> 7);
      if (z > 127) {
        z = 127;
      } else if (z < -127) {
        z = -127;
      }
      next_dac = (uint8_t)(128 + z);
      next_l = (z > 0);
      break;
    }
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 4)
    case MODE_ENVELOPE: {
      // ADSR Envelope Generator (mod-env-basic + K speed control):
      //   B > 128 = Gate, K = ADR duration, Sustain = 1/4 amplitude (64 / 255).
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
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 5)
    case MODE_SAMPHOLD: {
      // Sample-and-Hold / Track-and-Hold (mod-gate-hold):
      //   Samples A onto F when (B + K) >= 0xE0; holds otherwise (L HIGH while holding).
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
#endif

#if !defined(FIXED_MODE) || (FIXED_MODE == 6)
    case MODE_SLEW: {
      // Slew limiter / portamento (mod-slew):
      //   Slews F toward A at rate set by K (+ B); L HIGH whenever slew-limited.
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
#endif

#if defined(FIXED_MODE) && (FIXED_MODE == 8)
    case MODE_VCA_2Q: {
      // 2-quadrant (unsigned / envelope) VCA:
      //   Audio on A (centered at 128), unsigned gain g = clamp(B + K - 4, 0, 255).
      //   When K=0 and B=0, g=0 (dead silent); ADSR envelope on B opens the VCA
      //   from 0..100%, or K manually biases / opens the gain.
      int16_t a = (int16_t)in_a - 128;
      int16_t g = (int16_t)in_b + (int16_t)in_k - 4;
      if (g < 0) {
        g = 0;
      } else if (g > 255) {
        g = 255;
      }
      int16_t z = (int16_t)((a * g + 128) >> 8);
      next_dac = (uint8_t)(128 + z);
      next_l = (z > 0);
      break;
    }
#endif

    default: {
#if !defined(FIXED_MODE) || (FIXED_MODE == 7)
      // Bach "Jesu, Joy of Man's Desiring" 1V/oct CV (4.34V ref) on F + 75% gate on L.
      if (jesu_first) {
        jesu_first = false;
        jesu_dac = JESU_TABLE[0];
        jesu_idx = 1U;
        jesu_gate = true;
      } else {
        jesu_div++;
        if (jesu_div >= 3U) {
          jesu_div = 0U;
          uint16_t inc = 1U + (((uint16_t)in_k + (uint16_t)in_b) >> 1);
          uint16_t next_phase = (uint16_t)(jesu_phase + inc);
          if (next_phase < jesu_phase) {
            jesu_dac = JESU_TABLE[jesu_idx];
            jesu_idx++;
            if (jesu_idx >= JESU_NOTE_COUNT) {
              jesu_idx = 0U;
            }
            jesu_gate = true;
          } else if (next_phase >= 0xC000U) {
            jesu_gate = false;
          }
          jesu_phase = next_phase;
        }
      }
      next_dac = jesu_dac;
      next_l = jesu_gate;
#endif
      break;
    }
    }
  }
}
