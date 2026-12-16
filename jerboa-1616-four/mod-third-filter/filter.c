// filter.c - Third-Generation Filter, Delay & VCA Module (`third/filter.hex`)
// for jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32.0 kHz sample rate).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g ) : ECHO   - Digital feedback delay line (47 ms .. 1.50 s, default)
//   2 (010, y ) : VCF    - 8-tap resonant wavelet bandpass filter (31 Hz .. 4 kHz)
//   5 (101, rg) : VCA_2Q - 2-quadrant unsigned envelope / volume VCA
//   6 (110, ry) : VCA_4Q - 4-quadrant bipolar VCA / ring modulator (B - K)
//
// Inputs (8-bit ADC0 against internal VREF = +4.34 V):
//   K (PA5 / AIN5): Delay time (ECHO), cutoff (VCF), gain bias (VCA_2Q), carrier balance (VCA_4Q)
//   A (PA7 / AIN7): Audio input (centered around +2.17 V mid-rail)
//   B (PA4 / AIN4): Delay CV (ECHO), cutoff CV (VCF), envelope CV (VCA_2Q), modulator (VCA_4Q)
//
// Outputs:
//   F (PA6 / DAC0.OUT): Processed 8-bit analog audio output (0 .. +4.34 V)
//   L (PB4 + White LED): Loop tempo pulse (ECHO) or zero-crossing indicator (VCF / VCA)

#include "../firmware/jerboa_third.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

#define ECHO_BUF_LEN  1500U
#define VCF_RING_MASK 1023U

enum {
  FILTER_MODE_ECHO   = 1U, // 001: g
  FILTER_MODE_VCF    = 2U, // 010: y
  FILTER_MODE_VCA_2Q = 5U, // 101: rg
  FILTER_MODE_VCA_4Q = 6U, // 110: ry
};

#define FILTER_VALID_MASK \
  ((uint8_t)((1U << FILTER_MODE_ECHO) | (1U << FILTER_MODE_VCF) | \
             (1U << FILTER_MODE_VCA_2Q) | (1U << FILTER_MODE_VCA_4Q)))

static const uint8_t FILTER_MODE_ORDER[4] = {
    FILTER_MODE_ECHO,
    FILTER_MODE_VCF,
    FILTER_MODE_VCA_2Q,
    FILTER_MODE_VCA_4Q,
};

// Shared 1,500-byte SRAM audio buffer (ECHO uses 1,500 B; VCF uses 1,024 B ring).
static uint8_t g_buf[ECHO_BUF_LEN];

static void clear_audio_buf_midscale(void) {
  for (uint16_t i = 0U; i < ECHO_BUF_LEN; i++) {
    g_buf[i] = 128U;
  }
}

// Exponential tap spacing n (128..1) for the 8-tap [+1,+2,+2,+1,-1,-2,-2,-1]
// wavelet bandpass VCF @ 32 kHz (resonant peak = 32000 / (8*n) = 31.25 Hz .. 4,000 Hz).
static const uint8_t VCF_TAP_STEP[64] = {
    128, 118, 109, 101, 93, 86, 80, 74, 68, 63, 58, 54, 50, 46, 43, 39,
     36,  34,  31,  29, 27, 25, 23, 21, 19, 18, 17, 15, 14, 13, 12, 11,
     10,  10,   9,   8,  8,  7,  6,  6,  5,  5,  5,  4,  4,  4,  3,  3,
      3,   3,   2,   2,  2,  2,  2,  2,  1,  1,  1,  1,  1,  1,  1,  1,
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
  ADC0_CTRLA = ADC_ENABLE_bm | ADC_RESSEL_8BIT_gc;

  (void)adc_blocking_read8(JERBOA_AIN_K);
  uint8_t in_k = adc_blocking_read8(JERBOA_AIN_K);
  uint8_t in_a = adc_blocking_read8(JERBOA_AIN_A);
  uint8_t in_b = adc_blocking_read8(JERBOA_AIN_B);

  uint8_t adc_slot = 0U;
  ADC0_MUXPOS = JERBOA_AIN_K;
  ADC0_COMMAND = ADC_STCONV_bm;

  clear_audio_buf_midscale();

  uint8_t mode = third_init_mode(THIRD_MOD_FILTER, FILTER_MODE_ECHO, FILTER_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  uint16_t echo_pos = 0U;
  uint8_t echo_stretch = 0U;
  uint8_t echo_out = 128U;
  uint16_t vcf_pos = 0U;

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

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, FILTER_VALID_MASK);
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
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, FILTER_MODE_ORDER, 4U)) {
      changed = true;
    }

    if (changed) {
      if (mode == FILTER_MODE_ECHO) {
        clear_audio_buf_midscale();
        echo_pos = 0U;
        echo_stretch = 0U;
        echo_out = 128U;
        TCB0_INTFLAGS = TCB_CAPT_bm;
      } else if (mode == FILTER_MODE_VCF) {
        clear_audio_buf_midscale();
        vcf_pos = 0U;
        TCB0_INTFLAGS = TCB_CAPT_bm;
      }
    }

    switch (mode) {
    case FILTER_MODE_ECHO: {
      uint16_t kb = (uint16_t)in_k + (uint16_t)in_b;
      if (kb > 255U) {
        kb = 255U;
      }
      uint8_t stretch_n = (uint8_t)(1U + (kb >> 3)); // 1..32
      echo_stretch++;
      if (echo_stretch >= stretch_n) {
        echo_stretch = 0U;
        uint8_t mix = (uint8_t)(((uint16_t)in_a + (uint16_t)g_buf[echo_pos]) >> 1);
        g_buf[echo_pos] = mix;
        echo_out = mix;
        echo_pos++;
        if (echo_pos >= ECHO_BUF_LEN) {
          echo_pos = 0U;
        }
      }
      next_dac = echo_out;
      next_l = (echo_pos < (ECHO_BUF_LEN >> 3));
      break;
    }

    case FILTER_MODE_VCF: {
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

    case FILTER_MODE_VCA_2Q: {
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

    default: { // FILTER_MODE_VCA_4Q (ry)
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
    }
  }
}
