// arpeggio.c - Third-Generation 4-Mode 1.00 V/Oct Arpeggiator
// (`third/arpeggio.hex`) for jerboa-1616-four (ATtiny1616-MNR @ 20 MHz, 32 kHz).
//
// Octal modes (R=4, Y=2, G=1; steady continuous 10% PWM on R/Y/G LEDs;
// instant UPDI mode switch via g_updi_mailbox.req_mode @ 0x3800):
//   1 (001, g ) : MAJ_ARP - 4-note Major arpeggio    {0, 4, 7, 12} (default)
//   2 (010, y ) : MIN_ARP - 4-note Minor arpeggio    {0, 3, 7, 12}
//   5 (101, rg) : EXT_MAJ - 7-note Extended Major    {0, 4, 7, 12, 16, 19, 24}
//   6 (110, ry) : EXT_MIN - 7-note Extended Minor    {0, 3, 7, 12, 15, 19, 24}
//
// Inputs (10-bit ADC0 against internal VREF = +4.34 V = 53 semitones @ 1.00 V/oct):
//   A + B (PA7 + PA4): Root 1.00 V/octave tone CV (chromatically quantized 0..52)
//   K + C (PA5 + PA1): Arpeggio rate (1..24 notes/second)
//
// Outputs:
//   F (PA6 / DAC0.OUT): Arpeggiated 1.00 V/octave tone CV (0.00 V .. +4.34 V)
//   L (PB4 + White LED): 75% duty envelope gate pulse per arpeggio step

#include "../firmware/jerboa_third.h"
#include "../mod-mod3/generated_mod3_tables.h"

#define TCB0_PERIOD_32KHZ (625U - 1U)

enum {
  ARP_MODE_MAJ_ARP = 1U, // 001: g
  ARP_MODE_MIN_ARP = 2U, // 010: y
  ARP_MODE_EXT_MAJ = 5U, // 101: rg (r + g: extended +3 notes higher)
  ARP_MODE_EXT_MIN = 6U, // 110: ry (r + y: extended +3 notes higher)
};

#define ARP_VALID_MASK \
  ((uint8_t)((1U << ARP_MODE_MAJ_ARP) | (1U << ARP_MODE_MIN_ARP) | \
             (1U << ARP_MODE_EXT_MAJ) | (1U << ARP_MODE_EXT_MIN)))

static const uint8_t ARP_MODE_ORDER[4] = {
    ARP_MODE_MAJ_ARP,
    ARP_MODE_MIN_ARP,
    ARP_MODE_EXT_MAJ,
    ARP_MODE_EXT_MIN,
};

// First 4 entries give the 1-octave 4-note pattern; all 7 entries add +3 notes
// higher across the second octave (+16/+15, +19, +24 semitones).
static const uint8_t ARP_MAJ7_OFFSETS[7] = {0U, 4U, 7U, 12U, 16U, 19U, 24U};
static const uint8_t ARP_MIN7_OFFSETS[7] = {0U, 3U, 7U, 12U, 15U, 19U, 24U};

static inline uint16_t abs_diff16(uint16_t a, uint16_t b) {
  return (a >= b) ? (uint16_t)(a - b) : (uint16_t)(b - a);
}

// Chromatic root quantizer (0..52) with +-2 ADC count (~10 cent) hysteresis.
static uint8_t quantize_chromatic_cv10(uint16_t cv10, uint8_t prev_semi) {
  uint8_t best_s = CHROMATIC_NEAREST_ADC10[cv10];
  if (prev_semi <= MOD3_MAX_SEMITONE && best_s != prev_semi) {
    uint16_t best_d = abs_diff16(cv10, SEMI_CENTER_ADC10[best_s]);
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

  uint8_t mode = third_init_mode(THIRD_MOD_ARPEGGIO, ARP_MODE_MAJ_ARP, ARP_VALID_MASK);
  uint8_t rgb_on_mask = third_octal_rgb_on_mask(mode);
  uint8_t rgb_pwm_phase = 0U;
  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;

  uint16_t init_cv = adc_a + adc_b;
  if (init_cv > 1023U) {
    init_cv = 1023U;
  }
  uint8_t cur_semi = quantize_chromatic_cv10(init_cv, 0U);
  uint8_t arp_div = 0U;
  uint16_t arp_phase = 0U;
  uint8_t arp_step = 0U;
  bool arp_gate = true;

  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint8_t next_dac = SEMI_DAC8[cur_semi];
  bool next_l = true;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

    bool changed = third_poll_updi_mode(&mode, &rgb_on_mask, ARP_VALID_MASK);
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
            &mode, &rgb_on_mask, &btn_stable, &debounce_cnt, ARP_MODE_ORDER, 4U)) {
      changed = true;
    }

    if (changed) {
      arp_div = 0U;
      arp_phase = 0U;
      arp_step = 0U;
      arp_gate = true;
    }

    uint16_t cv10 = adc_a + adc_b;
    if (cv10 > 1023U) {
      cv10 = 1023U;
    }
    uint16_t kc10 = adc_k + adc_c;
    if (kc10 > 1023U) {
      kc10 = 1023U;
    }

    cur_semi = quantize_chromatic_cv10(cv10, cur_semi);

    uint8_t num_steps = ((mode & 4U) != 0U) ? 7U : 4U;
    const uint8_t *offsets =
        ((mode == ARP_MODE_MIN_ARP) || (mode == ARP_MODE_EXT_MIN))
            ? ARP_MIN7_OFFSETS
            : ARP_MAJ7_OFFSETS;

    if (arp_step >= num_steps) {
      arp_step = 0U;
    }

    arp_div++;
    if (arp_div >= 8U) {
      arp_div = 0U;
      uint16_t inc = ARP_PHASE_INC[kc10 >> 4];
      uint16_t next_phase = (uint16_t)(arp_phase + inc);
      if (next_phase < arp_phase) {
        arp_step++;
        if (arp_step >= num_steps) {
          arp_step = 0U;
        }
        arp_gate = true;
      } else if (next_phase >= 0xC000U) {
        arp_gate = false;
      }
      arp_phase = next_phase;
    }

    uint8_t out_s = (uint8_t)(cur_semi + offsets[arp_step]);
    while (out_s > MOD3_MAX_SEMITONE) {
      out_s = (uint8_t)(out_s - 12U);
    }
    next_dac = SEMI_DAC8[out_s];
    next_l = arp_gate;
  }
}
