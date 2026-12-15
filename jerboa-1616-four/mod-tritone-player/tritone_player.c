// tritone_player.c - Distributed Tritone sine-wave oscillator receiver for
// Modules X, Y, and Z on jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz, 32 kHz).
//
// Receives 11-byte 250,000-baud 8N2 UART broadcast packets on input C (PA1)
// using hardware USART0 One-Wire mode (PORTMUX alt PA1 + LBME + ODME):
//   [0xFE (BEGIN), hi0, lo0, amp0, hi1, lo1, amp1, hi2, lo2, amp2, 0xFF (END)]
//
// Front-panel UI on X / Y / Z:
//   - C (PA1)  : 250,000-baud 8N2 UART packet input (from M on T via TIE)
//   - F (PA6)  : 8-bit DAC0 (+4.34 V ref) continuous-phase sine output
//   - L (PB4)  : White LED lights whenever this channel's amplitude >= 8
//   - R, Y, G  : Indicates selected oscillator (0=Red, 1=Yellow, 2=Green) @ 10% PWM
//   - PUSH     : Debounced pushbutton cycles Ch 0 (Red) -> Ch 1 (Yellow) -> Ch 2 (Green)
//                (RAM-only; boots into Ch 0 = Red)

#include "../firmware/jerboa1616.h"

#define TRITONE_PKT_BEGIN  0xFEU
#define TRITONE_PKT_END    0xFFU

// 32,000 Hz audio sample clock at 20.000 MHz: 20,000,000 / 32,000 = 625 clocks.
#define TCB0_PERIOD_32KHZ  (625U - 1U)

// 250,000 baud @ 20.000 MHz: (64 * 20,000,000) / (16 * 250,000) = 320 (0.000% error).
#define USART_BAUD_250K    320U

#define DEBOUNCE_SAMPLES   640U  // 20.0 ms button debounce
#define STALE_TIMEOUT      3200U // 100.0 ms packet-loss fade-to-silence watchdog
#define RGB_PWM_PERIOD     10U   // 10% LED brightness PWM @ 3.2 kHz

#define PIN_C_bm           (1U << 1) // PA1 = C input / alternate USART0 TXD

static const int8_t SIN256[256] = {
       0,    3,    6,    9,   12,   16,   19,   22,   25,   28,   31,   34,   37,   40,   43,   46,
      49,   51,   54,   57,   60,   63,   65,   68,   71,   73,   76,   78,   81,   83,   85,   88,
      90,   92,   94,   96,   98,  100,  102,  104,  106,  107,  109,  111,  112,  113,  115,  116,
     117,  118,  120,  121,  122,  122,  123,  124,  125,  125,  126,  126,  126,  127,  127,  127,
     127,  127,  127,  127,  126,  126,  126,  125,  125,  124,  123,  122,  122,  121,  120,  118,
     117,  116,  115,  113,  112,  111,  109,  107,  106,  104,  102,  100,   98,   96,   94,   92,
      90,   88,   85,   83,   81,   78,   76,   73,   71,   68,   65,   63,   60,   57,   54,   51,
      49,   46,   43,   40,   37,   34,   31,   28,   25,   22,   19,   16,   12,    9,    6,    3,
       0,   -3,   -6,   -9,  -12,  -16,  -19,  -22,  -25,  -28,  -31,  -34,  -37,  -40,  -43,  -46,
     -49,  -51,  -54,  -57,  -60,  -63,  -65,  -68,  -71,  -73,  -76,  -78,  -81,  -83,  -85,  -88,
     -90,  -92,  -94,  -96,  -98, -100, -102, -104, -106, -107, -109, -111, -112, -113, -115, -116,
    -117, -118, -120, -121, -122, -122, -123, -124, -125, -125, -126, -126, -126, -127, -127, -127,
    -127, -127, -127, -127, -126, -126, -126, -125, -125, -124, -123, -122, -122, -121, -120, -118,
    -117, -116, -115, -113, -112, -111, -109, -107, -106, -104, -102, -100,  -98,  -96,  -94,  -92,
     -90,  -88,  -85,  -83,  -81,  -78,  -76,  -73,  -71,  -68,  -65,  -63,  -60,  -57,  -54,  -51,
     -49,  -46,  -43,  -40,  -37,  -34,  -31,  -28,  -25,  -22,  -19,  -16,  -12,   -9,   -6,   -3,
};

#ifndef FIXED_VOICE
static uint8_t voice_rgb_mask(uint8_t voice) {
  if (voice == 0U) {
    return (uint8_t)(PINS_RGB_gm & ~PIN_LR_bm); // Ch 0 -> Red
  }
  if (voice == 1U) {
    return (uint8_t)(PINS_RGB_gm & ~PIN_LY_bm); // Ch 1 -> Yellow
  }
  return (uint8_t)(PINS_RGB_gm & ~PIN_LG_bm);   // Ch 2 -> Green
}
#endif

int main(void) {
  // 1. Full 20.000 MHz system clock.
  jerboa_init_clock_20mhz();

  // 2. Configure status LEDs (PC1..PC3), PUSH button (PC0 pull-up), and L (PB4).
  VPORTC_OUT = PINS_RGB_gm;
  VPORTC_DIR = PINS_RGB_gm;
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;

  VPORTB_OUT &= (uint8_t)~PIN_L_bm;
  VPORTB_DIR |= PIN_L_bm;

  // 3. Disable digital input buffer on analog DAC0 pin PA6 (F).
  PORTA_PIN6CTRL = PORT_ISC_INPUT_DISABLE_gc;

  // 4. Enable internal +4.34 V reference and 8-bit DAC0 output on PA6 (F).
  VREF_CTRLA = VREF_DAC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_DAC0REFEN_bm;
  jerboa_delay_cycles_approx(400U);

  DAC0_DATA = 128U;
  DAC0_CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;

  // 5. Configure hardware USART0 One-Wire receiver on PA1 (C) @ 250,000 baud 8N2
  //    using positive logic (PORT_INVEN_bm: 0 V = UART idle '1', +5 V = active '0'):
  //    - Keep PA1 as a pure input (VPORTA_DIR bit 1 = 0, TXEN = 0) so C never drives the wire.
  //    - PORTMUX_USART0_bm selects PA1 (C) as alternate TXD, and LBME=1 routes PA1 into RX.
  VPORTA_DIR &= (uint8_t)~PIN_C_bm;
  PORTA_PIN1CTRL = PORT_INVEN_bm;
  PORTMUX_CTRLB = PORTMUX_USART0_bm;
  USART0_CTRLB = 0x00;
  USART0_CTRLA = USART_LBME_bm;
  USART0_BAUDL = (uint8_t)(USART_BAUD_250K & 0xFFU);
  USART0_BAUDH = (uint8_t)(USART_BAUD_250K >> 8);
  USART0_CTRLC = USART_SBMODE_bm | USART_CHSIZE_8BIT_gc;
  USART0_CTRLB = USART_RXEN_bm;

  // 6. Start 32.000 kHz periodic timer on TCB0.
  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

#ifdef FIXED_VOICE
  const uint8_t voice = (uint8_t)(FIXED_VOICE);
  uint8_t rgb_pwm = 0U;
#else
  uint8_t voice = 0U; // 0 = Red, 1 = Yellow, 2 = Green
  uint8_t rgb_on_mask = voice_rgb_mask(voice);
  uint8_t rgb_pwm = 0U;

  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0U;
#endif

  uint8_t rx_buf[9];
  uint8_t rx_len = 0U;
  bool in_pkt = false;
  uint16_t stale_ticks = STALE_TIMEOUT;

  uint16_t phase = 0U;
  uint16_t stride = 0U;
  uint8_t cur_amp = 0U;
  uint8_t target_amp = 0U;
  bool slew_div = false;

  uint8_t next_dac = 128U;
  bool next_l = false;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }

    // 1. Immediate low-jitter sample latch onto F (DAC0) and L (white LED).
    jerboa_set_dac_f(next_dac);
    jerboa_set_out_l(next_l);
    TCB0_INTFLAGS = TCB_CAPT_bm;

#ifdef FIXED_VOICE
    jerboa_tick_single_green_led(&rgb_pwm);
#else
    // 2. Drive selected voice LED (R, Y, or G) at 10% PWM brightness (3.2 kHz).
    if (rgb_pwm == 0U) {
      VPORTC_OUT = (VPORTC_OUT & (uint8_t)~PINS_RGB_gm) | rgb_on_mask;
    } else if (rgb_pwm == 1U) {
      VPORTC_OUT |= PINS_RGB_gm;
    }
    rgb_pwm++;
    if (rgb_pwm >= RGB_PWM_PERIOD) {
      rgb_pwm = 0U;
    }
#endif

    // 3. Poll hardware USART0 RX FIFO on C (PA1) without interrupts.
    uint8_t rx_guard = 4U;
    while ((USART0_STATUS & USART_RXCIF_bm) != 0U && rx_guard > 0U) {
      rx_guard--;
      uint8_t rxh = USART0_RXDATAH;
      uint8_t b = USART0_RXDATAL;

      if ((rxh & USART_FERR_bm) != 0U) {
        in_pkt = false;
        rx_len = 0U;
        continue;
      }

      if (b == TRITONE_PKT_BEGIN) {
        in_pkt = true;
        rx_len = 0U;
      } else if (b == TRITONE_PKT_END) {
        if (in_pkt && rx_len == 9U) {
          uint8_t off = (voice == 0U) ? 0U : ((voice == 1U) ? 3U : 6U);
          uint16_t new_stride = ((uint16_t)rx_buf[off] << 8) | (uint16_t)rx_buf[off + 1U];
          uint8_t new_amp = rx_buf[off + 2U];

          // Preserve pitch while a releasing note ramps down to 0 to avoid DC thumps.
          if (new_stride != 0U && new_amp != 0U) {
            stride = new_stride;
          }
          target_amp = new_amp;
          stale_ticks = 0U;
        }
        in_pkt = false;
        rx_len = 0U;
      } else if (in_pkt) {
        if (rx_len < 9U) {
          rx_buf[rx_len] = b;
          rx_len++;
        } else {
          // Too many bytes before END -> abort corrupted frame.
          in_pkt = false;
          rx_len = 0U;
        }
      }
    }

    // 4. Packet-loss watchdog: fade smoothly to silence if unplugged for 100 ms.
    if (stale_ticks < STALE_TIMEOUT) {
      stale_ticks++;
      if (stale_ticks >= STALE_TIMEOUT) {
        target_amp = 0U;
      }
    }

#ifndef FIXED_VOICE
    // 5. Debounced PUSH button cycles Ch 0 (Red) -> Ch 1 (Yellow) -> Ch 2 (Green).
    bool raw_pressed = jerboa_push_pressed();
    if (raw_pressed == btn_stable) {
      debounce_cnt = 0U;
    } else {
      debounce_cnt++;
      if (debounce_cnt >= DEBOUNCE_SAMPLES) {
        debounce_cnt = 0U;
        btn_stable = raw_pressed;
        if (btn_stable) {
          voice++;
          if (voice >= 3U) {
            voice = 0U;
          }
          rgb_on_mask = voice_rgb_mask(voice);
        }
      }
    }
#endif

    // 6. Smooth amplitude ramp (1 step / 2 ticks = 16 kHz -> <= 15.8 ms full-scale)
    //    to eliminate 50 Hz window-boundary clicks.
    slew_div = !slew_div;
    if (slew_div) {
      if (cur_amp < target_amp) {
        cur_amp++;
      } else if (cur_amp > target_amp) {
        cur_amp--;
      }
    }

    // 7. Continuous-phase 16-bit sine oscillator -> 8-bit DAC0 (centered at 128).
    if (cur_amp == 0U && target_amp == 0U) {
      phase = 0U;
      stride = 0U;
      next_dac = 128U;
      next_l = false;
    } else {
      phase = (uint16_t)(phase + stride);
      int8_t s = SIN256[phase >> 8];
      int16_t prod = (int16_t)s * (int16_t)(uint16_t)cur_amp;
      next_dac = (uint8_t)(128 + (prod >> 8));
      next_l = (cur_amp >= 8U);
    }
  }
}
