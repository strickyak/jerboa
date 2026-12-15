// robots_t.c - Tritone 3-oscillator 20 ms UART packet broadcaster for Module T
// on jerboa-1616-four (ATtiny1616-MNR @ 20.000 MHz).
//
// Every 20.000 ms (640 ticks of 32.000 kHz TCB0), broadcasts an 11-byte packet
// at 250,000 baud 8N2 out of output M (PB2 = default hardware USART0 TXD):
//   [0xFE (BEGIN), hi0, lo0, amp0, hi1, lo1, amp1, hi2, lo2, amp2, 0xFF (END)]
//
// Front-panel UI on T:
//   - M (PB2)  : 250,000-baud 8N2 UART broadcast output (-> TIE -> C on X, Y, Z)
//   - L (PB4)  : Flashes at 50 Hz packet boundaries when voices are active
//   - R, Y, G  : Show active voices (Ch 0=Red, Ch 1=Yellow, Ch 2=Green) at 10% PWM
//   - PUSH     : Debounced pushbutton restarts the Robots excerpt from frame 0

#include "../firmware/jerboa1616.h"
#include "generated_robots_table.h"

// 32,000 Hz tick clock at 20.000 MHz: 20,000,000 / 32,000 = 625 clocks.
#define TCB0_PERIOD_32KHZ (625U - 1U)

// 20.000 ms window at 32,000 Hz = exact 640 ticks (50.000 packets/sec).
#define WINDOW_TICKS    640U
#define DEBOUNCE_TICKS  640U
#define RGB_PWM_PERIOD  10U

// 250,000 baud @ 20.000 MHz (16x normal oversampling):
//   USART0.BAUD = (64 * 20,000,000) / (16 * 250,000) = 320 (0.000% baud error).
#define USART_BAUD_250K 320U

#define ROBOTS_TOTAL_BYTES (ROBOTS_FRAME_COUNT * 9U)

#ifndef SINGLE_GREEN_LED
static uint8_t active_rgb_mask(uint8_t a0, uint8_t a1, uint8_t a2) {
  uint8_t mask = PINS_RGB_gm; // 1 = OFF (active-low LEDs)
  if (a0 >= 8U) {
    mask &= (uint8_t)~PIN_LR_bm; // Voice 0 -> Red
  }
  if (a1 >= 8U) {
    mask &= (uint8_t)~PIN_LY_bm; // Voice 1 -> Yellow
  }
  if (a2 >= 8U) {
    mask &= (uint8_t)~PIN_LG_bm; // Voice 2 -> Green
  }
  return mask;
}
#endif

int main(void) {
  // 1. Full 20.000 MHz CLK_CPU & CLK_PER.
  jerboa_init_clock_20mhz();

  // 2. Status LEDs (PC1..PC3 active-low), PUSH button (PC0 pull-up), L (PB4), M (PB2).
  VPORTC_OUT = PINS_RGB_gm;
  VPORTC_DIR = PINS_RGB_gm;
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;

  // Positive-logic UART on M (PB2 = USART0 TXD): invert PB2 pad polarity so
  // UART idle ('1') drives 0 V (M white LED OFF when idle, flashes ON during packets!).
  PORTB_PIN2CTRL = PORT_INVEN_bm;
  VPORTB_OUT = (VPORTB_OUT & (uint8_t)~PIN_L_bm) | PIN_M_bm;
  VPORTB_DIR |= PIN_L_bm | PIN_M_bm;

  // 3. Park DAC0 (F on PA6) cleanly at mid-rail (+2.17 V).
  PORTA_PIN6CTRL = PORT_ISC_INPUT_DISABLE_gc;
  VREF_CTRLA = VREF_DAC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_DAC0REFEN_bm;
  DAC0_DATA = 128U;
  DAC0_CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;

  // 4. Configure hardware USART0 TX on default PB2 (M): 250,000 baud, 8N2.
  PORTMUX_CTRLB = 0x00;
  USART0_CTRLA = 0x00;
  USART0_CTRLB = 0x00;
  USART0_BAUDL = (uint8_t)(USART_BAUD_250K & 0xFFU);
  USART0_BAUDH = (uint8_t)(USART_BAUD_250K >> 8);
  USART0_CTRLC = USART_SBMODE_bm | USART_CHSIZE_8BIT_gc;
  USART0_CTRLB = USART_TXEN_bm;

  // 5. Start 32.000 kHz periodic timer on TCB0.
  TCB0_CTRLA = 0x00;
  TCB0_CTRLB = TCB_CNTMODE_INT_gc;
  TCB0_CCMPL = (uint8_t)(TCB0_PERIOD_32KHZ & 0xFFU);
  TCB0_CCMPH = (uint8_t)(TCB0_PERIOD_32KHZ >> 8);
  TCB0_CNTL = 0;
  TCB0_CNTH = 0;
  TCB0_INTFLAGS = TCB_CAPT_bm;
  TCB0_CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;

  uint16_t byte_off = 0;
  uint16_t win_tick = 0; // 0 triggers immediate first packet broadcast
  uint8_t tx_pkt[11];
  uint8_t tx_pos = 11U;

#ifndef SINGLE_GREEN_LED
  uint8_t rgb_on_mask = PINS_RGB_gm;
#endif
  uint8_t rgb_pwm = 0;
  bool frame_loud = false;

  bool btn_stable = jerboa_push_pressed();
  uint16_t debounce_cnt = 0;

  for (;;) {
    while ((TCB0_INTFLAGS & TCB_CAPT_bm) == 0U) {
    }
    TCB0_INTFLAGS = TCB_CAPT_bm;

    // 1. At each 20.000 ms boundary (every 640 ticks), load the next 11-byte packet.
    if (win_tick == 0U) {
      tx_pkt[0] = TRITONE_PKT_BEGIN;
      for (uint8_t k = 0; k < 9U; k++) {
        tx_pkt[1U + k] = ROBOTS_FRAMES[byte_off + k];
      }
      tx_pkt[10] = TRITONE_PKT_END;
      tx_pos = 0U;

      uint8_t a0 = tx_pkt[3];
      uint8_t a1 = tx_pkt[6];
      uint8_t a2 = tx_pkt[9];
#ifndef SINGLE_GREEN_LED
      rgb_on_mask = active_rgb_mask(a0, a1, a2);
#endif
      frame_loud = (a0 >= 20U) || (a1 >= 20U) || (a2 >= 20U);

      byte_off += 9U;
      if (byte_off >= ROBOTS_TOTAL_BYTES) {
        byte_off = 0U;
      }
    }

    // 2. Non-blocking UART byte feed (11 bytes take ~484 us = ~16 ticks out of 640).
    if (tx_pos < 11U && (USART0_STATUS & USART_DREIF_bm) != 0U) {
      USART0_TXDATAL = tx_pkt[tx_pos];
      tx_pos++;
    }

    // 3. Visual indicators: pulse white L LED during first 4 ms of active frames,
    //    and drive R/Y/G LEDs at 10% PWM brightness (3.2 kHz).
    jerboa_set_out_l(frame_loud && (win_tick < 128U));

#ifdef SINGLE_GREEN_LED
    jerboa_tick_single_green_led(&rgb_pwm);
#else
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

    // 4. Advance 20 ms window counter (0..639).
    win_tick++;
    if (win_tick >= WINDOW_TICKS) {
      win_tick = 0U;
    }

    // 5. Debounced PUSH button restarts the song from frame 0.
    bool raw_pressed = jerboa_push_pressed();
    if (raw_pressed == btn_stable) {
      debounce_cnt = 0U;
    } else {
      debounce_cnt++;
      if (debounce_cnt >= DEBOUNCE_TICKS) {
        debounce_cnt = 0U;
        btn_stable = raw_pressed;
        if (btn_stable) {
          byte_off = 0U;
          win_tick = 0U;
          tx_pos = 11U;
        }
      }
    }
  }
}
