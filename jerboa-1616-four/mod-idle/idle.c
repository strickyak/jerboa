// idle.c - Quiet idle / standby firmware for jerboa-1616-four (X, Y, Z, T, or D).
//
// - Turns R, Y, G status LEDs and white L, M output LEDs completely OFF.
// - Parks DAC0 analog output F (PA6) cleanly at mid-rail 128 (+2.17 V).
// - Sends a brief I2C SSD1306 Display-OFF (0xAE) on PB0/PB1 so flashing onto
//   Display MCU D also blanks the OLED screen (PB0/PB1 are NC on X, Y, Z, T).

#include "../firmware/jerboa1616.h"

#define PIN_SCL_bm       (1U << 0) // PB0
#define PIN_SDA_bm       (1U << 1) // PB1
#define TWI_MBAUD_100KHZ 95U

static void try_oled_display_off(uint8_t addr7) {
  TWI0_MSTATUS = TWI_BUSSTATE_IDLE_gc | TWI_RIF_bm | TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm;
  TWI0_MADDR = (uint8_t)(addr7 << 1);

  uint16_t guard = 2000U;
  while ((TWI0_MSTATUS & (TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm)) == 0U) {
    if (--guard == 0U) {
      return;
    }
  }
  if ((TWI0_MSTATUS & (TWI_RXACK_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm)) == 0U) {
    const uint8_t seq[2] = {0x00U, 0xAEU}; // Co=0, D/C#=0 -> 0xAE (SSD1306 Display OFF)
    for (uint8_t i = 0; i < 2U; i++) {
      TWI0_MDATA = seq[i];
      guard = 2000U;
      while ((TWI0_MSTATUS & (TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm)) == 0U) {
        if (--guard == 0U) {
          break;
        }
      }
      if ((TWI0_MSTATUS & (TWI_RXACK_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm)) != 0U) {
        break;
      }
    }
  }
  TWI0_MCTRLB = TWI_MCMD_STOP_gc;
}

int main(void) {
  jerboa_init_clock_20mhz();

  // Turn R, Y, G active-low LEDs OFF and enable pull-up on PUSH (PC0).
  VPORTC_OUT = PINS_RGB_gm;
  VPORTC_DIR = PINS_RGB_gm;
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm;

  // Turn active-high L (PB4) and M (PB2) LEDs/outputs OFF (0 V).
  VPORTB_OUT &= (uint8_t)~(PIN_L_bm | PIN_M_bm);
  VPORTB_DIR |= PIN_L_bm | PIN_M_bm;

  // Disable digital input buffers on analog pins PA1, PA4, PA5, PA6, PA7.
  PORTA_PIN1CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN5CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN6CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA_PIN7CTRL = PORT_ISC_INPUT_DISABLE_gc;

  // Park analog output F (DAC0 on PA6) at mid-rail (+2.17 V).
  VREF_CTRLA = VREF_DAC0REFSEL_4V34_gc;
  VREF_CTRLB = VREF_DAC0REFEN_bm;
  jerboa_delay_cycles_approx(400U);
  DAC0_DATA = 128U;
  DAC0_CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;

  // If running on Display MCU D, turn the SSD1306 OLED off cleanly; on X/Y/Z/T
  // PB0 and PB1 are unconnected and NACK harmlessly in ~100 us.
  PORTB_PIN0CTRL = PORT_PULLUPEN_bm;
  PORTB_PIN1CTRL = PORT_PULLUPEN_bm;
  VPORTB_DIR &= (uint8_t)~(PIN_SCL_bm | PIN_SDA_bm);
  jerboa_delay_cycles_approx(200U);
  if ((VPORTB_IN & (PIN_SCL_bm | PIN_SDA_bm)) == (PIN_SCL_bm | PIN_SDA_bm)) {
    TWI0_MCTRLA = 0x00;
    TWI0_MCTRLB = TWI_FLUSH_bm;
    TWI0_MBAUD = TWI_MBAUD_100KHZ;
    TWI0_MCTRLA = TWI_ENABLE_bm;
    try_oled_display_off(0x3CU);
    try_oled_display_off(0x3DU);
    TWI0_MCTRLA = 0x00;
  }
  PORTB_PIN0CTRL = 0x00;
  PORTB_PIN1CTRL = 0x00;

  for (;;) {
  }
}
