// smiley.c - SSD1306 128x64 I2C OLED smiley-face test firmware for Display MCU
// "D" (U5, ATtiny1616-MNR) on jerboa-1616-four.
//
// Hardware connections on U5 ("D"):
//   - PB0 (Pin 14): TWI0 SCL -> J8 Pin 2 (10k pull-up R38 to +5V)
//   - PB1 (Pin 13): TWI0 SDA -> J8 Pin 1 (10k pull-up R39 to +5V)
//   - PC0 (Pin 15): DISP_PUSH -> SW1 tactile pushbutton (active-low, 47k R37)
//   - PA7 (Pin 8) : DISP_A -> J7 "SCOPE IN" left column
//   - PA4 (Pin 5) : DISP_B -> J7 "SCOPE IN" right column
//
// Orientation note:
//   J8 mounts the 0.96" 128x64 SSD1306 module rotated 180 degrees in-plane so
//   the screen overhangs the top PCB edge. Using SSD1306 commands 0xA0 (segment
//   remap normal) and 0xC0 (COM scan normal) flips X and Y in hardware so
//   (0, 0) is the top-left corner and (127, 63) is the bottom-right corner.
//   Holding D's PUSH button makes the smiley wink!

#include "../firmware/jerboa1616.h"

#define PIN_SCL_bm (1U << 0) // PB0
#define PIN_SDA_bm (1U << 1) // PB1

// ~377 kHz I2C SCL at 20 MHz CLK_PER: 20e6 / (10 + 2*20 + ~3) = 377 kHz.
#define TWI_MBAUD_377KHZ 20U

static uint8_t g_fb[1024]; // 128 x 64 / 8 = 1024-byte framebuffer in 2 KiB SRAM
static uint8_t g_oled_addr7 = 0x3CU;

static void delay_ms_approx(uint16_t ms) {
  while (ms-- > 0U) {
    // 5000 * 4 cycles = 20,000 cycles = 1.0 ms @ 20 MHz.
    jerboa_delay_cycles_approx(5000U);
  }
}

// Recover I2C bus in case a prior reset interrupted a multi-byte frame,
// then initialize hardware TWI0 master on PB0 (SCL) / PB1 (SDA).
static void twi0_init(void) {
  PORTB_PIN0CTRL = PORT_PULLUPEN_bm;
  PORTB_PIN1CTRL = PORT_PULLUPEN_bm;

  // Toggle SCL up to 9 times while SDA is pulled high to release any stuck slave.
  VPORTB_DIR &= (uint8_t)~(PIN_SCL_bm | PIN_SDA_bm);
  for (uint8_t i = 0; i < 9U; i++) {
    if ((VPORTB_IN & PIN_SDA_bm) != 0U) {
      break;
    }
    VPORTB_OUT &= (uint8_t)~PIN_SCL_bm;
    VPORTB_DIR |= PIN_SCL_bm; // pull SCL low
    jerboa_delay_cycles_approx(40U);
    VPORTB_DIR &= (uint8_t)~PIN_SCL_bm; // release SCL high
    jerboa_delay_cycles_approx(40U);
  }

  TWI0_MCTRLA = 0x00;
  TWI0_MCTRLB = TWI_FLUSH_bm;
  TWI0_MBAUD = TWI_MBAUD_377KHZ;
  TWI0_MCTRLA = TWI_ENABLE_bm;
  TWI0_MSTATUS = TWI_BUSSTATE_IDLE_gc | TWI_RIF_bm | TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm;
}

static bool twi0_wait_wif(void) {
  uint16_t guard = 20000U;
  while ((TWI0_MSTATUS & (TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm)) == 0U) {
    if (--guard == 0U) {
      TWI0_MSTATUS = TWI_BUSSTATE_IDLE_gc | TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm;
      return false;
    }
  }
  if ((TWI0_MSTATUS & (TWI_BUSERR_bm | TWI_ARBLOST_bm)) != 0U) {
    TWI0_MSTATUS = TWI_BUSSTATE_IDLE_gc | TWI_WIF_bm | TWI_BUSERR_bm | TWI_ARBLOST_bm;
    return false;
  }
  return true;
}

static bool twi0_start_write(uint8_t addr7) {
  TWI0_MADDR = (uint8_t)(addr7 << 1);
  if (!twi0_wait_wif()) {
    return false;
  }
  if ((TWI0_MSTATUS & TWI_RXACK_bm) != 0U) {
    TWI0_MCTRLB = TWI_MCMD_STOP_gc;
    return false;
  }
  return true;
}

static bool twi0_write_byte(uint8_t b) {
  TWI0_MDATA = b;
  if (!twi0_wait_wif()) {
    return false;
  }
  if ((TWI0_MSTATUS & TWI_RXACK_bm) != 0U) {
    TWI0_MCTRLB = TWI_MCMD_STOP_gc;
    return false;
  }
  return true;
}

static void twi0_stop(void) {
  TWI0_MCTRLB = TWI_MCMD_STOP_gc;
  jerboa_delay_cycles_approx(20U);
}

static bool ssd1306_send_cmds(const uint8_t *cmds, uint8_t len) {
  if (!twi0_start_write(g_oled_addr7)) {
    return false;
  }
  if (!twi0_write_byte(0x00U)) { // Control byte 0x00: command stream follows
    return false;
  }
  for (uint8_t i = 0; i < len; i++) {
    if (!twi0_write_byte(cmds[i])) {
      return false;
    }
  }
  twi0_stop();
  return true;
}

static const uint8_t SSD1306_INIT_180DEG[] = {
    0xAE,       // Display OFF
    0xD5, 0x80, // Clock divide ratio / osc freq
    0xA8, 0x3F, // Multiplex ratio = 63 (128x64)
    0xD3, 0x00, // Display offset = 0
    0x40,       // Start line = 0
    0x8D, 0x14, // Enable charge pump
    0x20, 0x00, // Horizontal memory addressing mode
    0xA0,       // 180-deg rotated X: segment remap normal (col 0 -> SEG0)
    0xC0,       // 180-deg rotated Y: COM scan normal (COM0 -> COM63)
    0xDA, 0x12, // COM pins hardware config for 128x64
    0x81, 0xCF, // Contrast
    0xD9, 0xF1, // Pre-charge period
    0xDB, 0x40, // VCOMH deselect level
    0xA4,       // Output follows RAM
    0xA6,       // Normal (non-inverted) pixels
    0x2E,       // Deactivate scroll
    0xAF,       // Display ON
};

static void ssd1306_init(void) {
  // Probe standard 0x3C first, fall back to 0x3D if strapped differently.
  if (twi0_start_write(0x3CU)) {
    twi0_stop();
    g_oled_addr7 = 0x3CU;
  } else if (twi0_start_write(0x3DU)) {
    twi0_stop();
    g_oled_addr7 = 0x3DU;
  }
  (void)ssd1306_send_cmds(SSD1306_INIT_180DEG, (uint8_t)sizeof(SSD1306_INIT_180DEG));
}

static void ssd1306_flush(void) {
  static const uint8_t win_cmds[] = {
      0x21, 0x00, 0x7F, // Column range 0..127
      0x22, 0x00, 0x07, // Page range 0..7
  };
  (void)ssd1306_send_cmds(win_cmds, (uint8_t)sizeof(win_cmds));

  if (!twi0_start_write(g_oled_addr7)) {
    return;
  }
  if (!twi0_write_byte(0x40U)) { // Control byte 0x40: GDDRAM data stream
    return;
  }
  for (uint16_t i = 0; i < 1024U; i++) {
    if (!twi0_write_byte(g_fb[i])) {
      return;
    }
  }
  twi0_stop();
}

static inline void fb_clear(void) {
  for (uint16_t i = 0; i < 1024U; i++) {
    g_fb[i] = 0x00U;
  }
}

static inline void fb_set_pixel(int16_t x, int16_t y) {
  if (x < 0 || x >= 128 || y < 0 || y >= 64) {
    return;
  }
  uint16_t idx = ((uint16_t)(y >> 3) << 7) + (uint16_t)x;
  g_fb[idx] |= (uint8_t)(1U << (y & 7));
}

static void draw_smiley(bool wink) {
  fb_clear();

  const int16_t cx = 64;
  const int16_t cy = 32;

  for (int16_t y = 2; y < 62; y++) {
    int16_t dy = y - cy;
    int16_t dy2 = dy * dy;
    for (int16_t x = 34; x < 94; x++) {
      int16_t dx = x - cx;
      int16_t r2 = dx * dx + dy2;

      // 1. Bold 2.5 px outer face circle (radius ~27..29 -> r^2 in [729..845]).
      if (r2 >= 729 && r2 <= 845) {
        fb_set_pixel(x, y);
      }

      // 2. Left eye: filled circle at (53, 23), radius ~3.8 (r^2 <= 15).
      int16_t ldx = x - 53;
      int16_t edy = y - 23;
      if (ldx * ldx + edy * edy <= 15) {
        fb_set_pixel(x, y);
      }

      // 3. Right eye at (75, 23): filled circle normally, cute wink when PUSH held!
      int16_t rdx = x - 75;
      if (!wink) {
        if (rdx * rdx + edy * edy <= 15) {
          fb_set_pixel(x, y);
        }
      } else {
        if (y >= 22 && y <= 24 && x >= 70 && x <= 80) {
          fb_set_pixel(x, y);
        }
      }

      // 4. Big happy smile arc in lower half (centered at (64, 28), radius ~16.5..19 -> r^2 in [272..365]).
      int16_t sdy = y - 28;
      if (sdy >= 6) {
        int16_t sr2 = dx * dx + sdy * sdy;
        if (sr2 >= 272 && sr2 <= 365) {
          fb_set_pixel(x, y);
        }
      }

      // 5. Smile corner dimples at (48, 33) and (80, 33).
      int16_t ddy = y - 33;
      int16_t dldx = x - 48;
      int16_t drdx = x - 80;
      if ((dldx * dldx + ddy * ddy <= 4) || (drdx * drdx + ddy * ddy <= 4)) {
        fb_set_pixel(x, y);
      }
    }
  }
}

int main(void) {
  jerboa_init_clock_20mhz();
  PORTC_PIN0CTRL = PORT_PULLUPEN_bm; // DISP_PUSH (SW1 on PC0)

  // Allow SSD1306 onboard 3.3V regulator & power-on reset to settle.
  delay_ms_approx(60U);

  twi0_init();
  ssd1306_init();

  bool last_wink = false;
  draw_smiley(false);
  ssd1306_flush();

  for (;;) {
    bool wink = jerboa_push_pressed();
    if (wink != last_wink) {
      delay_ms_approx(15U); // simple debounce
      if (jerboa_push_pressed() == wink) {
        last_wink = wink;
        draw_smiley(wink);
        ssd1306_flush();
      }
    }
    delay_ms_approx(10U);
  }
}
