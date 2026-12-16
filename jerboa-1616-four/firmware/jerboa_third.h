// jerboa_third.h - Shared runtime for Third-Generation jerboa-1616-four modules
// (`third/*.hex`: VCO, VCF, AMP, MISC, QUANTIZER, ARPEGGIO, TUNE, HARMONICS, FM, TRIANGLE, COMBO, POISSON).
//
// Features:
//   1. Well-known 4-byte UPDI SRAM mailbox at fixed address 0x3800..0x3803
//      (section `.updi_mailbox`, placed before `.data` and `.bss` by `avrlink`
//      so it is never zeroed on UPDI reset):
//        - 0x3800 `req_mode`: ordinarily 0; UPDI writes 1..7 to request an
//          instant mode switch. On noticing `req_mode != 0`, the module switches
//          immediately to that mode, updates its octal R/Y/G LED display and
//          `cur_mode`, and clears `req_mode = 0`. (Mode 0 is unused.)
//        - 0x3801 `cur_mode`: active octal mode (1..7) maintained by the module
//          (on boot, PUSH button step, or UPDI switch) for UPDI readback.
//        - 0x3802 `magic`:    0xA5 ^ mod_tag (distinguishes valid mailbox state
//          from random power-on SRAM contents).
//        - 0x3803 `mod_tag`:  Third-Gen module identifier (1..6).
//   2. Octal R/Y/G mode indicator (1..7 -> R=4, Y=2, G=1) driven with steady
//      continuous 10% PWM brightness (1/10 duty @ 32.0 kHz = 3.2 kHz flicker-free).
//   3. Debounced PUSH button (20 ms = 640 ticks @ 32.0 kHz) cycling through the
//      module's valid octal modes while keeping `cur_mode` synchronized.

#ifndef JERBOA_THIRD_H_
#define JERBOA_THIRD_H_

#include "jerboa1616.h"

#define JERBOA_UPDI_MAILBOX_ADDR 0x3800U
#define JERBOA_UPDI_MAGIC_BASE   0xA5U

// Third-Generation module tags (stored in g_updi_mailbox.mod_tag @ 0x3803).
enum {
  THIRD_MOD_VCO       = 1U,
  THIRD_MOD_AMP       = 2U,
  THIRD_MOD_MISC      = 3U,
  THIRD_MOD_QUANTIZER = 4U,
  THIRD_MOD_ARPEGGIO  = 5U,
  THIRD_MOD_TUNE      = 6U,
  THIRD_MOD_HARMONICS = 7U,
  THIRD_MOD_FM        = 8U,
  THIRD_MOD_TRIANGLE  = 9U,
  THIRD_MOD_COMBO     = 10U,
  THIRD_MOD_VCF       = 11U,
  THIRD_MOD_POISSON   = 12U,
};

// Reserve 4 uninitialized bytes in `.updi_mailbox` at SRAM 0x3800..0x3803.
__asm__(
    ".section .updi_mailbox,\"aw\",@nobits\n"
    ".globl g_updi_mailbox\n"
    "g_updi_mailbox:\n"
    "  .space 4\n"
    ".text\n"
);

typedef struct {
  uint8_t req_mode; // 0x3800: 0 = no request; 1..7 = requested octal mode
  uint8_t cur_mode; // 0x3801: 1..7 = current active octal mode
  uint8_t magic;    // 0x3802: 0xA5 ^ mod_tag
  uint8_t mod_tag;  // 0x3803: THIRD_MOD_*
} jerboa_updi_mailbox_t;

extern volatile jerboa_updi_mailbox_t g_updi_mailbox;

// Maps octal mode 1..7 (bit 2 = Red, bit 1 = Yellow, bit 0 = Green) to active-low
// PORTC bits 1..3 (PC1 = LR, PC2 = LY, PC3 = LG; 0 = LED ON, 1 = LED OFF).
static inline uint8_t third_octal_rgb_on_mask(uint8_t octal_mode) {
  uint8_t mask = PINS_RGB_gm;
  if ((octal_mode & 4U) != 0U) {
    mask &= (uint8_t)~PIN_LR_bm; // r (4)
  }
  if ((octal_mode & 2U) != 0U) {
    mask &= (uint8_t)~PIN_LY_bm; // y (2)
  }
  if ((octal_mode & 1U) != 0U) {
    mask &= (uint8_t)~PIN_LG_bm; // g (1)
  }
  return mask;
}

static inline bool third_mode_is_valid(uint8_t m, uint8_t valid_mask) {
  return (m >= 1U) && (m <= 7U) && (((valid_mask >> m) & 1U) != 0U);
}

// Initializes the active octal mode at startup:
//   - On a pure cold Power-On / Brown-Out boot (PORF/BORF set without UPDIRF),
//     ignores random power-on SRAM, selects default_mode, and initializes magic.
//   - After a UPDI session reset (e.g. flash+seed, Scan USB, or Visit LEDs),
//     honors any pre-seeded valid `req_mode` (or preserves `cur_mode`), and
//     clears `req_mode = 0`.
static inline uint8_t third_init_mode(uint8_t mod_tag, uint8_t default_mode, uint8_t valid_mask) {
  uint8_t expected_magic = (uint8_t)(JERBOA_UPDI_MAGIC_BASE ^ mod_tag);
  uint8_t rstfr = RSTCTRL_RSTFR;
  RSTCTRL_RSTFR = rstfr; // Write 1s to clear sticky reset flags

  uint8_t mode = default_mode;
  bool cold_power_up =
      ((rstfr & (RSTCTRL_PORF_bm | RSTCTRL_BORF_bm)) != 0U) &&
      ((rstfr & RSTCTRL_UPDIRF_bm) == 0U);

  if (!cold_power_up &&
      g_updi_mailbox.magic == expected_magic &&
      g_updi_mailbox.mod_tag == mod_tag) {
    uint8_t req = g_updi_mailbox.req_mode;
    uint8_t cur = g_updi_mailbox.cur_mode;
    if (third_mode_is_valid(req, valid_mask)) {
      mode = req;
    } else if (third_mode_is_valid(cur, valid_mask)) {
      mode = cur;
    }
  }

  g_updi_mailbox.req_mode = 0U;
  g_updi_mailbox.cur_mode = mode;
  g_updi_mailbox.mod_tag  = mod_tag;
  g_updi_mailbox.magic    = expected_magic;
  return mode;
}

// Polls `g_updi_mailbox.req_mode` (0x3800) every 32.0 kHz tick.
// When UPDI changes `req_mode` from 0 to 1..7, switches immediately to that mode
// (if valid for this module), updates `rgb_on_mask` and `cur_mode`, and clears
// `req_mode` back to 0. Returns true if the mode changed.
static inline bool third_poll_updi_mode(uint8_t *mode, uint8_t *rgb_on_mask, uint8_t valid_mask) {
  uint8_t req = g_updi_mailbox.req_mode;
  if (req == 0U) {
    return false;
  }
  g_updi_mailbox.req_mode = 0U;
  if (!third_mode_is_valid(req, valid_mask)) {
    return false;
  }
  *mode = req;
  *rgb_on_mask = third_octal_rgb_on_mask(req);
  g_updi_mailbox.cur_mode = req;
  return true;
}

// Drives steady continuous R/Y/G octal LED display at 10% PWM duty cycle
// (1 tick ON out of every 10 @ 32.0 kHz = 3.2 kHz flicker-free).
static inline void third_tick_rgb_pwm10(uint8_t *pwm_phase, uint8_t rgb_on_mask) {
  uint8_t p = *pwm_phase;
  if (p == 0U) {
    VPORTC_OUT = (VPORTC_OUT & (uint8_t)~PINS_RGB_gm) | rgb_on_mask;
  } else if (p == 1U) {
    VPORTC_OUT |= PINS_RGB_gm;
  }
  p++;
  if (p >= 10U) {
    p = 0U;
  }
  *pwm_phase = p;
}

// Steps to the next valid octal mode in `order[0..count-1]` on debounced PUSH
// press (20 ms = 640 ticks @ 32.0 kHz) and updates `g_updi_mailbox.cur_mode`.
// Returns true if the mode advanced.
static inline bool third_poll_push_mode(
    uint8_t *mode,
    uint8_t *rgb_on_mask,
    bool *btn_stable,
    uint16_t *debounce_cnt,
    const uint8_t *order,
    uint8_t count) {
  bool raw = jerboa_push_pressed();
  if (raw == *btn_stable) {
    *debounce_cnt = 0U;
    return false;
  }
  uint16_t cnt = (uint16_t)(*debounce_cnt + 1U);
  if (cnt < 640U) {
    *debounce_cnt = cnt;
    return false;
  }
  *debounce_cnt = 0U;
  *btn_stable = raw;
  if (!raw) {
    return false;
  }

  uint8_t cur = *mode;
  uint8_t next = order[0];
  for (uint8_t i = 0U; i < count; i++) {
    if (order[i] == cur) {
      next = (i + 1U < count) ? order[i + 1U] : order[0];
      break;
    }
  }
  *mode = next;
  *rgb_on_mask = third_octal_rgb_on_mask(next);
  g_updi_mailbox.cur_mode = next;
  return true;
}

// ---------------------------------------------------------------------------
// Universal Third-Gen VCO / LFO Sub-Octave Gate on Input C (> 2.50 V => /2):
//   Against internal VREF = +4.34 V:
//     - 10-bit ADC0: (2.50 / 4.34) * 1023 = 589.29 counts (+/-3 count hysteresis)
//     -  8-bit ADC0: (2.50 / 4.34) *  255 = 146.89 counts (+/-1.5 count hysteresis)
// ---------------------------------------------------------------------------
#define THIRD_C_SUBOCT_MID10 589U
#define THIRD_C_SUBOCT_HI10  592U // >= 2.511 V -> halve VCO/LFO frequency (-1 octave)
#define THIRD_C_SUBOCT_LO10  586U // <= 2.486 V -> normal VCO/LFO frequency

#define THIRD_C_SUBOCT_MID8  147U
#define THIRD_C_SUBOCT_HI8   148U // >= 2.519 V -> halve VCO/LFO frequency (-1 octave)
#define THIRD_C_SUBOCT_LO8   145U // <= 2.468 V -> normal VCO/LFO frequency

static inline bool third_update_c_suboct10(uint16_t adc_c10, bool prev_halve) {
  if (prev_halve) {
    return (adc_c10 > THIRD_C_SUBOCT_LO10);
  }
  return (adc_c10 >= THIRD_C_SUBOCT_HI10);
}

static inline bool third_update_c_suboct8(uint8_t adc_c8, bool prev_halve) {
  if (prev_halve) {
    return (adc_c8 > THIRD_C_SUBOCT_LO8);
  }
  return (adc_c8 >= THIRD_C_SUBOCT_HI8);
}

#endif // JERBOA_THIRD_H_
