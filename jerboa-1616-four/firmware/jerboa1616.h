// jerboa1616.h - Bare-metal hardware definitions & startup runtime for
// jerboa-1616-four voice channels (X, Y, Z, T) on ATtiny1616-MNR.
//
// Compiles freestanding with:
//   clang --target=avr -mmcu=attiny1616 -Os -ffreestanding -nostdlib -c ...
// and links to Intel HEX via:
//   go run ./cmd/avrlink -in <mod.o> -out <mod.hex>

#ifndef JERBOA1616_H_
#define JERBOA1616_H_

#include <stdbool.h>
#include <stdint.h>

#define MMIO8(addr)  (*(volatile uint8_t *)(addr))
#define MMIO16(addr) (*(volatile uint16_t *)(addr))

// ---------------------------------------------------------------------------
// Virtual Ports (single-cycle IN/OUT/SBI/CBI in I/O space 0x0000..0x000B)
// ---------------------------------------------------------------------------
#define VPORTA_DIR      MMIO8(0x0000)
#define VPORTA_OUT      MMIO8(0x0001)
#define VPORTA_IN       MMIO8(0x0002)
#define VPORTA_INTFLAGS MMIO8(0x0003)

#define VPORTB_DIR      MMIO8(0x0004)
#define VPORTB_OUT      MMIO8(0x0005)
#define VPORTB_IN       MMIO8(0x0006)
#define VPORTB_INTFLAGS MMIO8(0x0007)

#define VPORTC_DIR      MMIO8(0x0008)
#define VPORTC_OUT      MMIO8(0x0009)
#define VPORTC_IN       MMIO8(0x000A)
#define VPORTC_INTFLAGS MMIO8(0x000B)

// ---------------------------------------------------------------------------
// CPU & Clock Controller (20 MHz internal oscillator)
// ---------------------------------------------------------------------------
#define CPU_CCP            MMIO8(0x0034)
#define CCP_IOREG_gc       0xD8

#define CLKCTRL_MCLKCTRLA  MMIO8(0x0060)
#define CLKCTRL_MCLKCTRLB  MMIO8(0x0061)

// ---------------------------------------------------------------------------
// Reset Controller (RSTCTRL @ 0x0040)
// ---------------------------------------------------------------------------
#define RSTCTRL_RSTFR      MMIO8(0x0040)
#define RSTCTRL_PORF_bm    0x01 // Power-On Reset flag (write 1 to clear)
#define RSTCTRL_BORF_bm    0x02 // Brown-Out Reset flag (write 1 to clear)
#define RSTCTRL_UPDIRF_bm  0x20 // UPDI Reset flag (write 1 to clear)

// ---------------------------------------------------------------------------
// Voltage Reference (VREF @ 0x00A0)
//   0x00=0.55V, 0x01=1.1V, 0x02=2.5V, 0x03=4.34V, 0x04=1.5V
// ---------------------------------------------------------------------------
#define VREF_CTRLA              MMIO8(0x00A0)
#define VREF_CTRLB              MMIO8(0x00A1)
#define VREF_ADC0REFSEL_4V34_gc 0x30
#define VREF_DAC0REFSEL_4V34_gc 0x03
#define VREF_DAC0REFEN_bm       0x01
#define VREF_ADC0REFEN_bm       0x02

// ---------------------------------------------------------------------------
// Port Multiplexer (PORTMUX @ 0x0200)
// ---------------------------------------------------------------------------
#define PORTMUX_CTRLA     MMIO8(0x0200)
#define PORTMUX_CTRLB     MMIO8(0x0201)
#define PORTMUX_CTRLC     MMIO8(0x0202)
#define PORTMUX_CTRLD     MMIO8(0x0203)

#define PORTMUX_USART0_bm 0x01 // 0: TXD=PB2(M), RXD=PB3 | 1: TXD=PA1(C), RXD=PA2
#define PORTMUX_TCA02_bm  0x04 // 0: WO2=PB2(M)          | 1: WO2=PB5(G)

// ---------------------------------------------------------------------------
// Port Configuration (PORTA=0x0400, PORTB=0x0420, PORTC=0x0440)
// ---------------------------------------------------------------------------
#define PORTA_DIR       MMIO8(0x0400)
#define PORTA_OUT       MMIO8(0x0404)
#define PORTA_IN        MMIO8(0x0408)
#define PORTA_PIN1CTRL  MMIO8(0x0411) // PA1 = C
#define PORTA_PIN4CTRL  MMIO8(0x0414) // PA4 = B
#define PORTA_PIN5CTRL  MMIO8(0x0415) // PA5 = K
#define PORTA_PIN6CTRL  MMIO8(0x0416) // PA6 = F (DAC0 OUT)
#define PORTA_PIN7CTRL  MMIO8(0x0417) // PA7 = A

#define PORTB_DIR       MMIO8(0x0420)
#define PORTB_OUT       MMIO8(0x0424)
#define PORTB_IN        MMIO8(0x0428)
#define PORTB_PIN2CTRL  MMIO8(0x0432) // PB2 = M
#define PORTB_PIN4CTRL  MMIO8(0x0434) // PB4 = L
#define PORTB_PIN5CTRL  MMIO8(0x0435) // PB5 = G

#define PORTC_DIR       MMIO8(0x0440)
#define PORTC_OUT       MMIO8(0x0444)
#define PORTC_IN        MMIO8(0x0448)
#define PORTC_PIN0CTRL  MMIO8(0x0450) // PC0 = PUSH
#define PORTC_PIN1CTRL  MMIO8(0x0451) // PC1 = LR (Red, active-low)
#define PORTC_PIN2CTRL  MMIO8(0x0452) // PC2 = LY (Yellow, active-low)
#define PORTC_PIN3CTRL  MMIO8(0x0453) // PC3 = LG (Green, active-low)

#define PORT_PULLUPEN_bm          0x08
#define PORT_INVEN_bm             0x80
#define PORT_ISC_INPUT_DISABLE_gc 0x04

// ---------------------------------------------------------------------------
// ADC0 (@ 0x0600)
// ---------------------------------------------------------------------------
#define ADC0_CTRLA      MMIO8(0x0600)
#define ADC0_CTRLB      MMIO8(0x0601)
#define ADC0_CTRLC      MMIO8(0x0602)
#define ADC0_CTRLD      MMIO8(0x0603)
#define ADC0_SAMPCTRL   MMIO8(0x0605)
#define ADC0_MUXPOS     MMIO8(0x0606)
#define ADC0_COMMAND    MMIO8(0x0608)
#define ADC0_INTCTRL    MMIO8(0x060A)
#define ADC0_INTFLAGS   MMIO8(0x060B)
#define ADC0_RESL       MMIO8(0x0610)
#define ADC0_RESH       MMIO8(0x0611)

#define ADC_ENABLE_bm         0x01
#define ADC_FREERUN_bm        0x02
#define ADC_RESSEL_10BIT_gc   0x00
#define ADC_RESSEL_8BIT_gc    0x04

#define ADC_SAMPCAP_bm        0x40
#define ADC_REFSEL_INTREF_gc  0x00
#define ADC_REFSEL_VDDREF_gc  0x10
#define ADC_PRESC_DIV16_gc    0x03 // 20 MHz / 16 = 1.25 MHz ADC clock

#define ADC_STCONV_bm         0x01
#define ADC_RESRDY_bm         0x01

// jerboa-1616-four voice channel ADC0 MUXPOS assignments:
#define JERBOA_AIN_C  1 // PA1
#define JERBOA_AIN_B  4 // PA4
#define JERBOA_AIN_K  5 // PA5 (Potentiometer + top patch input K)
#define JERBOA_AIN_A  7 // PA7

// ---------------------------------------------------------------------------
// DAC0 (@ 0x06A0) -> fixed output on PA6 (net F -> MCP6002 Unit A -> 330R -> F1)
// ---------------------------------------------------------------------------
#define DAC0_CTRLA      MMIO8(0x06A0)
#define DAC0_DATA       MMIO8(0x06A1)

#define DAC_ENABLE_bm   0x01
#define DAC_OUTEN_bm    0x40

// ---------------------------------------------------------------------------
// USART0 (@ 0x0800) Hardware UART (default TXD=PB2 [M]; alt TXD=PA1 [C])
// ---------------------------------------------------------------------------
#define USART0_RXDATAL MMIO8(0x0800)
#define USART0_RXDATAH MMIO8(0x0801)
#define USART0_TXDATAL MMIO8(0x0802)
#define USART0_TXDATAH MMIO8(0x0803)
#define USART0_STATUS  MMIO8(0x0804)
#define USART0_CTRLA   MMIO8(0x0805)
#define USART0_CTRLB   MMIO8(0x0806)
#define USART0_CTRLC   MMIO8(0x0807)
#define USART0_BAUD    MMIO16(0x0808)
#define USART0_BAUDL   MMIO8(0x0808)
#define USART0_BAUDH   MMIO8(0x0809)

#define USART_RXCIF_bm       0x80
#define USART_TXCIF_bm       0x40
#define USART_DREIF_bm       0x20
#define USART_RXDATAH_BUFOVF_bm 0x40
#define USART_FERR_bm        0x04
#define USART_PERR_bm        0x02

#define USART_LBME_bm        0x08 // Loop-back / One-Wire mode (connects TXD pin to internal RX)
#define USART_RXEN_bm        0x80
#define USART_TXEN_bm        0x40
#define USART_ODME_bm        0x08 // Open-Drain Mode Enable on TXD pin
#define USART_SBMODE_bm      0x08 // 0 = 1 stop bit, 1 = 2 stop bits (8N2)
#define USART_CHSIZE_8BIT_gc 0x03

// ---------------------------------------------------------------------------
// TWI0 (@ 0x0810) Hardware I2C Master (default pins: PB0 = SCL, PB1 = SDA)
// ---------------------------------------------------------------------------
#define TWI0_CTRLA      MMIO8(0x0810)
#define TWI0_DBGCTRL    MMIO8(0x0812)
#define TWI0_MCTRLA     MMIO8(0x0813)
#define TWI0_MCTRLB     MMIO8(0x0814)
#define TWI0_MSTATUS    MMIO8(0x0815)
#define TWI0_MBAUD      MMIO8(0x0816)
#define TWI0_MADDR      MMIO8(0x0817)
#define TWI0_MDATA      MMIO8(0x0818)

#define PORTB_PIN0CTRL  MMIO8(0x0430) // PB0 = OLED_SCL
#define PORTB_PIN1CTRL  MMIO8(0x0431) // PB1 = OLED_SDA

#define TWI_ENABLE_bm         0x01
#define TWI_FLUSH_bm          0x08
#define TWI_MCMD_RECVTRANS_gc 0x02
#define TWI_MCMD_STOP_gc      0x03

#define TWI_RIF_bm            0x80
#define TWI_WIF_bm            0x40
#define TWI_CLKHOLD_bm        0x20
#define TWI_RXACK_bm          0x10
#define TWI_ARBLOST_bm        0x08
#define TWI_BUSERR_bm         0x04
#define TWI_BUSSTATE_gm       0x03
#define TWI_BUSSTATE_IDLE_gc  0x01

// ---------------------------------------------------------------------------
// TCB0 (@ 0x0A40) 16-bit Periodic Timer
// ---------------------------------------------------------------------------
#define TCB0_CTRLA      MMIO8(0x0A40)
#define TCB0_CTRLB      MMIO8(0x0A41)
#define TCB0_INTCTRL    MMIO8(0x0A45)
#define TCB0_INTFLAGS   MMIO8(0x0A46)
#define TCB0_CNTL       MMIO8(0x0A4A)
#define TCB0_CNTH       MMIO8(0x0A4B)
#define TCB0_CCMPL      MMIO8(0x0A4C)
#define TCB0_CCMPH      MMIO8(0x0A4D)

#define TCB_ENABLE_bm          0x01
#define TCB_CLKSEL_CLKDIV1_gc  0x00
#define TCB_CNTMODE_INT_gc     0x00
#define TCB_CAPT_bm            0x01

// ---------------------------------------------------------------------------
// Board Pin Bitmasks
// ---------------------------------------------------------------------------
#define PIN_L_bm     (1U << 4) // PB4: Output L + White LED L (active-high)
#define PIN_M_bm     (1U << 2) // PB2: Output M + White LED M (active-high)
#define PIN_PUSH_bm  (1U << 0) // PC0: Tactile pushbutton PUSH (active-low)
#define PIN_LR_bm    (1U << 1) // PC1: Red LED (active-low)
#define PIN_LY_bm    (1U << 2) // PC2: Yellow LED (active-low)
#define PIN_LG_bm    (1U << 3) // PC3: Green LED (active-low)
#define PINS_RGB_gm  (PIN_LR_bm | PIN_LY_bm | PIN_LG_bm)

// ---------------------------------------------------------------------------
// Startup Vector Table & C Runtime Init (ATtiny1616 has 30 vectors: 0..29)
// ---------------------------------------------------------------------------
__asm__(
    ".section .vectors,\"ax\",@progbits\n"
    ".globl __vectors\n"
    "__vectors:\n"
    "  rjmp __reset_entry\n"   // 0: RESET
    "  rjmp __bad_interrupt\n" // 1: CRCSCAN_NMI
    "  rjmp __bad_interrupt\n" // 2: BOD_VLM
    "  rjmp __bad_interrupt\n" // 3: PORTA_PORT
    "  rjmp __bad_interrupt\n" // 4: PORTB_PORT
    "  rjmp __bad_interrupt\n" // 5: PORTC_PORT
    "  rjmp __bad_interrupt\n" // 6: RTC_CNT
    "  rjmp __bad_interrupt\n" // 7: RTC_PIT
    "  rjmp __bad_interrupt\n" // 8: TCA0_LUNF / OVF
    "  rjmp __bad_interrupt\n" // 9: TCA0_HUNF
    "  rjmp __bad_interrupt\n" // 10: TCA0_CMP0
    "  rjmp __bad_interrupt\n" // 11: TCA0_CMP1
    "  rjmp __bad_interrupt\n" // 12: TCA0_CMP2
    "  rjmp __bad_interrupt\n" // 13: TCB0_INT
    "  rjmp __bad_interrupt\n" // 14: TCB1_INT
    "  rjmp __bad_interrupt\n" // 15: TCD0_OVF
    "  rjmp __bad_interrupt\n" // 16: TCD0_TRIG
    "  rjmp __bad_interrupt\n" // 17: AC0_AC
    "  rjmp __bad_interrupt\n" // 18: ADC0_RESRDY
    "  rjmp __bad_interrupt\n" // 19: ADC0_WCOMP
    "  rjmp __bad_interrupt\n" // 20: TWI0_TWIS
    "  rjmp __bad_interrupt\n" // 21: TWI0_TWIM
    "  rjmp __bad_interrupt\n" // 22: SPI0_INT
    "  rjmp __bad_interrupt\n" // 23: USART0_RXC
    "  rjmp __bad_interrupt\n" // 24: USART0_DRE
    "  rjmp __bad_interrupt\n" // 25: USART0_TXC
    "  rjmp __bad_interrupt\n" // 26: NVMCTRL_EE
    "  rjmp __bad_interrupt\n" // 27: AC1_AC
    "  rjmp __bad_interrupt\n" // 28: AC2_AC
    "  rjmp __bad_interrupt\n" // 29: ADC1_RESRDY
    "\n"
    ".section .text,\"ax\",@progbits\n"
    ".globl __reset_entry\n"
    "__reset_entry:\n"
    "  cli\n"
    "  eor r1, r1\n"
    "  out 0x3f, r1\n"         // SREG = 0
    "  ldi r28, lo8(__stack)\n"
    "  ldi r29, hi8(__stack)\n"
    "  out 0x3e, r29\n"        // SPH
    "  out 0x3d, r28\n"        // SPL
    // Copy .data from mapped Flash (__data_load_start) to SRAM (__data_start..__data_end)
    "  ldi r30, lo8(__data_load_start)\n"
    "  ldi r31, hi8(__data_load_start)\n"
    "  ldi r26, lo8(__data_start)\n"
    "  ldi r27, hi8(__data_start)\n"
    "  ldi r24, lo8(__data_end)\n"
    "  ldi r25, hi8(__data_end)\n"
    // Switch CLK_CPU & CLK_PER from 20MHz/6 (3.33 MHz) to full 20 MHz right away
    // (6 cycles have elapsed since writing SPL, so SPL's 4-cycle CCP lockout is over).
    "  ldi r18, 0xd8\n"
    "  out 0x34, r18\n"
    "  sts 0x0061, r1\n"
    ".Lcopy_data_chk:\n"
    "  cp  r26, r24\n"
    "  cpc r27, r25\n"
    "  breq .Lclear_bss_init\n"
    "  ld  r0, Z+\n"
    "  st  X+, r0\n"
    "  rjmp .Lcopy_data_chk\n"
    // Zero .bss (__bss_start..__bss_end)
    ".Lclear_bss_init:\n"
    "  ldi r26, lo8(__bss_start)\n"
    "  ldi r27, hi8(__bss_start)\n"
    "  ldi r24, lo8(__bss_end)\n"
    "  ldi r25, hi8(__bss_end)\n"
    ".Lclear_bss_chk:\n"
    "  cp  r26, r24\n"
    "  cpc r27, r25\n"
    "  breq .Lcall_main\n"
    "  st  X+, r1\n"
    "  rjmp .Lclear_bss_chk\n"
    ".Lcall_main:\n"
    "  rcall main\n"
    "__bad_interrupt:\n"
    ".Lhalt:\n"
    "  rjmp .Lhalt\n"
);

// ---------------------------------------------------------------------------
// Inline Hardware Helpers
// ---------------------------------------------------------------------------

static inline void jerboa_init_clock_20mhz(void) {
  // Disable default /6 main clock prescaler -> full 20 MHz CLK_CPU & CLK_PER.
  // On AVRxt (ATtiny1616), writing CPU.SPL (0x3D) — which clang emits at the end
  // of main()'s stack-frame prologue right before this call — activates the CPU's
  // 4-cycle CCP/interrupt protection timer, causing any write to CPU.CCP (0x34)
  // within those 4 cycles to be ignored by hardware. Four NOPs guarantee any
  // preceding SPL write window has expired before unlocking CPU.CCP.
  __asm__ volatile(
      "nop\n\t"
      "nop\n\t"
      "nop\n\t"
      "nop\n\t"
      "out %[ccp], %[key]\n\t"
      "sts %[mclk], __zero_reg__\n\t"
      :
      : [ccp] "I"(0x34), [key] "r"((uint8_t)CCP_IOREG_gc), [mclk] "i"(0x0061)
      : "memory"
  );
}

static inline void jerboa_delay_cycles_approx(uint16_t loops) {
  __asm__ volatile(
      "1: sbiw %0, 1\n\t"
      "   brne 1b\n\t"
      : "+w"(loops)
  );
}

static inline void jerboa_set_rgb_leds(bool red, bool yellow, bool green) {
  // Active-low LEDs on PC1 (Red), PC2 (Yellow), PC3 (Green): 0 = ON, 1 = OFF.
  uint8_t mask = PINS_RGB_gm;
  if (red)    mask &= (uint8_t)~PIN_LR_bm;
  if (yellow) mask &= (uint8_t)~PIN_LY_bm;
  if (green)  mask &= (uint8_t)~PIN_LG_bm;
  VPORTC_OUT = (VPORTC_OUT & (uint8_t)~PINS_RGB_gm) | mask;
}

// Drives the active-low Green status LED (PC3) at 10% PWM duty cycle
// (1 tick ON out of 10 @ 32 kHz = 3.2 kHz flicker-free) for single/*.hex modules.
static inline void jerboa_tick_single_green_led(uint8_t *pwm_phase) {
  uint8_t p = *pwm_phase;
  if (p == 0U) {
    VPORTC_OUT = (VPORTC_OUT & (uint8_t)~PINS_RGB_gm) | (PIN_LR_bm | PIN_LY_bm);
  } else if (p == 1U) {
    VPORTC_OUT |= PINS_RGB_gm;
  }
  p++;
  if (p >= 10U) {
    p = 0U;
  }
  *pwm_phase = p;
}

static inline void jerboa_set_out_l(bool high) {
  if (high) {
    VPORTB_OUT |= PIN_L_bm;
  } else {
    VPORTB_OUT &= (uint8_t)~PIN_L_bm;
  }
}

static inline void jerboa_set_out_m(bool high) {
  if (high) {
    VPORTB_OUT |= PIN_M_bm;
  } else {
    VPORTB_OUT &= (uint8_t)~PIN_M_bm;
  }
}

static inline void jerboa_set_dac_f(uint8_t val) {
  DAC0_DATA = val;
}

static inline bool jerboa_push_pressed(void) {
  return (VPORTC_IN & PIN_PUSH_bm) == 0;
}

static inline uint16_t jerboa_adc_read_res10(void) {
  // Read low byte first to latch high byte in ADC0.TEMP; reading RESH also clears RESRDY.
  uint8_t lo = ADC0_RESL;
  uint8_t hi = ADC0_RESH;
  return (uint16_t)lo | ((uint16_t)hi << 8);
}

static inline uint16_t jerboa_adc_blocking_read10(uint8_t muxpos) {
  ADC0_MUXPOS = muxpos;
  ADC0_INTFLAGS = ADC_RESRDY_bm;
  ADC0_COMMAND = ADC_STCONV_bm;
  while ((ADC0_INTFLAGS & ADC_RESRDY_bm) == 0) {
  }
  return jerboa_adc_read_res10();
}

#endif // JERBOA1616_H_
