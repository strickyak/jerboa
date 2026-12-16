package updi

import (
	"bytes"
	"encoding/hex"
	"fmt"
	"strings"
	"time"
)

// ATtiny1616 (tinyAVR 1-series) memory map and peripheral addresses.
const (
	AddrVPORTA = 0x0000
	AddrVPORTB = 0x0004
	AddrVPORTC = 0x0008

	AddrRSTCTRL      = 0x0040
	AddrRSTCTRLRSTFR = 0x0040
	RSTFR_PORF       = 0x01
	RSTFR_BORF       = 0x02
	RSTFR_UPDIRF     = 0x20

	AddrPORTA = 0x0400
	AddrPORTB = 0x0420
	AddrPORTC = 0x0440

	PortOffDIR    = 0x00
	PortOffDIRSET = 0x01
	PortOffDIRCLR = 0x02
	PortOffDIRTGL = 0x03
	PortOffOUT    = 0x04
	PortOffOUTSET = 0x05
	PortOffOUTCLR = 0x06
	PortOffOUTTGL = 0x07
	PortOffIN     = 0x08

	AddrSYSCFG      = 0x0F00
	AddrSYSCFGRevID = 0x0F01

	AddrNVMCTRL       = 0x1000
	AddrNVMCTRLCtrlA  = 0x1000
	AddrNVMCTRLStatus = 0x1002
	AddrNVMCTRLData   = 0x1006
	AddrNVMCTRLAddr   = 0x1008

	// NVMCTRL.CTRLA commands (tinyAVR 1-series)
	NVMCmdNone = 0x00
	NVMCmdWP   = 0x01 // Write Page
	NVMCmdER   = 0x02 // Erase Page
	NVMCmdERWP = 0x03 // Erase and Write Page
	NVMCmdPBC  = 0x04 // Page Buffer Clear
	NVMCmdCHER = 0x05 // Chip Erase
	NVMCmdEEER = 0x06 // EEPROM Erase
	NVMCmdWFU  = 0x07 // Write Fuse

	NVMStatusFBusy   = 1 << 0
	NVMStatusEEBusy  = 1 << 1
	NVMStatusWrError = 1 << 2

	AddrSIGROW       = 0x1100
	AddrSIGROWDevID  = 0x1100 // 3 bytes: 0x1E, 0x94, 0x21 for ATtiny1616
	AddrSIGROWSerNum = 0x1103 // 10 bytes: unique factory lot/wafer/X/Y ID
	AddrSIGROWOsc16M = 0x1118 // 2 bytes: OSCCAL16M0, OSCCAL16M1
	AddrSIGROWOsc20M = 0x111A // 2 bytes: OSCCAL20M0, OSCCAL20M1

	AddrFUSES   = 0x1280
	AddrUSERROW = 0x1300
	UserRowSize = 32

	AddrEEPROM     = 0x1400
	EEPROMSize     = 256
	EEPROMPageSize = 32

	AddrSRAM = 0x3800
	SRAMSize = 2048

	// Fixed 4-byte Third-Generation UPDI mode mailbox at SRAM base 0x3800..0x3803.
	AddrUPDIMailbox = 0x3800
	AddrUPDIReqMode = 0x3800 // uint8: 0 = idle; 1..7 = requested octal mode (cleared by MCU)
	AddrUPDICurMode = 0x3801 // uint8: 1..7 = active octal mode maintained by MCU
	AddrUPDIMagic   = 0x3802 // uint8: 0xA5 ^ modTag
	AddrUPDIModTag  = 0x3803 // uint8: Third-Gen module tag (1=VCO, 2=FILTER, ...)
	UPDIMagicBase   = 0xA5

	AddrFLASH     = 0x8000
	FlashSize     = 16384 // 16 KiB
	FlashPageSize = 64    // 256 pages * 64 B = 16 KiB
)

// Expected 3-byte signature for ATtiny1616.
var ATtiny1616Signature = [3]uint8{0x1E, 0x94, 0x21}

// ATtiny1616Fuses holds the fuse bytes at 0x1280..0x128A.
type ATtiny1616Fuses struct {
	WDTCFG  uint8 // 0x1280
	BODCFG  uint8 // 0x1281
	OSCCFG  uint8 // 0x1282 (FREQSEL bits 1:0: 0x1=16MHz, 0x2=20MHz)
	TCD0CFG uint8 // 0x1284
	SYSCFG0 uint8 // 0x1285 (RSTPINCFG bits 3:2: 0x1=UPDI)
	SYSCFG1 uint8 // 0x1286
	APPEND  uint8 // 0x1287
	BOOTEND uint8 // 0x1288
	LOCKBIT uint8 // 0x128A (0xC5 = unlocked)
}

// OscFreqDesc decodes OSCCFG.FREQSEL.
func (f ATtiny1616Fuses) OscFreqDesc() string {
	switch f.OSCCFG & 0x03 {
	case 0x01:
		return "16MHz"
	case 0x02:
		return "20MHz"
	default:
		return fmt.Sprintf("0x%02X", f.OSCCFG&0x03)
	}
}

// ResetPinDesc decodes SYSCFG0.RSTPINCFG (bits 3:2).
func (f ATtiny1616Fuses) ResetPinDesc() string {
	switch (f.SYSCFG0 >> 2) & 0x03 {
	case 0x00:
		return "GPIO"
	case 0x01:
		return "UPDI"
	case 0x02:
		return "RESET"
	default:
		return "RSVD"
	}
}

// Unlocked reports whether LOCKBIT holds the factory unlocked key 0xC5.
func (f ATtiny1616Fuses) Unlocked() bool {
	return f.LOCKBIT == 0xC5
}

// DeviceInfo summarizes an ATtiny1616 inspected over SerialUPDI.
type DeviceInfo struct {
	UPDIRev    uint8
	SIB        SIBInfo
	SysStatus  uint8
	DeviceID   [3]uint8
	DeviceName string
	RevID      uint8
	SerialNum  [10]uint8
	OscCal16M  [2]uint8
	OscCal20M  [2]uint8
	Fuses      ATtiny1616Fuses
	FlashHead  [16]uint8
	FlashBlank bool
}

// SerialHex formats the 10-byte factory unique serial number as uppercase hex.
func (d DeviceInfo) SerialHex() string {
	return strings.ToUpper(hex.EncodeToString(d.SerialNum[:]))
}

// SiliconRev returns the letter revision ('A' for 0x00, 'B' for 0x01, etc.).
func (d DeviceInfo) SiliconRev() string {
	if d.RevID < 26 {
		return fmt.Sprintf("%c (0x%02X)", 'A'+d.RevID, d.RevID)
	}
	return fmt.Sprintf("0x%02X", d.RevID)
}

// DecodeDeviceName maps 3-byte tinyAVR signatures to human-readable part names.
func DecodeDeviceName(sig [3]uint8) string {
	switch sig {
	case [3]uint8{0x1E, 0x94, 0x20}:
		return "ATtiny1617"
	case [3]uint8{0x1E, 0x94, 0x21}:
		return "ATtiny1616"
	case [3]uint8{0x1E, 0x94, 0x22}:
		return "ATtiny1614"
	case [3]uint8{0x1E, 0x93, 0x21}:
		return "ATtiny816"
	case [3]uint8{0x1E, 0x92, 0x21}:
		return "ATtiny416"
	case [3]uint8{0x1E, 0x94, 0x26}:
		return "ATtiny1626"
	default:
		return fmt.Sprintf("Unknown(0x%02X%02X%02X)", sig[0], sig[1], sig[2])
	}
}

// InspectATtiny1616 non-destructively connects to the selected target, reads
// its SIB, enters NVMProg to read SIGROW (Device ID + 10-byte unique Serial +
// Osc Cal), SYSCFG.REVID, FUSES, and checks whether Flash is blank, then cleanly
// exits NVMProg.
func (c *Client) InspectATtiny1616(fullBlankCheck bool) (DeviceInfo, error) {
	var info DeviceInfo

	rev, err := c.InitSession()
	if err != nil {
		return info, err
	}
	info.UPDIRev = rev

	sib, err := c.ReadSIB()
	if err != nil {
		return info, err
	}
	info.SIB = sib

	if err := c.EnterNVMProg(); err != nil {
		return info, err
	}
	defer func() {
		_ = c.LeaveNVMProg()
	}()

	st, err := c.LDCS(ASI_SYS_STATUS)
	if err != nil {
		return info, err
	}
	info.SysStatus = st

	// Read SIGROW 0x1100..0x111B (28 bytes) in one burst.
	sigrow, err := c.ReadBytes(AddrSIGROW, 0x1C)
	if err != nil {
		return info, fmt.Errorf("read SIGROW: %w", err)
	}
	copy(info.DeviceID[:], sigrow[0:3])
	info.DeviceName = DecodeDeviceName(info.DeviceID)
	copy(info.SerialNum[:], sigrow[3:13])
	copy(info.OscCal16M[:], sigrow[0x18:0x1A])
	copy(info.OscCal20M[:], sigrow[0x1A:0x1C])

	revID, err := c.LDS8(AddrSYSCFGRevID)
	if err != nil {
		return info, fmt.Errorf("read SYSCFG.REVID: %w", err)
	}
	info.RevID = revID

	// Read FUSES 0x1280..0x128A (11 bytes).
	fuseBytes, err := c.ReadBytes(AddrFUSES, 11)
	if err != nil {
		return info, fmt.Errorf("read FUSES: %w", err)
	}
	info.Fuses = ATtiny1616Fuses{
		WDTCFG:  fuseBytes[0],
		BODCFG:  fuseBytes[1],
		OSCCFG:  fuseBytes[2],
		TCD0CFG: fuseBytes[4],
		SYSCFG0: fuseBytes[5],
		SYSCFG1: fuseBytes[6],
		APPEND:  fuseBytes[7],
		BOOTEND: fuseBytes[8],
		LOCKBIT: fuseBytes[10],
	}

	if fullBlankCheck {
		flash, err := c.ReadBytes(AddrFLASH, FlashSize)
		if err != nil {
			return info, fmt.Errorf("read full flash: %w", err)
		}
		copy(info.FlashHead[:], flash[:16])
		info.FlashBlank = isAllFF(flash)
	} else {
		head, err := c.ReadBytes(AddrFLASH, 16)
		if err != nil {
			return info, fmt.Errorf("read flash header: %w", err)
		}
		copy(info.FlashHead[:], head)
		info.FlashBlank = isAllFF(head)
	}

	return info, nil
}

func isAllFF(b []byte) bool {
	for _, v := range b {
		if v != 0xFF {
			return false
		}
	}
	return true
}

// WaitNVMReady polls NVMCTRL.STATUS until FBUSY and EEBUSY clear.
func (c *Client) WaitNVMReady(timeout time.Duration) error {
	if timeout <= 0 {
		timeout = 500 * time.Millisecond
	}
	deadline := time.Now().Add(timeout)
	for {
		st, err := c.LDS8(AddrNVMCTRLStatus)
		if err != nil {
			return err
		}
		if (st & NVMStatusWrError) != 0 {
			return fmt.Errorf("NVMCTRL write error flag set (STATUS=0x%02X)", st)
		}
		if (st & (NVMStatusFBusy | NVMStatusEEBusy)) == 0 {
			return nil
		}
		if time.Now().After(deadline) {
			return fmt.Errorf("timeout waiting for NVMCTRL ready (STATUS=0x%02X)", st)
		}
		time.Sleep(2 * time.Millisecond)
	}
}

// ChipErase erases the entire Flash, EEPROM, and Lockbits via UPDI NVMErase key.
func (c *Client) ChipErase() error {
	if err := c.SendKey(KeyChipErase); err != nil {
		return fmt.Errorf("send NVMErase key: %w", err)
	}
	ks, err := c.LDCS(ASI_KEY_STATUS)
	if err != nil {
		return err
	}
	if (ks & KEY_STATUS_CHIPERASE) == 0 {
		return fmt.Errorf("NVMErase key not accepted (ASI_KEY_STATUS=0x%02X)", ks)
	}
	if err := c.SystemReset(); err != nil {
		return err
	}
	deadline := time.Now().Add(1 * time.Second)
	for {
		st, err := c.LDCS(ASI_SYS_STATUS)
		if err != nil {
			return err
		}
		if (st & SYS_STATUS_LOCKSTATUS) == 0 {
			return nil
		}
		if time.Now().After(deadline) {
			return fmt.Errorf("timeout waiting for chip erase (ASI_SYS_STATUS=0x%02X)", st)
		}
		time.Sleep(10 * time.Millisecond)
	}
}

// WriteFlash programs image into ATtiny1616 Flash starting at byte offset
// (0..16383, mapped to 0x8000+offset) in 64-byte pages using Erase+Write Page,
// and optionally verifies readback. Caller must have entered NVMProg mode.
func (c *Client) WriteFlash(offset uint16, image []byte, verify bool) error {
	if int(offset)+len(image) > FlashSize {
		return fmt.Errorf("image (%d bytes at +0x%04X) exceeds 16 KiB flash", len(image), offset)
	}
	if (offset % FlashPageSize) != 0 {
		return fmt.Errorf("flash write offset 0x%04X must be %d-byte page aligned", offset, FlashPageSize)
	}

	// Pad to 64-byte page multiple with 0xFF.
	paddedLen := ((len(image) + FlashPageSize - 1) / FlashPageSize) * FlashPageSize
	buf := make([]byte, paddedLen)
	for i := range buf {
		buf[i] = 0xFF
	}
	copy(buf, image)

	if err := c.WaitNVMReady(250 * time.Millisecond); err != nil {
		return err
	}
	// Clear page buffer once up front (every iteration writes a full 64-byte page).
	if err := c.STS8(AddrNVMCTRLCtrlA, NVMCmdPBC); err != nil {
		return fmt.Errorf("NVMCTRL PBC: %w", err)
	}
	if err := c.WaitNVMReady(250 * time.Millisecond); err != nil {
		return err
	}

	for pageOff := 0; pageOff < len(buf); pageOff += FlashPageSize {
		page := buf[pageOff : pageOff+FlashPageSize]
		pageAddr := uint16(AddrFLASH) + offset + uint16(pageOff)

		// Fill 64-byte page buffer in a single pipelined 16-bit RSD burst.
		if err := c.WriteWordsRSD(pageAddr, page); err != nil {
			return fmt.Errorf("load page buffer @0x%04X: %w", pageAddr, err)
		}
		// Commit with Erase & Write Page (ERWP = 0x03).
		if err := c.STS8(AddrNVMCTRLCtrlA, NVMCmdERWP); err != nil {
			return fmt.Errorf("NVMCTRL ERWP @0x%04X: %w", pageAddr, err)
		}
		if err := c.WaitNVMReady(500 * time.Millisecond); err != nil {
			return fmt.Errorf("wait ERWP @0x%04X: %w", pageAddr, err)
		}
	}

	if verify && len(image) > 0 {
		got, err := c.ReadBytes(uint16(AddrFLASH)+offset, len(image))
		if err != nil {
			return fmt.Errorf("verify read: %w", err)
		}
		if !bytes.Equal(got, image) {
			for i := range image {
				if got[i] != image[i] {
					return fmt.Errorf("verify mismatch at flash +0x%04X: wrote 0x%02X, read 0x%02X",
						int(offset)+i, image[i], got[i])
				}
			}
		}
	}
	return nil
}

// SetChannelLEDs directly drives the 5 LEDs on a jerboa-1616-four synth channel
// (X, Y, Z, or T) over UPDI volatile I/O registers WITHOUT writing to Flash:
//   - PC1 = LR (Red, active-low to +5V)
//   - PC2 = LY (Yellow, active-low to +5V)
//   - PC3 = LG (Green, active-low to +5V)
//   - PB4 = L  (White top LED, active-high to GND)
//   - PB2 = M  (White bottom LED, active-high to GND)
//
// Caller must be in NVMProg mode. Calling LeaveNVMProg resets all pins to Hi-Z.
func (c *Client) SetChannelLEDs(red, yellow, green, whiteL, whiteM bool) error {
	// PORTC: PC1..PC3 outputs; active-low LEDs -> bit=0 turns LED ON, bit=1 turns LED OFF.
	const pcMask = (1 << 1) | (1 << 2) | (1 << 3)
	pcOut := uint8(pcMask)
	if red {
		pcOut &^= (1 << 1)
	}
	if yellow {
		pcOut &^= (1 << 2)
	}
	if green {
		pcOut &^= (1 << 3)
	}
	if err := c.STS8(AddrPORTC+PortOffOUT, pcOut); err != nil {
		return err
	}
	if err := c.STS8(AddrPORTC+PortOffDIR, pcMask); err != nil {
		return err
	}

	// PORTB: PB4 (L) and PB2 (M) outputs; active-high LEDs -> bit=1 turns LED ON.
	const pbMask = (1 << 4) | (1 << 2)
	pbOut := uint8(0)
	if whiteL {
		pbOut |= (1 << 4)
	}
	if whiteM {
		pbOut |= (1 << 2)
	}
	if err := c.STS8(AddrPORTB+PortOffOUT, pbOut); err != nil {
		return err
	}
	if err := c.STS8(AddrPORTB+PortOffDIR, pbMask); err != nil {
		return err
	}
	return nil
}

// ReadPushButton reads PC0 (active-low PUSH tactile switch, pulled up to +5V
// by 47k on all five MCUs X, Y, Z, T, and D). Returns pressed=true when PC0==0.
func (c *Client) ReadPushButton() (bool, error) {
	inVal, err := c.LDS8(AddrPORTC + PortOffIN)
	if err != nil {
		return false, err
	}
	return (inVal & 0x01) == 0, nil
}

// MailboxState holds the 4-byte Third-Generation UPDI mode mailbox at 0x3800..0x3803.
type MailboxState struct {
	ReqMode uint8
	CurMode uint8
	Magic   uint8
	ModTag  uint8
}

// ValidForTag reports whether the SRAM mailbox carries a valid signature for modTag.
func (m MailboxState) ValidForTag(modTag uint8) bool {
	return modTag != 0 && m.ModTag == modTag && m.Magic == (UPDIMagicBase^modTag)
}

// ValidAny reports whether the SRAM mailbox carries a valid signature for any non-zero module tag.
func (m MailboxState) ValidAny() bool {
	return m.ModTag != 0 && m.Magic == (UPDIMagicBase^m.ModTag) && m.CurMode >= 1 && m.CurMode <= 7
}

// ParseOctalMode parses an octal digit ("1".."7") or LED shorthand ("g", "y",
// "yg", "r", "rg", "ry", "ryg") into an octal mode 1..7.
func ParseOctalMode(spec string) (uint8, error) {
	s := strings.ToLower(strings.TrimSpace(spec))
	if len(s) == 1 && s[0] >= '1' && s[0] <= '7' {
		return uint8(s[0] - '0'), nil
	}
	var m uint8
	for _, ch := range s {
		switch ch {
		case 'r':
			m |= 4
		case 'y':
			m |= 2
		case 'g':
			m |= 1
		default:
			return 0, fmt.Errorf("invalid mode %q (expected 1..7 or r/y/g combination)", spec)
		}
	}
	if m < 1 || m > 7 {
		return 0, fmt.Errorf("invalid mode %q (expected 1..7 or r/y/g combination)", spec)
	}
	return m, nil
}

// FormatLEDSpec converts an octal mode 1..7 (R=4, Y=2, G=1) into "g", "ry", etc.
func FormatLEDSpec(mode uint8) string {
	var b strings.Builder
	if (mode & 4) != 0 {
		b.WriteByte('r')
	}
	if (mode & 2) != 0 {
		b.WriteByte('y')
	}
	if (mode & 1) != 0 {
		b.WriteByte('g')
	}
	return b.String()
}

// ReadMailbox reads the 4-byte Third-Gen UPDI mailbox from SRAM 0x3800..0x3803.
func (c *Client) ReadMailbox() (MailboxState, error) {
	raw, err := c.ReadBytes(AddrUPDIMailbox, 4)
	if err != nil {
		return MailboxState{}, fmt.Errorf("read UPDI mailbox @0x3800: %w", err)
	}
	return MailboxState{
		ReqMode: raw[0],
		CurMode: raw[1],
		Magic:   raw[2],
		ModTag:  raw[3],
	}, nil
}

// SeedMailboxInNVMProg writes a desired initial octal mode (1..7) and module
// signature into SRAM 0x3800..0x3803 while in NVMProg mode (clearing sticky
// PORF/BORF flags first) so the newly flashed or reset module boots straight
// into mode.
func (c *Client) SeedMailboxInNVMProg(mode uint8, modTag uint8) error {
	if mode < 1 || mode > 7 {
		return fmt.Errorf("octal mode %d out of range 1..7", mode)
	}
	_ = c.STS8(AddrRSTCTRLRSTFR, RSTFR_PORF|RSTFR_BORF)
	payload := []byte{
		mode,
		mode,
		UPDIMagicBase ^ modTag,
		modTag,
	}
	return c.WriteBytes(AddrUPDIMailbox, payload)
}

// SwitchThirdGenMode writes octal mode (1..7) to the well-known UPDI variable
// at 0x3800 (`g_updi_mailbox.req_mode`) without touching Flash:
//   1. First attempts a zero-reset live UPDI bus poke while the CPU continues
//      running at 20 MHz, verifying that the 32 kHz loop consumes `req_mode`
//      back to 0 and updates `cur_mode == mode`.
//   2. If the target bus is gated until NVMProg unlock, falls back seamlessly
//      to seeding 0x3800..0x3803 in NVMProg and releasing reset.
func (c *Client) SwitchThirdGenMode(mode uint8, modTag uint8) (liveNoReset bool, err error) {
	if mode < 1 || mode > 7 {
		return false, fmt.Errorf("octal mode %d out of range 1..7", mode)
	}
	if _, err := c.InitSession(); err != nil {
		return false, err
	}

	// Fast path: live UPDI bus poke with zero CPU reset.
	if st, stErr := c.LDCS(ASI_SYS_STATUS); stErr == nil && (st&SYS_STATUS_LOCKSTATUS) == 0 {
		if mb, rErr := c.ReadMailbox(); rErr == nil {
			if (modTag != 0 && mb.ValidForTag(modTag)) || (modTag == 0 && mb.ValidAny()) {
				if wErr := c.STS8(AddrUPDIReqMode, mode); wErr == nil {
					time.Sleep(2 * time.Millisecond)
					if mb2, rErr2 := c.ReadMailbox(); rErr2 == nil && mb2.ReqMode == 0 && mb2.CurMode == mode {
						_ = c.STCS(CS_CTRLB, (1<<CTRLB_UPDIDIS_BIT)|(1<<CTRLB_CCDETDIS_BIT))
						return true, nil
					}
				}
			}
		}
	}

	// Fallback path: unlock system bus via NVMProg, seed mailbox, release reset.
	if _, err := c.InitSession(); err != nil {
		return false, err
	}
	if err := c.EnterNVMProg(); err != nil {
		return false, err
	}
	effTag := modTag
	if effTag == 0 {
		if mb, rErr := c.ReadMailbox(); rErr == nil && mb.ValidAny() {
			effTag = mb.ModTag
		}
	}
	var seedErr error
	if effTag != 0 {
		seedErr = c.SeedMailboxInNVMProg(mode, effTag)
	} else {
		seedErr = c.STS8(AddrUPDIReqMode, mode)
	}
	leaveErr := c.LeaveNVMProg()
	if seedErr != nil {
		return false, seedErr
	}
	if leaveErr != nil {
		return false, leaveErr
	}
	return false, nil
}
