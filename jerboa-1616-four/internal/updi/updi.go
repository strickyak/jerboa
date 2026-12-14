// Package updi implements Microchip's single-wire SerialUPDI protocol
// (physical, data-link, and NVM programming layers) for tinyAVR 1-series
// microcontrollers such as the ATtiny1616.
package updi

import (
	"bytes"
	"errors"
	"fmt"
	"strings"
	"time"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/serial"
)

// UPDI wire and instruction constants.
const (
	SYNCH = 0x55
	ACK   = 0x40

	// Core instruction opcodes
	opLDS    = 0x00
	opLD     = 0x20
	opSTS    = 0x40
	opST     = 0x60
	opLDCS   = 0x80
	opREPEAT = 0xA0
	opSTCS   = 0xC0
	opKEY    = 0xE0

	// Address & data size modifiers
	addr8  = 0x00
	addr16 = 0x04
	data8  = 0x00
	data16 = 0x01

	// Pointer modes for LD / ST
	ptrDeref    = 0x00 // *(ptr)
	ptrInc      = 0x04 // *(ptr++)
	ptrRegister = 0x08 // ptr itself

	// KEY instruction modifiers
	key64Bit      = 0x00
	keySIB        = 0x04
	sibSize16Byte = 0x01

	// UPDI Control / Status & ASI register offsets (0x00..0x0B)
	CS_STATUSA     = 0x00
	CS_STATUSB     = 0x01
	CS_CTRLA       = 0x02
	CS_CTRLB       = 0x03
	ASI_KEY_STATUS = 0x07
	ASI_RESET_REQ  = 0x08
	ASI_CTRLA      = 0x09
	ASI_SYS_CTRLA  = 0x0A
	ASI_SYS_STATUS = 0x0B

	// Bit definitions
	CTRLA_RSD_BIT      = 3 // Response Signature Disable (suppresses ACK for fast block writes)
	CTRLA_IBDLY_BIT    = 7 // Inter-byte delay enable
	CTRLB_UPDIDIS_BIT  = 2 // Disable UPDI session until next BREAK
	CTRLB_CCDETDIS_BIT = 3 // Disable collision/contention detection

	KEY_STATUS_CHIPERASE = 1 << 3
	KEY_STATUS_NVMPROG   = 1 << 4
	KEY_STATUS_UROWWRITE = 1 << 5

	RESET_REQ_VALUE = 0x59 // Magic value to assert UPDI system reset
	RESET_REQ_CLEAR = 0x00 // Release UPDI system reset

	SYS_STATUS_LOCKSTATUS = 1 << 0
	SYS_STATUS_UROWPROG   = 1 << 2
	SYS_STATUS_NVMPROG    = 1 << 3
	SYS_STATUS_INSLEEP    = 1 << 4
	SYS_STATUS_RSTSYS     = 1 << 5

	// 64-bit ASCII activation keys (transmitted LSB-first on the wire)
	KeyNVMProg   = "NVMProg "
	KeyChipErase = "NVMErase"
	KeyUROWWrite = "NVMUs&te"
)

// SIBInfo holds the decoded 16-byte System Information Block returned by UPDI.
type SIBInfo struct {
	Raw        [16]byte
	String     string
	Family     string
	NVMVersion string
	OCDVersion string
	Extra      string
}

// Client manages a SerialUPDI session over a single-wire TX+4.7k+RX UART link.
type Client struct {
	Port     serial.Port
	BaudRate uint
}

// NewClient constructs a UPDI Client on an already-open serial.Port.
func NewClient(port serial.Port, baudRate uint) *Client {
	if baudRate == 0 {
		baudRate = 230400
	}
	return &Client{
		Port:     port,
		BaudRate: baudRate,
	}
}

// DefaultSerialOptions returns the 8E2 (8 data bits, Even parity, 2 stop bits)
// serial configuration required by Microchip's UPDI physical layer.
func DefaultSerialOptions(portName string, baudRate uint) serial.OpenOptions {
	if baudRate == 0 {
		baudRate = 230400
	}
	return serial.OpenOptions{
		PortName:              portName,
		BaudRate:              baudRate,
		DataBits:              8,
		StopBits:              2,
		ParityMode:            serial.PARITY_EVEN,
		InterCharacterTimeout: 200,
		MinimumReadSize:       0,
	}
}

// drain flushes OS buffers and consumes any lingering RX bytes on the wire.
func (c *Client) drain() {
	_ = c.Port.Flush()
	_ = c.Port.SetReadTimeout(15 * time.Millisecond)
	var scrap [64]byte
	for i := 0; i < 4; i++ {
		n, err := c.Port.Read(scrap[:])
		if n == 0 || err != nil {
			break
		}
	}
	_ = c.Port.SetReadTimeout(200 * time.Millisecond)
}

// readExact reads len(buf) bytes within timeout, returning serial.ErrTimeout if
// fewer bytes arrive before the deadline.
func (c *Client) readExact(buf []byte, timeout time.Duration) error {
	if len(buf) == 0 {
		return nil
	}
	if timeout <= 0 {
		timeout = 250 * time.Millisecond
	}
	_ = c.Port.SetReadTimeout(timeout)
	deadline := time.Now().Add(timeout)
	got := 0
	for got < len(buf) {
		rem := time.Until(deadline)
		if rem <= 0 {
			return fmt.Errorf("%w (got %d/%d bytes)", serial.ErrTimeout, got, len(buf))
		}
		n, err := c.Port.Read(buf[got:])
		if n > 0 {
			got += n
			continue
		}
		if err != nil {
			if errors.Is(err, serial.ErrTimeout) {
				if time.Now().After(deadline) {
					return fmt.Errorf("%w (got %d/%d bytes)", serial.ErrTimeout, got, len(buf))
				}
				continue
			}
			return err
		}
	}
	return nil
}

// txRx transmits tx, consumes and verifies the single-wire echo across R4 (4.7k),
// and then reads rxLen bytes sent back by the UPDI target.
func (c *Client) txRx(tx []byte, rxLen int, timeout time.Duration) ([]byte, error) {
	if len(tx) > 0 {
		written := 0
		for written < len(tx) {
			n, err := c.Port.Write(tx[written:])
			if err != nil {
				return nil, fmt.Errorf("updi write: %w", err)
			}
			written += n
		}

		echo := make([]byte, len(tx))
		if err := c.readExact(echo, timeout); err != nil {
			return nil, fmt.Errorf("updi 1-wire echo read (tx=% X): %w", tx, err)
		}
		if !bytes.Equal(echo, tx) {
			return nil, fmt.Errorf("updi 1-wire echo mismatch: sent [% X], echoed [% X]", tx, echo)
		}
	}

	if rxLen == 0 {
		return nil, nil
	}
	rx := make([]byte, rxLen)
	if err := c.readExact(rx, timeout); err != nil {
		return nil, err
	}
	return rx, nil
}

// CheckLoopback verifies that CH340K TXD -> 4.7k (R4) -> UPDI_COM -> RXD echoes
// cleanly. Works even when the 74HC4051 mux is set to TargetIdle.
func (c *Client) CheckLoopback() error {
	c.drain()
	_, err := c.txRx([]byte{SYNCH}, 0, 150*time.Millisecond)
	return err
}

// SendDoubleBreak transmits two >25 ms UPDI BREAK pulses using 300-baud 0x00
// frames (start + 8 zero bits + even parity 0 = 33.3 ms LOW + 2 stop bits HIGH),
// waiting for the echoed 0x00 bytes so USB TX completion is guaranteed before
// restoring c.BaudRate.
func (c *Client) SendDoubleBreak() error {
	if err := c.Port.SetBaudRate(300); err != nil {
		// Fallback to driver break ioctl if 300 baud is rejected.
		for i := 0; i < 2; i++ {
			if berr := c.Port.SetBreak(true); berr != nil {
				return fmt.Errorf("set 300 baud (%v) and SetBreak (%w) both failed", err, berr)
			}
			time.Sleep(28 * time.Millisecond)
			if berr := c.Port.SetBreak(false); berr != nil {
				return berr
			}
			time.Sleep(5 * time.Millisecond)
		}
		c.drain()
		return nil
	}

	_ = c.Port.Flush()
	var echo [1]byte
	for i := 0; i < 2; i++ {
		if _, err := c.Port.Write([]byte{0x00}); err != nil {
			_ = c.Port.SetBaudRate(c.BaudRate)
			return fmt.Errorf("updi break #%d write: %w", i+1, err)
		}
		// Reading the echoed 0x00 proves the 33.3 ms low pulse finished on the wire.
		_ = c.readExact(echo[:], 250*time.Millisecond)
		time.Sleep(4 * time.Millisecond)
	}

	if err := c.Port.SetBaudRate(c.BaudRate); err != nil {
		return fmt.Errorf("restore baud %d: %w", c.BaudRate, err)
	}
	time.Sleep(2 * time.Millisecond)
	c.drain()
	return nil
}

// LDCS reads a UPDI Control/Status or ASI register (0x00..0x0F).
func (c *Client) LDCS(reg uint8) (uint8, error) {
	rx, err := c.txRx([]byte{SYNCH, opLDCS | (reg & 0x0F)}, 1, 200*time.Millisecond)
	if err != nil {
		return 0, fmt.Errorf("LDCS(0x%02X): %w", reg, err)
	}
	return rx[0], nil
}

// STCS writes a UPDI Control/Status or ASI register (0x00..0x0F).
func (c *Client) STCS(reg uint8, val uint8) error {
	_, err := c.txRx([]byte{SYNCH, opSTCS | (reg & 0x0F), val}, 0, 200*time.Millisecond)
	if err != nil {
		return fmt.Errorf("STCS(0x%02X, 0x%02X): %w", reg, val, err)
	}
	return nil
}

// InitSession synchronizes UPDI on the currently selected mux target via a
// double-break handshake, disables 1-wire contention fault latching, enables
// inter-byte guard delay, and returns the UPDI revision from CS_STATUSA.
func (c *Client) InitSession() (uint8, error) {
	var lastErr error
	for attempt := 0; attempt < 2; attempt++ {
		if err := c.SendDoubleBreak(); err != nil {
			return 0, err
		}
		if err := c.STCS(CS_CTRLB, 1<<CTRLB_CCDETDIS_BIT); err != nil {
			lastErr = err
			continue
		}
		if err := c.STCS(CS_CTRLA, 1<<CTRLA_IBDLY_BIT); err != nil {
			lastErr = err
			continue
		}
		statusA, err := c.LDCS(CS_STATUSA)
		if err != nil {
			lastErr = err
			continue
		}
		rev := statusA >> 4
		if rev == 0 {
			lastErr = fmt.Errorf("CS_STATUSA=0x%02X (UPDIREV=0, no target response)", statusA)
			continue
		}
		return rev, nil
	}
	return 0, fmt.Errorf("UPDI init failed: %w", lastErr)
}

// ReadSIB reads and parses the 16-byte System Information Block (works even
// before NVMProg unlock).
func (c *Client) ReadSIB() (SIBInfo, error) {
	var info SIBInfo
	rx, err := c.txRx([]byte{SYNCH, opKEY | keySIB | sibSize16Byte}, 16, 250*time.Millisecond)
	if err != nil {
		return info, fmt.Errorf("ReadSIB: %w", err)
	}
	copy(info.Raw[:], rx)
	// Replace any non-printable trailing NULs with spaces for clean display.
	clean := make([]byte, 16)
	for i, b := range rx {
		if b >= 0x20 && b <= 0x7E {
			clean[i] = b
		} else {
			clean[i] = ' '
		}
	}
	info.String = strings.TrimRight(string(clean), " ")
	info.Family = strings.TrimSpace(string(clean[0:7]))
	info.NVMVersion = strings.TrimSpace(string(clean[8:11]))
	info.OCDVersion = strings.TrimSpace(string(clean[11:14]))
	info.Extra = strings.TrimSpace(string(clean[14:16]))
	return info, nil
}

// SendKey transmits an 8-byte ASCII UPDI key LSB-first (reversed byte order).
func (c *Client) SendKey(keyASCII8 string) error {
	if len(keyASCII8) != 8 {
		return fmt.Errorf("UPDI key must be 8 bytes, got %d", len(keyASCII8))
	}
	frame := make([]byte, 10)
	frame[0] = SYNCH
	frame[1] = opKEY | key64Bit
	for i := 0; i < 8; i++ {
		frame[2+i] = keyASCII8[7-i]
	}
	_, err := c.txRx(frame, 0, 250*time.Millisecond)
	return err
}

// SystemReset pulses UPDI ASI_RESET_REQ (0x59 -> 0x00) and waits for reset release.
func (c *Client) SystemReset() error {
	if err := c.STCS(ASI_RESET_REQ, RESET_REQ_VALUE); err != nil {
		return err
	}
	deadline := time.Now().Add(250 * time.Millisecond)
	for {
		st, err := c.LDCS(ASI_SYS_STATUS)
		if err != nil {
			return err
		}
		if (st & SYS_STATUS_RSTSYS) != 0 {
			break
		}
		if time.Now().After(deadline) {
			return fmt.Errorf("timeout waiting for RSTSYS assertion (ASI_SYS_STATUS=0x%02X)", st)
		}
		time.Sleep(2 * time.Millisecond)
	}

	if err := c.STCS(ASI_RESET_REQ, RESET_REQ_CLEAR); err != nil {
		return err
	}
	deadline = time.Now().Add(250 * time.Millisecond)
	for {
		st, err := c.LDCS(ASI_SYS_STATUS)
		if err != nil {
			return err
		}
		if (st & SYS_STATUS_RSTSYS) == 0 {
			return nil
		}
		if time.Now().After(deadline) {
			return fmt.Errorf("timeout waiting for RSTSYS release (ASI_SYS_STATUS=0x%02X)", st)
		}
		time.Sleep(2 * time.Millisecond)
	}
}

// EnterNVMProg unlocks the UPDI internal system bus using the "NVMProg " key
// and waits for ASI_SYS_STATUS.NVMPROG to assert.
func (c *Client) EnterNVMProg() error {
	st, err := c.LDCS(ASI_SYS_STATUS)
	if err != nil {
		return err
	}
	if (st & SYS_STATUS_NVMPROG) != 0 {
		return nil
	}

	if err := c.SendKey(KeyNVMProg); err != nil {
		return fmt.Errorf("send NVMProg key: %w", err)
	}
	ks, err := c.LDCS(ASI_KEY_STATUS)
	if err != nil {
		return err
	}
	if (ks & KEY_STATUS_NVMPROG) == 0 {
		return fmt.Errorf("NVMProg key not accepted (ASI_KEY_STATUS=0x%02X)", ks)
	}

	if err := c.SystemReset(); err != nil {
		return fmt.Errorf("NVMProg system reset: %w", err)
	}

	deadline := time.Now().Add(300 * time.Millisecond)
	for {
		st, err = c.LDCS(ASI_SYS_STATUS)
		if err != nil {
			return err
		}
		if (st & SYS_STATUS_NVMPROG) != 0 {
			return nil
		}
		if time.Now().After(deadline) {
			if (st & SYS_STATUS_LOCKSTATUS) != 0 {
				return fmt.Errorf("device is locked (ASI_SYS_STATUS=0x%02X); run chip erase to unlock", st)
			}
			return fmt.Errorf("timeout waiting for NVMPROG (ASI_SYS_STATUS=0x%02X)", st)
		}
		time.Sleep(3 * time.Millisecond)
	}
}

// LeaveNVMProg resets the target MCU out of NVM programming mode so normal
// application firmware runs, and parks the UPDI physical state machine.
func (c *Client) LeaveNVMProg() error {
	if err := c.SystemReset(); err != nil {
		return err
	}
	return c.STCS(CS_CTRLB, (1<<CTRLB_UPDIDIS_BIT)|(1<<CTRLB_CCDETDIS_BIT))
}

// LDS8 reads a single byte from a 16-bit data-space address.
func (c *Client) LDS8(addr uint16) (uint8, error) {
	tx := []byte{SYNCH, opLDS | addr16 | data8, byte(addr & 0xFF), byte(addr >> 8)}
	rx, err := c.txRx(tx, 1, 200*time.Millisecond)
	if err != nil {
		return 0, fmt.Errorf("LDS8(0x%04X): %w", addr, err)
	}
	return rx[0], nil
}

// STS8 writes a single byte to a 16-bit data-space address with two-stage ACK.
func (c *Client) STS8(addr uint16, val uint8) error {
	tx := []byte{SYNCH, opSTS | addr16 | data8, byte(addr & 0xFF), byte(addr >> 8)}
	rx, err := c.txRx(tx, 1, 200*time.Millisecond)
	if err != nil {
		return fmt.Errorf("STS8(0x%04X) addr phase: %w", addr, err)
	}
	if rx[0] != ACK {
		return fmt.Errorf("STS8(0x%04X) addr ACK=0x%02X, want 0x%02X", addr, rx[0], ACK)
	}

	rx, err = c.txRx([]byte{val}, 1, 200*time.Millisecond)
	if err != nil {
		return fmt.Errorf("STS8(0x%04X) data phase: %w", addr, err)
	}
	if rx[0] != ACK {
		return fmt.Errorf("STS8(0x%04X) data ACK=0x%02X, want 0x%02X", addr, rx[0], ACK)
	}
	return nil
}

// SetPtr loads a 16-bit address into UPDI's internal pointer register.
func (c *Client) SetPtr(addr uint16) error {
	tx := []byte{SYNCH, opST | ptrRegister | data16, byte(addr & 0xFF), byte(addr >> 8)}
	rx, err := c.txRx(tx, 1, 200*time.Millisecond)
	if err != nil {
		return fmt.Errorf("SetPtr(0x%04X): %w", addr, err)
	}
	if rx[0] != ACK {
		return fmt.Errorf("SetPtr(0x%04X) ACK=0x%02X, want 0x%02X", addr, rx[0], ACK)
	}
	return nil
}

// ReadBytes reads n bytes starting at addr using UPDI pointer + REPEAT bursts
// (up to 256 bytes per single USB bulk transfer).
func (c *Client) ReadBytes(addr uint16, n int) ([]byte, error) {
	if n <= 0 {
		return nil, nil
	}
	out := make([]byte, 0, n)
	const maxChunk = 256
	curAddr := addr
	rem := n

	for rem > 0 {
		chunk := rem
		if chunk > maxChunk {
			chunk = maxChunk
		}
		if err := c.SetPtr(curAddr); err != nil {
			return nil, err
		}
		// Combine REPEAT (if chunk > 1) and LD *(ptr++) into a single TX write!
		var tx []byte
		if chunk > 1 {
			tx = []byte{SYNCH, opREPEAT, byte(chunk - 1), SYNCH, opLD | ptrInc | data8}
		} else {
			tx = []byte{SYNCH, opLD | ptrInc | data8}
		}
		rx, err := c.txRx(tx, chunk, 750*time.Millisecond)
		if err != nil {
			return nil, fmt.Errorf("LD *(ptr++) @0x%04X (%dB): %w", curAddr, chunk, err)
		}
		out = append(out, rx...)
		curAddr += uint16(chunk)
		rem -= chunk
	}
	return out, nil
}

// WriteWordsRSD streams an even-sized block (e.g. a 64-byte Flash page = 32 words)
// starting at addr in a SINGLE USB transfer by temporarily enabling UPDI.CTRLA.RSD
// (Response Signature Disable) and using REPEAT + 16-bit ST *(ptr++), then
// restoring RSD=0 at the end of the burst.
func (c *Client) WriteWordsRSD(addr uint16, data []byte) error {
	if len(data) == 0 {
		return nil
	}
	if len(data)%2 != 0 {
		return fmt.Errorf("WriteWordsRSD requires even byte length, got %d", len(data))
	}

	const maxChunkBytes = 128 // 64 words max per burst
	curAddr := addr
	offset := 0

	for offset < len(data) {
		chunkBytes := len(data) - offset
		if chunkBytes > maxChunkBytes {
			chunkBytes = maxChunkBytes
		}
		words := chunkBytes / 2

		if err := c.SetPtr(curAddr); err != nil {
			return err
		}

		// Build a single pipelined burst:
		//   1. STCS(CS_CTRLA, IBDLY | RSD)   [3 B]
		//   2. REPEAT (words - 1)            [3 B, if words > 1]
		//   3. ST16 *(ptr++) + word payloads [2 + chunkBytes B]
		//   4. STCS(CS_CTRLA, IBDLY)         [3 B, restores RSD=0]
		burst := make([]byte, 0, 11+chunkBytes)
		burst = append(burst, SYNCH, opSTCS|CS_CTRLA, (1<<CTRLA_IBDLY_BIT)|(1<<CTRLA_RSD_BIT))
		if words > 1 {
			burst = append(burst, SYNCH, opREPEAT, byte(words-1))
		}
		burst = append(burst, SYNCH, opST|ptrInc|data16)
		burst = append(burst, data[offset:offset+chunkBytes]...)
		burst = append(burst, SYNCH, opSTCS|CS_CTRLA, 1<<CTRLA_IBDLY_BIT)

		if _, err := c.txRx(burst, 0, 500*time.Millisecond); err != nil {
			// Best-effort restore RSD=0 on error.
			_ = c.STCS(CS_CTRLA, 1<<CTRLA_IBDLY_BIT)
			return fmt.Errorf("WriteWordsRSD @0x%04X (%dB): %w", curAddr, chunkBytes, err)
		}

		curAddr += uint16(chunkBytes)
		offset += chunkBytes
	}
	return nil
}

// WriteBytes writes data starting at addr using UPDI pointer + REPEAT bursts.
func (c *Client) WriteBytes(addr uint16, data []byte) error {
	if len(data) == 0 {
		return nil
	}
	const maxChunk = 64
	curAddr := addr
	offset := 0

	for offset < len(data) {
		chunk := len(data) - offset
		if chunk > maxChunk {
			chunk = maxChunk
		}
		if err := c.SetPtr(curAddr); err != nil {
			return err
		}
		if chunk > 1 {
			if _, err := c.txRx([]byte{SYNCH, opREPEAT, byte(chunk - 1)}, 0, 200*time.Millisecond); err != nil {
				return fmt.Errorf("REPEAT(%d): %w", chunk, err)
			}
		}
		// First byte carries SYNCH + ST *(ptr++) opcode.
		rx, err := c.txRx([]byte{SYNCH, opST | ptrInc | data8, data[offset]}, 1, 200*time.Millisecond)
		if err != nil {
			return fmt.Errorf("ST *(ptr++)[0] @0x%04X: %w", curAddr, err)
		}
		if rx[0] != ACK {
			return fmt.Errorf("ST *(ptr++)[0] @0x%04X ACK=0x%02X", curAddr, rx[0])
		}
		for i := 1; i < chunk; i++ {
			rx, err = c.txRx([]byte{data[offset+i]}, 1, 200*time.Millisecond)
			if err != nil {
				return fmt.Errorf("ST *(ptr++)[%d] @0x%04X: %w", i, curAddr+uint16(i), err)
			}
			if rx[0] != ACK {
				return fmt.Errorf("ST *(ptr++)[%d] @0x%04X ACK=0x%02X", i, curAddr+uint16(i), rx[0])
			}
		}
		curAddr += uint16(chunk)
		offset += chunk
	}
	return nil
}
