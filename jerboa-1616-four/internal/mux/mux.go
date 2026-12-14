// Package mux drives the jerboa-1616-four target-selection multiplexer
// (CH340K /DTR + /RTS -> 74HC595D -> 74HC4051PW) to connect the single-wire
// SerialUPDI bus (UPDI_COM) to one of the five ATtiny1616 MCUs (X, Y, Z, T, D)
// or isolate all targets (Idle).
package mux

import (
	"fmt"
	"strings"
	"time"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/serial"
)

// Target identifies one of the five ATtiny1616 microcontrollers on
// jerboa-1616-four, or TargetIdle when the 74HC4051 is disabled (/E = HIGH).
type Target string

const (
	TargetX    Target = "X"    // Y0 (Pin 13): Top-Left Synth Channel (U101)
	TargetY    Target = "Y"    // Y1 (Pin 14): Top-Right Synth Channel (U201)
	TargetZ    Target = "Z"    // Y2 (Pin 15): Bottom-Left Synth Channel (U301)
	TargetT    Target = "T"    // Y3 (Pin 12): Bottom-Right Synth Channel (U401)
	TargetD    Target = "D"    // Y4 (Pin 1):  Common-Region Display/Scope MCU (U5)
	TargetIdle Target = "IDLE" // /E = 1:      74HC4051 isolated from all UPDI lines
)

// AllTargets lists all five ATtiny1616 MCUs on jerboa-1616-four in board order.
var AllTargets = []Target{TargetX, TargetY, TargetZ, TargetT, TargetD}

// ParseTarget parses a target name ("X", "Y", "Z", "T", "D", or "IDLE"),
// case-insensitively.
func ParseTarget(s string) (Target, error) {
	switch strings.ToUpper(strings.TrimSpace(s)) {
	case "X", "0":
		return TargetX, nil
	case "Y", "1":
		return TargetY, nil
	case "Z", "2":
		return TargetZ, nil
	case "T", "3":
		return TargetT, nil
	case "D", "4", "DISP", "DISPLAY":
		return TargetD, nil
	case "IDLE", "NONE", "OFF":
		return TargetIdle, nil
	default:
		return "", fmt.Errorf("unknown target %q (expected X, Y, Z, T, D, or IDLE)", s)
	}
}

// ParseTargets parses a comma-separated list of targets or "ALL" (X,Y,Z,T,D).
func ParseTargets(spec string) ([]Target, error) {
	trimmed := strings.TrimSpace(spec)
	if trimmed == "" || strings.EqualFold(trimmed, "ALL") {
		out := make([]Target, len(AllTargets))
		copy(out, AllTargets)
		return out, nil
	}
	// Also allow compact strings like "XYZTD" or comma-separated "X,Y,D".
	var parts []string
	if strings.Contains(trimmed, ",") {
		parts = strings.Split(trimmed, ",")
	} else if len(trimmed) > 1 && !strings.EqualFold(trimmed, "IDLE") && !strings.EqualFold(trimmed, "NONE") && !strings.EqualFold(trimmed, "DISP") && !strings.EqualFold(trimmed, "DISPLAY") {
		for _, ch := range trimmed {
			parts = append(parts, string(ch))
		}
	} else {
		parts = []string{trimmed}
	}
	var out []Target
	for _, p := range parts {
		if strings.TrimSpace(p) == "" {
			continue
		}
		t, err := ParseTarget(p)
		if err != nil {
			return nil, err
		}
		out = append(out, t)
	}
	if len(out) == 0 {
		return nil, fmt.Errorf("no targets specified in %q", spec)
	}
	return out, nil
}

// Role returns a human-readable description of the target's role & schematic ref.
func (t Target) Role() string {
	switch t {
	case TargetX:
		return "Channel X (U101, NW synth voice, 4051 Y0)"
	case TargetY:
		return "Channel Y (U201, NE synth voice, 4051 Y1)"
	case TargetZ:
		return "Channel Z (U301, SW synth voice, 4051 Y2)"
	case TargetT:
		return "Channel T (U401, SE synth voice, 4051 Y3)"
	case TargetD:
		return "Display D (U5, Scope/OLED MCU, 4051 Y4)"
	case TargetIdle:
		return "Idle / Isolated (4051 /E=HIGH)"
	default:
		return string(t)
	}
}

// Code returns the 4-bit 74HC595 nibble [QD, QC, QB, QA] = (S2<<3)|(S1<<2)|(S0<<1)|NEN.
//
//	QA (Pin 15) -> MUX_NEN (74HC4051 Pin 6 /E, active-low)
//	QB (Pin 1)  -> MUX_S0  (74HC4051 Pin 11 S0)
//	QC (Pin 2)  -> MUX_S1  (74HC4051 Pin 10 S1)
//	QD (Pin 3)  -> MUX_S2  (74HC4051 Pin 9  S2)
func (t Target) Code() (uint8, error) {
	switch t {
	case TargetX:
		return 0x0, nil // QD=0, QC=0, QB=0, QA=0 (Y0)
	case TargetY:
		return 0x2, nil // QD=0, QC=0, QB=1, QA=0 (Y1)
	case TargetZ:
		return 0x4, nil // QD=0, QC=1, QB=0, QA=0 (Y2)
	case TargetT:
		return 0x6, nil // QD=0, QC=1, QB=1, QA=0 (Y3)
	case TargetD:
		return 0x8, nil // QD=1, QC=0, QB=0, QA=0 (Y4)
	case TargetIdle:
		return 0xF, nil // QA=1 (/E=HIGH -> 74HC4051 disabled/isolated)
	default:
		return 0, fmt.Errorf("invalid target %q", t)
	}
}

// Selector shifts channel-select bits through the CH340K /DTR and /RTS lines
// into U2 (74HC595D) to select a target on U3 (74HC4051PW).
type Selector struct {
	Port        serial.Port
	EdgeDelay   time.Duration
	SettleDelay time.Duration
}

// NewSelector creates a Selector with conservative USB full-speed (1 ms frame)
// setup/hold delays suitable across Linux, macOS, and Windows USB stacks.
func NewSelector(port serial.Port) *Selector {
	return &Selector{
		Port:        port,
		EdgeDelay:   1 * time.Millisecond,
		SettleDelay: 3 * time.Millisecond,
	}
}

// setSRData drives SR_DATA (U2 Pin 14 SER) via CH340K active-low /DTR:
//   bit == 1 -> /DTR HIGH (+5V) -> SetDTR(false)
//   bit == 0 -> /DTR LOW  (0V)  -> SetDTR(true)
func (s *Selector) setSRData(bit uint8) error {
	return s.Port.SetDTR(bit == 0)
}

// setSRClock drives SR_CLK (U2 Pins 11 SRCLK & 12 RCLK) via CH340K active-low /RTS:
//   high == true  -> /RTS HIGH (+5V) -> SetRTS(false)
//   high == false -> /RTS LOW  (0V)  -> SetRTS(true)
func (s *Selector) setSRClock(high bool) error {
	return s.Port.SetRTS(!high)
}

func (s *Selector) sleepEdge() {
	if s.EdgeDelay > 0 {
		time.Sleep(s.EdgeDelay)
	}
}

// pulseClock performs one clean LOW -> HIGH rising clock edge on SR_CLK.
func (s *Selector) pulseClock() error {
	if err := s.setSRClock(false); err != nil {
		return err
	}
	s.sleepEdge()
	if err := s.setSRClock(true); err != nil {
		return err
	}
	s.sleepEdge()
	return nil
}

// ShiftByte shifts an 8-bit value [QH..QA] MSB-first into the 74HC595 and
// issues the mandatory 9th latch clock edge required because SRCLK and RCLK
// are tied together on jerboa-1616-four (giving a 1-clock storage pipeline lag).
func (s *Selector) ShiftByte(val uint8) error {
	// Ensure SR_CLK starts LOW before changing SR_DATA (no rising edge).
	if err := s.setSRClock(false); err != nil {
		return err
	}
	s.sleepEdge()

	// Shift 8 bits MSB-first: QH, QG, QF, QE, QD, QC, QB, QA.
	for i := 7; i >= 0; i-- {
		bit := (val >> uint(i)) & 1
		if err := s.setSRData(bit); err != nil {
			return err
		}
		s.sleepEdge()
		if err := s.pulseClock(); err != nil {
			return err
		}
	}

	// Extra rising clock edge to transfer the 8 shifted bits from the internal
	// shift register into the 74HC595 output storage latch (QA..QH).
	// Feed a '1' into SER during the latch pulse so S_A holds QA=1 (mux disabled)
	// in the pipeline.
	if err := s.setSRData(1); err != nil {
		return err
	}
	s.sleepEdge()
	if err := s.pulseClock(); err != nil {
		return err
	}

	// Park both /RTS and /DTR de-asserted (HIGH = +5V).
	if err := s.setSRData(1); err != nil {
		return err
	}
	if s.SettleDelay > 0 {
		time.Sleep(s.SettleDelay)
	}
	return nil
}

// Select latches the 74HC595 + 74HC4051 multiplexer onto target t.
func (s *Selector) Select(t Target) error {
	code, err := t.Code()
	if err != nil {
		return err
	}
	return s.ShiftByte(code & 0x0F)
}

// Deselect isolates UPDI_COM from all five ATtiny1616 targets (/E = HIGH).
func (s *Selector) Deselect() error {
	return s.Select(TargetIdle)
}
