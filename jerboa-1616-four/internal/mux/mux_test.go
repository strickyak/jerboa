package mux

import (
	"testing"
	"time"
)

// simHC595And4051 simulates the exact hardware chain on jerboa-1616-four:
//   CH340K (/DTR -> SER, /RTS -> SRCLK+RCLK) -> 74HC595 -> 74HC4051
type simHC595And4051 struct {
	dtrAsserted bool
	rtsAsserted bool
	srClkHigh   bool

	shiftReg uint8 // internal 8-bit shift register [S_H..S_A]
	latchReg uint8 // output storage register [QH..QA]
}

func newSimHardware() *simHC595And4051 {
	// Power-on with unknown/garbage initial register values to prove ShiftByte
	// completely flushes prior state.
	return &simHC595And4051{
		srClkHigh: true,
		shiftReg:  0xA5,
		latchReg:  0x5A,
	}
}

func (h *simHC595And4051) Read(p []byte) (int, error)          { return 0, nil }
func (h *simHC595And4051) Write(p []byte) (int, error)         { return len(p), nil }
func (h *simHC595And4051) Close() error                        { return nil }
func (h *simHC595And4051) SetBreak(on bool) error              { return nil }
func (h *simHC595And4051) SetBaudRate(baud uint) error         { return nil }
func (h *simHC595And4051) Flush() error                        { return nil }
func (h *simHC595And4051) SetReadTimeout(d time.Duration) error { return nil }

func (h *simHC595And4051) SetDTR(asserted bool) error {
	h.dtrAsserted = asserted
	return nil
}

func (h *simHC595And4051) SetRTS(asserted bool) error {
	h.rtsAsserted = asserted
	// CH340K /RTS is active-low: asserted=false means physical pin is HIGH (+5V).
	newClkHigh := !asserted
	if !h.srClkHigh && newClkHigh {
		// Rising edge on tied SRCLK + RCLK!
		// Per 74HC595 datasheet, RCLK latches the PREVIOUS shift register state
		// at the exact same rising edge that SRCLK shifts SER into stage S_A.
		serBit := uint8(0)
		if !h.dtrAsserted { // active-low /DTR: de-asserted = +5V = logic 1
			serBit = 1
		}
		prevShift := h.shiftReg
		h.shiftReg = (h.shiftReg << 1) | serBit
		h.latchReg = prevShift
	}
	h.srClkHigh = newClkHigh
	return nil
}

// activeTarget decodes U3 (74HC4051) from U2's latched QA..QD outputs.
func (h *simHC595And4051) activeTarget() Target {
	qa := (h.latchReg >> 0) & 1 // MUX_NEN (/E)
	qb := (h.latchReg >> 1) & 1 // MUX_S0
	qc := (h.latchReg >> 2) & 1 // MUX_S1
	qd := (h.latchReg >> 3) & 1 // MUX_S2

	if qa == 1 {
		return TargetIdle
	}
	sel := (qd << 2) | (qc << 1) | qb
	switch sel {
	case 0:
		return TargetX
	case 1:
		return TargetY
	case 2:
		return TargetZ
	case 3:
		return TargetT
	case 4:
		return TargetD
	default:
		return Target(rune('0' + sel))
	}
}

func TestSelectorHardwareSimulation(t *testing.T) {
	hw := newSimHardware()
	sel := &Selector{
		Port:        hw,
		EdgeDelay:   0,
		SettleDelay: 0,
	}

	sequence := []Target{
		TargetX,
		TargetY,
		TargetZ,
		TargetT,
		TargetD,
		TargetIdle,
		TargetD,
		TargetX,
		TargetIdle,
	}

	for _, want := range sequence {
		if err := sel.Select(want); err != nil {
			t.Fatalf("Select(%s) failed: %v", want, err)
		}
		got := hw.activeTarget()
		if got != want {
			t.Fatalf("after Select(%s): 74HC595 latch=0x%02X decoded to %s, want %s",
				want, hw.latchReg, got, want)
		}
		if want != TargetIdle && (hw.latchReg&0xF0) != 0x00 {
			t.Fatalf("after Select(%s): upper 74HC595 outputs QH..QE = 0x%02X, want 0x00",
				want, hw.latchReg&0xF0)
		}
	}
}

func TestParseTargets(t *testing.T) {
	got, err := ParseTargets("all")
	if err != nil || len(got) != 5 {
		t.Fatalf("ParseTargets(all) = %v, %v", got, err)
	}
	got, err = ParseTargets("X,Z,D")
	if err != nil || len(got) != 3 || got[0] != TargetX || got[1] != TargetZ || got[2] != TargetD {
		t.Fatalf("ParseTargets(X,Z,D) = %v, %v", got, err)
	}
	got, err = ParseTargets("YT")
	if err != nil || len(got) != 2 || got[0] != TargetY || got[1] != TargetT {
		t.Fatalf("ParseTargets(YT) = %v, %v", got, err)
	}
}
