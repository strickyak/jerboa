// Command make-tune-tables generates calibrated 1.00 V/octave DAC pitch +
// variable-duration tables (against ATtiny1616 internal VREF = +4.34 V) for
// the Third-Generation TUNE module (`third/tune.hex`):
//   - JESU   (1, g): J. S. Bach — "Jesu, Joy of Man's Desiring" (BWV 147)
//   - FREUDE (2, y): L. van Beethoven — "An die Freude / Ode to Joy" (Symphony No. 9)
//   - NACHT  (4, r): W. A. Mozart — "Eine kleine Nachtmusik" (K. 525, I. Allegro)
//
// Duration units (`dur`) are measured in sixteenth-note sub-beats:
//   1 = sixteenth, 2 = eighth (or Jesu triplet eighth), 4 = quarter,
//   6 = dotted quarter, 8 = half note.
// Rests use `dac = TUNE_REST (0xFF)`: the player holds L gate LOW for the full
// rest duration while keeping the previous note's DAC pitch CV on F so ADSR
// release tails decay cleanly without pitch jumps.
package main

import (
	"fmt"
	"math"
	"os"
)

const (
	LowestToneSemitones = 12   // +1.00 V (+1 octave base offset)
	SemitonesPerOctave  = 12.0 // 1.00 V per octave
	VRefVolts           = 4.34 // ATtiny1616 VREF_DAC0REFSEL_4V34_gc
	DACMax8Bit          = 255.0
	RestNote            = -1
)

const (
	C = iota
	Cs
	D
	Ds
	E
	F
	Fs
	G
	Gs
	A
	As
	B
	C2
	Cs2
	D2
	Ds2
	E2
	F2
	Fs2
	G2
	Gs2
	A2
	As2
	B2
	C3
)

type NoteEvent struct {
	Pitch int // C..C3, or RestNote (-1)
	Dur   int // Duration in 1/16-note sub-units (1, 2, 4, 6, 8)
}

var noteNames = []string{
	"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B",
	"C2", "C#2", "D2", "D#2", "E2", "F2", "F#2", "G2", "G#2", "A2", "A#2", "B2", "C3",
}

// 1. Bach — "Jesu, Joy of Man's Desiring" (BWV 147), 72 equal triplet notes in G major.
var jesuPitches = []int{
	G, A, B, D2, C2, C2, E2, D2,
	D2, G2, Fs2, G2, D2, B, G, A, B,
	C2, D2, E2, D2, C2, B, A, B, G,
	Fs, G, A, D, Fs, A, C2, B, A,
	B, G, A, B, D2, C2, C2, E2, D2,
	D2, G2, Fs2, G2, D2, B, G, A, B,
	E, D2, C2, B, A, G, D, G, Fs,
	G, B, D2, G2, D2, B, G, B, D2,
	G2,
}

// 2. Beethoven — "Ode to Joy / An die Freude" (Symphony No. 9, Op. 125, IV),
// 16 measures in G major (A - A' - B - A', including Beethoven's m. 12-13 syncopated tie).
var odeEvents = []NoteEvent{
	// Phrase A (mm. 1-4)
	{B, 4}, {B, 4}, {C2, 4}, {D2, 4},
	{D2, 4}, {C2, 4}, {B, 4}, {A, 4},
	{G, 4}, {G, 4}, {A, 4}, {B, 4},
	{B, 6}, {A, 2}, {A, 8},
	// Phrase A' (mm. 5-8)
	{B, 4}, {B, 4}, {C2, 4}, {D2, 4},
	{D2, 4}, {C2, 4}, {B, 4}, {A, 4},
	{G, 4}, {G, 4}, {A, 4}, {B, 4},
	{A, 6}, {G, 2}, {G, 8},
	// Phrase B — Bridge (mm. 9-12) + Beethoven's syncopated early return into m. 13
	{A, 4}, {A, 4}, {B, 4}, {G, 4},
	{A, 4}, {B, 2}, {C2, 2}, {B, 4}, {G, 4},
	{A, 4}, {B, 2}, {C2, 2}, {B, 4}, {A, 4},
	{G, 4}, {A, 4}, {D, 4}, {B, 8}, // m. 12 beat 4 B tied into m. 13 beat 1!
	// Phrase A' return (m. 13 beat 2 - m. 16)
	{B, 4}, {C2, 4}, {D2, 4},
	{D2, 4}, {C2, 4}, {B, 4}, {A, 4},
	{G, 4}, {G, 4}, {A, 4}, {B, 4},
	{A, 6}, {G, 2}, {G, 8},
}

// 3. Mozart — "Eine kleine Nachtmusik" (Serenade No. 13 in G major, K. 525, I. Allegro),
// 10-measure opening exposition theme with rests and sixteenth-note turns.
var mozartEvents = []NoteEvent{
	// m. 1: G4 r8 D8 G4 r8 D8
	{G, 4}, {RestNote, 2}, {D, 2}, {G, 4}, {RestNote, 2}, {D, 2},
	// m. 2: G8 D8 G8 B8 D2_4 r4
	{G, 2}, {D, 2}, {G, 2}, {B, 2}, {D2, 4}, {RestNote, 4},
	// m. 3: C2_4 r8 A8 C2_4 r8 A8
	{C2, 4}, {RestNote, 2}, {A, 2}, {C2, 4}, {RestNote, 2}, {A, 2},
	// m. 4: C2_8 A8 F#8 A8 D4 r4
	{C2, 2}, {A, 2}, {Fs, 2}, {A, 2}, {D, 4}, {RestNote, 4},
	// m. 5: r8 G8 G4. B8 A8 G8
	{RestNote, 2}, {G, 2}, {G, 6}, {B, 2}, {A, 2}, {G, 2},
	// m. 6: G8 F#8 r8 F#8 A8 C2_4 F#8
	{G, 2}, {Fs, 2}, {RestNote, 2}, {Fs, 2}, {A, 2}, {C2, 4}, {Fs, 2},
	// m. 7: A8 G8 G4. B8 A8 G8
	{A, 2}, {G, 2}, {G, 6}, {B, 2}, {A, 2}, {G, 2},
	// m. 8: G8 F#8 r8 F#8 A8 C2_4 F#8
	{G, 2}, {Fs, 2}, {RestNote, 2}, {Fs, 2}, {A, 2}, {C2, 4}, {Fs, 2},
	// m. 9: G8 G8 G16 F#16 E16 F#16 G8 G8 B16 A16 G16 A16
	{G, 2}, {G, 2}, {G, 1}, {Fs, 1}, {E, 1}, {Fs, 1},
	{G, 2}, {G, 2}, {B, 1}, {A, 1}, {G, 1}, {A, 1},
	// m. 10: B8 B8 D2_16 C2_16 B16 C2_16 D2_4 r4 (dominant V cadence -> m. 1 G!)
	{B, 2}, {B, 2}, {D2, 1}, {C2, 1}, {B, 1}, {C2, 1}, {D2, 4}, {RestNote, 4},
}

func pitchToDAC(pitch int) int {
	if pitch == RestNote {
		return 0xFF
	}
	semi := pitch + LowestToneSemitones
	volts := float64(semi) / SemitonesPerOctave
	dac := int(math.Round((volts / VRefVolts) * DACMax8Bit))
	if dac < 0 {
		dac = 0
	}
	if dac > 254 {
		dac = 254 // 0xFF reserved for TUNE_REST
	}
	return dac
}

func totalUnits(events []NoteEvent) int {
	sum := 0
	for _, ev := range events {
		sum += ev.Dur
	}
	return sum
}

func emitTable(cName, countMacro string, events []NoteEvent) {
	fmt.Printf("#define %s %dU\n\n", countMacro, len(events))
	fmt.Printf("static const tune_event_t %s[%s] = {\n", cName, countMacro)
	for i, ev := range events {
		dac := pitchToDAC(ev.Pitch)
		if ev.Pitch == RestNote {
			fmt.Printf("  { TUNE_REST, %2dU }, // [%2d] REST   (dur=%d/16)\n", ev.Dur, i, ev.Dur)
		} else {
			semi := ev.Pitch + LowestToneSemitones
			volts := float64(semi) / SemitonesPerOctave
			fmt.Printf("  { %3dU,      %2dU }, // [%2d] %-3s s=%2d (%4.2fV, dur=%d/16)\n",
				dac, ev.Dur, i, noteNames[ev.Pitch], semi, volts, ev.Dur)
		}
	}
	fmt.Println("};")
	fmt.Println()
}

func main() {
	jesuEvents := make([]NoteEvent, len(jesuPitches))
	for i, p := range jesuPitches {
		jesuEvents[i] = NoteEvent{Pitch: p, Dur: 2}
	}

	if got, want := len(jesuEvents), 72; got != want {
		fmt.Fprintf(os.Stderr, "jesuEvents len = %d, want %d\n", got, want)
		os.Exit(1)
	}
	if got, want := totalUnits(odeEvents), 16*16; got != want {
		fmt.Fprintf(os.Stderr, "odeEvents total 1/16 units = %d, want %d (16 bars of 4/4)\n", got, want)
		os.Exit(1)
	}
	if got, want := totalUnits(mozartEvents), 10*16; got != want {
		fmt.Fprintf(os.Stderr, "mozartEvents total 1/16 units = %d, want %d (10 bars of 4/4)\n", got, want)
		os.Exit(1)
	}

	fmt.Println("// Code generated by cmd/make-tune-tables; DO NOT EDIT.")
	fmt.Println("#ifndef GENERATED_TUNE_TABLES_H_")
	fmt.Println("#define GENERATED_TUNE_TABLES_H_")
	fmt.Println()
	fmt.Println("#include <stdint.h>")
	fmt.Println()
	fmt.Println("#define TUNE_REST 0xFFU")
	fmt.Println()
	fmt.Println("typedef struct {")
	fmt.Println("  uint8_t dac; // 8-bit 1.00 V/oct DAC code (VREF = +4.34 V), or TUNE_REST (0xFF)")
	fmt.Println("  uint8_t dur; // Duration in 1/16-note sub-units (1, 2, 4, 6, 8)")
	fmt.Println("} tune_event_t;")
	fmt.Println()
	emitTable("TUNE_JESU", "TUNE_JESU_LEN", jesuEvents)
	emitTable("TUNE_FREUDE", "TUNE_FREUDE_LEN", odeEvents)
	emitTable("TUNE_NACHT", "TUNE_NACHT_LEN", mozartEvents)
	fmt.Println("#endif // GENERATED_TUNE_TABLES_H_")
}
