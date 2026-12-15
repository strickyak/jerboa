// Command make-fft-tables generates lookup tables in mapped Flash for
// mod-disp-fft/fft.c (50 Hz .. 15,000 Hz real-time dual-band FFT spectrum
// analyzer on Display MCU "D", ATtiny1616 @ 20.000 MHz + 128x64 SSD1306 OLED):
//
//   - SIN_TABLE_Q15[193] : 3/4-circle Q15 sine table (0 .. 3*pi/2 in 256-step
//                          circle -> cos(k) = SIN_TABLE_Q15[k + 64], sin(k) = SIN_TABLE_Q15[k]
//                          for k in 0..128), supporting both 512-pt (M=256) and
//                          256-pt (M=128) Real-from-Complex FFTs in 386 bytes!
//   - HANN_HALF_U8[256]  : Half-symmetric 512-point Hann window weights (0..255);
//                          256-point Hann reads HANN_HALF_U8[2*i].
//   - LOG_COLS[128]      : Per-column mapping for Logarithmic 50 Hz .. 15 kHz axis
//                          (Low-Band 20 Hz/bin for 50..1000 Hz, High-Band 60 Hz/bin
//                          for 1000..15000 Hz, with exact IIR+boxcar gain compensation).
//   - LIN_COLS[128]      : Per-column mapping for Linear 50 Hz .. 15 kHz axis.
//   - DB_BAR_LUT[256]    : Logarithmic (dB) amplitude -> 0..53 pixel bar height table
//                          with clean noise-floor gating (~42 dB dynamic range).
package main

import (
	"fmt"
	"math"
	"math/cmplx"
)

const (
	CPUHz         = 20000000.0
	TCB0DivClocks = 651.0                  // CCMP = 650 -> 30,721.966 Hz
	FsHigh        = CPUHz / TCB0DivClocks  // 30,721.966 Hz
	LowDecim      = 6                      // 6x anti-aliased decimation
	FsLow         = FsHigh / LowDecim      // 5,120.328 Hz
	NHigh         = 512                    // dF_high = 60.004 Hz/bin (up to 15,361 Hz)
	NLow          = 256                    // dF_low  = 20.001 Hz/bin (50..1,000 Hz)
	DFHigh        = FsHigh / NHigh
	DFLow         = FsLow / NLow

	FMinHz       = 50.0
	FMaxHz       = 15000.0
	CrossoverHz  = 1020.0 // Low-band (20 Hz/bin) below ~1 kHz, High-band (60 Hz/bin) above
	PlotWidthPx  = 128
	MaxBarHeight = 53 // rows y = 0..52 above baseline y = 53 (total 53 px bar + 1 px axis at y=54)
)

type ColEntry struct {
	Band   uint8 // 0 = Low Band (N=256 @ 5.12 kHz), 1 = High Band (N=512 @ 30.72 kHz)
	B0     uint8 // First bin index (>= 2 so DC/sub-30Hz never leaks!)
	B1     uint8 // Last bin index (if Frac8 > 0, linearly interpolate B0 and B0+1; else max(B0..B1))
	Frac8  uint8 // 0 = max-pool [B0..B1]; 1..255 = sub-bin linear interp weight for B0+1 (when B1==B0)
	GainQ6 uint8 // 64 = 1.00x; compensates 2-pole IIR + 6-tap boxcar rolloff in Low Band
}

// lowBandResponse computes the exact magnitude transfer function of our 2-pole
// shift-2 IIR low-pass filter (`y += (x - y) >> 2`, alpha = 0.25) cascaded with
// the 6-sample boxcar sum (`* 5 >> 6` vs High-Band's `<< 6` vs Low-Band's `<< 7`),
// normalized to 1.000 at DC.
func lowBandResponse(fHz float64) float64 {
	if fHz <= 0 {
		return 1.0
	}
	w := 2.0 * math.Pi * fHz / FsHigh
	zInv := cmplx.Exp(complex(0, -w))

	// Discrete 1-pole filter: y[n] = 0.75*y[n-1] + 0.25*x[n] -> H(z) = 0.25 / (1 - 0.75*z^-1)
	hPole := 0.25 / (1.0 - 0.75*zInv)
	iirMag := cmplx.Abs(hPole * hPole)

	// 6-tap boxcar average normalized to 1 at DC: |sin(6*w/2) / (6*sin(w/2))|
	boxMag := math.Abs(math.Sin(float64(LowDecim)*w/2.0) / (float64(LowDecim) * math.Sin(w/2.0)))
	return iirMag * boxMag
}

// Low-band vs High-band inherent scaling factor at DC:
//   - High Band: raw s (0..510) -> (s - mean) << 6  -> gain = 64.0
//   - Low Band : 6-tap sum of IIR(s) -> (box6 * 5) >> 6 -> gain = (6 * 5 / 64) = 0.46875,
//                then (low - mean) << 7 -> gain = 0.46875 * 128 = 60.0.
//   So at DC, Low Band has 60.0 / 64.0 = 0.9375x the amplitude of High Band,
//   meaning base compensation is 64.0 / 60.0 = 1.0667 (GainQ6 = 68 at DC).
func lowBandGainQ6(fHz float64) uint8 {
	resp := lowBandResponse(fHz)
	if resp < 0.25 {
		resp = 0.25
	}
	g := (64.0 / 60.0) / resp
	q6 := int(math.Round(g * 64.0))
	if q6 < 32 {
		q6 = 32
	}
	if q6 > 255 {
		q6 = 255
	}
	return uint8(q6)
}

func buildLogCols() [PlotWidthPx]ColEntry {
	var cols [PlotWidthPx]ColEntry
	ratio := FMaxHz / FMinHz

	colEdgeHz := func(x float64) float64 {
		if x < 0 {
			x = 0
		}
		if x > float64(PlotWidthPx-1) {
			x = float64(PlotWidthPx - 1)
		}
		return FMinHz * math.Pow(ratio, x/float64(PlotWidthPx-1))
	}

	for x := 0; x < PlotWidthPx; x++ {
		fCenter := colEdgeHz(float64(x))
		fLo := colEdgeHz(float64(x) - 0.5)
		fHi := colEdgeHz(float64(x) + 0.5)

		if fCenter < CrossoverHz {
			// Low Band (dF = 20.001 Hz/bin, bins 2..126)
			spanBins := (fHi - fLo) / DFLow
			if spanBins < 1.15 {
				// Smooth sub-bin linear interpolation for low-frequency columns
				u := fCenter / DFLow
				if u < 2.0 {
					u = 2.0
				}
				b0 := int(math.Floor(u))
				if b0 > (NLow/2 - 2) {
					b0 = NLow/2 - 2
				}
				frac := int(math.Round((u - float64(b0)) * 255.0))
				if frac < 1 {
					// Exact bin hit -> use max(b0..b0) with Frac8=0
					cols[x] = ColEntry{
						Band:   0,
						B0:     uint8(b0),
						B1:     uint8(b0),
						Frac8:  0,
						GainQ6: lowBandGainQ6(fCenter),
					}
				} else {
					if frac > 255 {
						frac = 255
					}
					cols[x] = ColEntry{
						Band:   0,
						B0:     uint8(b0),
						B1:     uint8(b0),
						Frac8:  uint8(frac),
						GainQ6: lowBandGainQ6(fCenter),
					}
				}
			} else {
				b0 := int(math.Round(fLo / DFLow))
				b1 := int(math.Round(fHi/DFLow)) - 1
				if b0 < 2 {
					b0 = 2
				}
				if b1 < b0 {
					b1 = b0
				}
				if b1 > (NLow/2 - 1) {
					b1 = NLow/2 - 1
				}
				cols[x] = ColEntry{
					Band:   0,
					B0:     uint8(b0),
					B1:     uint8(b1),
					Frac8:  0,
					GainQ6: lowBandGainQ6(fCenter),
				}
			}
		} else {
			// High Band (dF = 60.004 Hz/bin, bins 3..254)
			spanBins := (fHi - fLo) / DFHigh
			if spanBins < 1.05 {
				u := fCenter / DFHigh
				b0 := int(math.Floor(u))
				if b0 < 3 {
					b0 = 3
				}
				if b0 > (NHigh/2 - 2) {
					b0 = NHigh/2 - 2
				}
				frac := int(math.Round((u - float64(b0)) * 255.0))
				cols[x] = ColEntry{
					Band:   1,
					B0:     uint8(b0),
					B1:     uint8(b0),
					Frac8:  uint8(frac),
					GainQ6: 64,
				}
			} else {
				b0 := int(math.Round(fLo / DFHigh))
				b1 := int(math.Round(fHi/DFHigh)) - 1
				if b0 < 3 {
					b0 = 3
				}
				if b1 < b0 {
					b1 = b0
				}
				if b1 > (NHigh/2 - 1) {
					b1 = NHigh/2 - 1
				}
				cols[x] = ColEntry{
					Band:   1,
					B0:     uint8(b0),
					B1:     uint8(b1),
					Frac8:  0,
					GainQ6: 64,
				}
			}
		}
	}
	return cols
}

func buildLinCols() [PlotWidthPx]ColEntry {
	var cols [PlotWidthPx]ColEntry
	dfCol := (FMaxHz - FMinHz) / float64(PlotWidthPx-1) // ~117.72 Hz / px

	for x := 0; x < PlotWidthPx; x++ {
		fCenter := FMinHz + float64(x)*dfCol
		fLo := fCenter - 0.5*dfCol
		fHi := fCenter + 0.5*dfCol
		if fLo < 40.0 {
			fLo = 40.0
		}

		if x <= 2 {
			// Use Low Band (20 Hz/bin, bins >= 2) for the lowest 3 columns (50..340 Hz)
			// so 50..180 Hz is completely isolated from DC bin 0 & bin 1!
			b0 := int(math.Round(fLo / DFLow))
			b1 := int(math.Round(fHi/DFLow)) - 1
			if b0 < 2 {
				b0 = 2
			}
			if b1 < b0 {
				b1 = b0
			}
			if b1 > (NLow/2 - 1) {
				b1 = NLow/2 - 1
			}
			cols[x] = ColEntry{
				Band:   0,
				B0:     uint8(b0),
				B1:     uint8(b1),
				Frac8:  0,
				GainQ6: lowBandGainQ6(fCenter),
			}
		} else {
			b0 := int(math.Round(fLo / DFHigh))
			b1 := int(math.Round(fHi/DFHigh)) - 1
			if b0 < 3 {
				b0 = 3
			}
			if b1 < b0 {
				b1 = b0
			}
			if b1 > (NHigh/2 - 1) {
				b1 = NHigh/2 - 1
			}
			cols[x] = ColEntry{
				Band:   1,
				B0:     uint8(b0),
				B1:     uint8(b1),
				Frac8:  0,
				GainQ6: 64,
			}
		}
	}
	return cols
}

func emitColTable(name string, cols [PlotWidthPx]ColEntry) {
	fmt.Printf("static const fft_col_map_t %s[%d] = {\n", name, PlotWidthPx)
	for x, c := range cols {
		fmt.Printf("  {%dU, %3dU, %3dU, %3dU, %3dU}, // x=%3d\n",
			c.Band, c.B0, c.B1, c.Frac8, c.GainQ6, x)
	}
	fmt.Println("};")
	fmt.Println()
}

func main() {
	fmt.Println("// Code generated by cmd/make-fft-tables; DO NOT EDIT.")
	fmt.Println("#ifndef GENERATED_FFT_TABLES_H_")
	fmt.Println("#define GENERATED_FFT_TABLES_H_")
	fmt.Println()
	fmt.Println("#include <stdint.h>")
	fmt.Println()
	fmt.Printf("// Fs_high = %.2f Hz (N=512, dF=%.2f Hz), Fs_low = %.2f Hz (N=256, dF=%.2f Hz)\n",
		FsHigh, DFHigh, FsLow, DFLow)
	fmt.Printf("#define FFT_TCB0_CCMP   %dU\n", int(TCB0DivClocks)-1)
	fmt.Printf("#define FFT_LOW_DECIM   %dU\n", LowDecim)
	fmt.Printf("#define FFT_MAX_BAR_PX  %dU\n\n", MaxBarHeight)

	// 1. 193-entry Q15 sine table covering 0 .. 3*pi/2 in a 256-step full circle:
	//    For angle index k in 0..128 (0 .. pi):
	//      sin(2*pi * k / 256) = SIN_Q15[k]
	//      cos(2*pi * k / 256) = SIN_Q15[k + 64]
	fmt.Println("static const int16_t SIN_Q15[193] = {")
	for i := 0; i <= 192; i++ {
		rad := (2.0 * math.Pi * float64(i)) / 256.0
		v := int(math.Round(math.Sin(rad) * 32767.0))
		if v > 32767 {
			v = 32767
		} else if v < -32767 {
			v = -32767
		}
		if i%8 == 0 {
			fmt.Print(" ")
		}
		fmt.Printf(" %6d,", v)
		if i%8 == 7 || i == 192 {
			fmt.Println()
		}
	}
	fmt.Println("};")
	fmt.Println()

	// 2. First half (n = 0..255) of a 512-point symmetric Hann window (0..255):
	//    w512[n] = HANN_HALF_U8[n] for n < 256, else HANN_HALF_U8[511 - n].
	//    w256[n] = HANN_HALF_U8[2*n] for n < 128, else HANN_HALF_U8[2*(255 - n)].
	fmt.Println("static const uint8_t HANN_HALF_U8[256] = {")
	for i := 0; i < 256; i += 16 {
		fmt.Print(" ")
		for k := 0; k < 16; k++ {
			n := i + k
			w := 0.5 * (1.0 - math.Cos(2.0*math.Pi*float64(n)/float64(NHigh-1)))
			v := int(math.Round(w * 255.0))
			if v < 0 {
				v = 0
			} else if v > 255 {
				v = 255
			}
			fmt.Printf(" %3dU,", v)
		}
		fmt.Println()
	}
	fmt.Println("};")
	fmt.Println()

	// 3. Column mapping struct & LOG / LIN tables.
	fmt.Println("typedef struct {")
	fmt.Println("  uint8_t band;    // 0 = Low Band (20 Hz/bin), 1 = High Band (60 Hz/bin)")
	fmt.Println("  uint8_t b0;      // start bin")
	fmt.Println("  uint8_t b1;      // end bin")
	fmt.Println("  uint8_t frac8;   // 0 = max(b0..b1), >0 = linear interp(b0, b0+1, frac8/256)")
	fmt.Println("  uint8_t gain_q6; // amplitude compensation (64 = 1.0x)")
	fmt.Println("} fft_col_map_t;")
	fmt.Println()

	emitColTable("FFT_LOG_COLS", buildLogCols())
	emitColTable("FFT_LIN_COLS", buildLinCols())

	// 4. Logarithmic dB display curve: maps normalized 8-bit linear amplitude (0..255,
	//    where 255 = full-scale 4.34 Vpp sine wave and 2 = ~34 mVpp noise gate floor)
	//    onto bar height 0..53 pixels (~42 dB dynamic range).
	fmt.Println("static const uint8_t DB_BAR_LUT[256] = {")
	const minGate = 2.0
	const fullRef = 220.0 // slight headroom so 3.5..4.34 Vpp comfortably reaches top bar 53
	minDB := 20.0 * math.Log10(minGate/fullRef) // ~ -40.8 dB
	for i := 0; i < 256; i += 16 {
		fmt.Print(" ")
		for k := 0; k < 16; k++ {
			v := float64(i + k)
			px := 0
			if v > minGate {
				if v >= fullRef {
					px = MaxBarHeight
				} else {
					db := 20.0 * math.Log10(v/fullRef) // in [minDB .. 0]
					norm := (db - minDB) / (0.0 - minDB)
					px = int(math.Round(norm * float64(MaxBarHeight)))
					if px < 1 {
						px = 1
					} else if px > MaxBarHeight {
						px = MaxBarHeight
					}
				}
			}
			fmt.Printf(" %2dU,", px)
		}
		fmt.Println()
	}
	fmt.Println("};")
	fmt.Println()
	fmt.Println("#endif // GENERATED_FFT_TABLES_H_")
}
