package pubweb

import (
	"errors"
	"fmt"
	"hash/crc32"
	"io"
	"io/fs"
	"os"
	"strings"
)

// TargetRole classifies which jerboa-1616-four MCU socket(s) a firmware fits.
type TargetRole string

const (
	RoleVoice   TargetRole = "voice"   // Synth channels X, Y, Z, T
	RoleDisplay TargetRole = "display" // Common-region OLED / Scope MCU D
	RoleAny     TargetRole = "any"     // Any MCU X, Y, Z, T, or D (e.g. single/idle.hex)
)

// PinDoc documents how a firmware uses the module's patch pins, knob, button, and LEDs.
type PinDoc struct {
	K    string `json:"k,omitempty"`
	A    string `json:"a,omitempty"`
	B    string `json:"b,omitempty"`
	C    string `json:"c,omitempty"`
	F    string `json:"f,omitempty"`
	L    string `json:"l,omitempty"`
	M    string `json:"m,omitempty"`
	Push string `json:"push,omitempty"`
	LEDs string `json:"leds,omitempty"`
}

// ModeSpec describes one octal R/Y/G mode (1..7) of a Third-Generation module.
type ModeSpec struct {
	Octal   uint8  `json:"octal"`   // 1..7 (R=4, Y=2, G=1)
	LEDSpec string `json:"ledSpec"` // "g", "y", "yg", "r", "rg", "ry", "ryg"
	Label   string `json:"label"`   // Short prominent UI label, e.g. "TRI", "VCA2"
	Title   string `json:"title"`   // Full mode name
	Summary string `json:"summary"` // Functional description shown on hover / selection
}

// FirmwareEntry describes one allowlisted firmware image in the public catalog.
type FirmwareEntry struct {
	ID          string     `json:"id"`                    // Relative .hex path, e.g. "third/vco.hex"
	ShortTitle  string     `json:"shortTitle"`            // Concise module label, e.g. "VCO"
	Title       string     `json:"title"`                 // Full human-friendly dropdown label
	Category    string     `json:"category"`              // <optgroup> heading
	Role        TargetRole `json:"role"`                  // "voice", "display", or "any"
	Generation  int        `json:"generation"`            // 1 = multi-mode, 2 = single/*.hex, 3 = third/*.hex
	ModuleTag   uint8      `json:"moduleTag,omitempty"`   // Third-Gen module tag (1..7) at SRAM 0x3803
	DefaultMode uint8      `json:"defaultMode,omitempty"` // Default boot octal mode (1..7)
	Modes       []ModeSpec `json:"modes,omitempty"`       // Octal R/Y/G modes for Third-Gen modules
	SingleMode  bool       `json:"singleMode"`            // true for single/*.hex
	Summary     string     `json:"summary"`               // Concise functional description
	Pins        PinDoc     `json:"pins"`                  // Pin cheatsheet
	FlashBytes  int        `json:"flashBytes"`            // Unpadded linked binary size in bytes
	BaseOffset  uint16     `json:"baseOffset"`            // Flash start offset (0x0000)
	PaddedPages int        `json:"paddedPages"`           // Number of 64-byte ATtiny1616 Flash pages
	PageCRC32   []uint32   `json:"pageCrc32"`             // IEEE CRC-32 per 64-byte page for browser fingerprinting

	rawHex    []byte
	paddedImg []byte
}

// RawHex returns the startup-validated Intel HEX file bytes for serving over HTTP.
func (e *FirmwareEntry) RawHex() []byte {
	return e.rawHex
}

// PaddedImage returns a copy of the 64-byte page-padded binary image (used in tests).
func (e *FirmwareEntry) PaddedImage() []byte {
	out := make([]byte, len(e.paddedImg))
	copy(out, e.paddedImg)
	return out
}

// BoardPreset defines a quick 5-MCU configuration template in Expert mode.
type BoardPreset struct {
	ID          string            `json:"id"`
	Title       string            `json:"title"`
	Description string            `json:"description"`
	PatchNotes  string            `json:"patchNotes"`
	Targets     map[string]string `json:"targets"` // "X","Y","Z","T","D" -> firmware ID
}

// Catalog holds the startup-validated firmware entries and presets loaded from --hex-dir.
type Catalog struct {
	Entries []*FirmwareEntry `json:"entries"`
	Presets []BoardPreset    `json:"presets"`
	byID    map[string]*FirmwareEntry
}

// AllFirmwareSpecs returns metadata for all allowlisted firmware entries and
// their Third-Generation octal R/Y/G modes without requiring .hex files on disk.
func AllFirmwareSpecs() []FirmwareEntry {
	return allowlistedFirmwareSpecs()
}

// LoadCatalogFromDir loads allowlisted .hex files from hexDir using Go's
// kernel-sandboxed os.OpenRoot so symlinks or relative escapes outside hexDir
// are rejected by the OS.
func LoadCatalogFromDir(hexDir string) (*Catalog, error) {
	hexDir = strings.TrimSpace(hexDir)
	if hexDir == "" {
		return nil, errors.New("empty --hex-dir path")
	}
	root, err := os.OpenRoot(hexDir)
	if err != nil {
		return nil, fmt.Errorf("open hex-dir %q: %w", hexDir, err)
	}
	defer root.Close()
	return LoadCatalogFromFS(root.FS())
}

// LoadCatalogFromFS loads allowlisted .hex files from fsys, validating Intel HEX
// structure and precomputing 64-byte page CRC-32 fingerprints.
func LoadCatalogFromFS(fsys fs.FS) (*Catalog, error) {
	if fsys == nil {
		return nil, errors.New("nil firmware filesystem")
	}
	specs := allowlistedFirmwareSpecs()
	cat := &Catalog{
		Entries: make([]*FirmwareEntry, 0, len(specs)),
		byID:    make(map[string]*FirmwareEntry, len(specs)),
	}

	for i := range specs {
		entry := specs[i]
		f, err := fsys.Open(entry.ID)
		if err != nil {
			if errors.Is(err, fs.ErrNotExist) {
				continue
			}
			return nil, fmt.Errorf("open %s: %w", entry.ID, err)
		}
		raw, rErr := io.ReadAll(io.LimitReader(f, MaxHexFileBytes+1))
		_ = f.Close()
		if rErr != nil {
			return nil, fmt.Errorf("read %s: %w", entry.ID, rErr)
		}
		if len(raw) > MaxHexFileBytes {
			return nil, fmt.Errorf("%s exceeds %d byte size limit", entry.ID, MaxHexFileBytes)
		}

		baseOff, img, err := ParseIntelHex(raw)
		if err != nil {
			return nil, fmt.Errorf("parse %s: %w", entry.ID, err)
		}
		if baseOff != 0 {
			return nil, fmt.Errorf("%s: expected base offset 0x0000, got 0x%04X", entry.ID, baseOff)
		}
		if entry.Generation == 0 {
			if strings.HasPrefix(entry.ID, "third/") || len(entry.Modes) > 0 {
				entry.Generation = 3
			} else if entry.SingleMode {
				entry.Generation = 2
			} else {
				entry.Generation = 1
			}
		}

		padded := padToFlashPage(img)
		numPages := len(padded) / FlashPageSize
		crcs := make([]uint32, numPages)
		for p := 0; p < numPages; p++ {
			page := padded[p*FlashPageSize : (p+1)*FlashPageSize]
			crcs[p] = crc32.ChecksumIEEE(page)
		}

		entry.BaseOffset = baseOff
		entry.FlashBytes = len(img)
		entry.PaddedPages = numPages
		entry.PageCRC32 = crcs
		entry.rawHex = raw
		entry.paddedImg = padded

		cp := entry
		cat.Entries = append(cat.Entries, &cp)
		cat.byID[cp.ID] = &cp
	}

	if len(cat.Entries) == 0 {
		return nil, errors.New("no valid jerboa .hex firmware files found in hex directory")
	}

	for _, p := range defaultPresets() {
		allPresent := true
		for _, fwID := range p.Targets {
			if _, ok := cat.byID[fwID]; !ok {
				allPresent = false
				break
			}
		}
		if allPresent {
			cat.Presets = append(cat.Presets, p)
		}
	}

	return cat, nil
}

// Lookup returns the catalog entry for an allowlisted firmware ID.
func (c *Catalog) Lookup(id string) (*FirmwareEntry, bool) {
	e, ok := c.byID[id]
	return e, ok
}

// MatchFlashPages executes the exact same 64-byte page CRC-32 fingerprinting
// algorithm in Go as updi_webserial.js runs in Chrome: given the first 2,688 B
// (42 pages) of Flash and a lazy callback readTailPage(pageIdx) for pages >= 42,
// it identifies the active catalog firmware ID (or reports blank=true).
func (c *Catalog) MatchFlashPages(head []byte, readTailPage func(pageIdx int) ([]byte, error)) (firmwareID string, blank bool) {
	if len(head) == 0 {
		return "", true
	}
	allFF := true
	for _, b := range head {
		if b != 0xFF {
			allFF = false
			break
		}
	}
	if allFF {
		return "", true
	}

	headPages := len(head) / FlashPageSize
	headCRCs := make([]uint32, headPages)
	for p := 0; p < headPages; p++ {
		headCRCs[p] = crc32.ChecksumIEEE(head[p*FlashPageSize : (p+1)*FlashPageSize])
	}

	var candidates []*FirmwareEntry
	for _, e := range c.Entries {
		checkPages := e.PaddedPages
		if checkPages > headPages {
			checkPages = headPages
		}
		match := true
		for p := 0; p < checkPages; p++ {
			if e.PageCRC32[p] != headCRCs[p] {
				match = false
				break
			}
		}
		if match {
			candidates = append(candidates, e)
		}
	}
	if len(candidates) == 0 {
		return "", false
	}

	tailCRCByPage := make(map[int]uint32)
	var best *FirmwareEntry
	for _, e := range candidates {
		if e.PaddedPages > headPages && readTailPage != nil {
			lastPage := e.PaddedPages - 1
			gotCRC, cached := tailCRCByPage[lastPage]
			if !cached {
				pageBytes, err := readTailPage(lastPage)
				if err != nil || len(pageBytes) != FlashPageSize {
					continue
				}
				gotCRC = crc32.ChecksumIEEE(pageBytes)
				tailCRCByPage[lastPage] = gotCRC
			}
			if gotCRC != e.PageCRC32[lastPage] {
				continue
			}
		}
		if best == nil || e.FlashBytes > best.FlashBytes {
			best = e
		}
	}
	if best == nil {
		return "", false
	}
	return best.ID, false
}

func padToFlashPage(img []byte) []byte {
	n := ((len(img) + FlashPageSize - 1) / FlashPageSize) * FlashPageSize
	if n == 0 {
		n = FlashPageSize
	}
	buf := make([]byte, n)
	for i := range buf {
		buf[i] = 0xFF
	}
	copy(buf, img)
	return buf
}

func allowlistedFirmwareSpecs() []FirmwareEntry {
	return []FirmwareEntry{
		// -----------------------------------------------------------------
		// Display / Oscilloscope MCU D
		// -----------------------------------------------------------------
		{
			ID:         "display.hex",
			ShortTitle: "Display (5-Mode)",
			Title:      "display.hex — 5-Mode 3-Stack, Scope, FFT, Lissajous X-Y & Voltmeter (PUSH)",
			Category:   "OLED Display (MCU D)",
			Role:       RoleDisplay,
			SingleMode: false,
			Summary:    "5 PUSH-cycled modes: 1=3-stack (A, B, A+B FFT, default); 2=Full Scope; 3=Full FFT; 4=Left 64x64 A-vs-B Lissajous + Right A(t)/B(t); 5=Voltmeter ({A,B} x {min,mean,max}).",
			Pins: PinDoc{
				A:    "SCOPE IN A (Trace A, FFT sum, Mode 4 horizontal X axis, Mode 5 row A Volts)",
				B:    "SCOPE IN B (Trace B, FFT sum, Mode 4 vertical Y axis, Mode 5 row B Volts)",
				Push: "Cycles M1 (3-Stack) -> M2 (Scope) -> M3 (FFT) -> M4 (X-Y Lissajous) -> M5 (Voltmeter)",
				LEDs: "Drives 128x64 I2C SSD1306 OLED on J8",
			},
		},
		{
			ID:         "quint.hex",
			ShortTitle: "Quint (5-Mode)",
			Title:      "quint.hex — 5-Mode Scope, FFT & Lissajous X-Y Bundle (PUSH)",
			Category:   "OLED Display (MCU D)",
			Role:       RoleDisplay,
			SingleMode: false,
			Summary:    "5 PUSH-cycled modes: 1=A&B Scope + FFT (default); 2=3-stack (A, B, FFT); 3=Full Scope; 4=Full FFT; 5=Left 64x64 A-vs-B Lissajous + Right A(t)/B(t).",
			Pins: PinDoc{
				A:    "SCOPE IN A (Trace A, FFT sum, and Mode 5 horizontal X axis)",
				B:    "SCOPE IN B (Trace B, FFT sum, and Mode 5 vertical Y axis)",
				Push: "Cycles M1 (Dual) -> M2 (3-Stack) -> M3 (Scope) -> M4 (FFT) -> M5 (X-Y Lissajous)",
				LEDs: "Drives 128x64 I2C SSD1306 OLED on J8",
			},
		},
		{
			ID:         "quad.hex",
			ShortTitle: "Quad (4-Mode)",
			Title:      "quad.hex — 4-Mode Scope & 50 Hz..15 kHz FFT Bundle (PUSH)",
			Category:   "OLED Display (MCU D)",
			Role:       RoleDisplay,
			SingleMode: false,
			Summary:    "4 PUSH-cycled modes: 1=A&B Scope top + A+B FFT bottom (default); 2=3-stack (A top, B mid, FFT bottom); 3=Full A&B Scope; 4=Full A+B FFT.",
			Pins: PinDoc{
				A:    "SCOPE IN A (Trace A + summed into combined A+B FFT)",
				B:    "SCOPE IN B (Trace B + summed into combined A+B FFT)",
				Push: "Cycles Mode 1 (Dual) -> Mode 2 (3-Stack) -> Mode 3 (Scope) -> Mode 4 (FFT)",
				LEDs: "Drives 128x64 I2C SSD1306 OLED on J8",
			},
		},
		{
			ID:         "dual.hex",
			ShortTitle: "Dual Scope+FFT",
			Title:      "Split-Screen Scope (Top) + 50 Hz..15 kHz FFT (Bottom)",
			Category:   "OLED Display (MCU D)",
			Role:       RoleDisplay,
			SingleMode: true,
			Summary:    "Top half: dual-channel 200 Hz/screen triggered oscilloscope with separate A & B curves. Bottom half: 50 Hz .. 15 kHz FFT of combined (A + B).",
			Pins: PinDoc{
				A:    "SCOPE IN A (Separate top trace A + summed into bottom FFT)",
				B:    "SCOPE IN B (Separate top trace B + summed into bottom FFT)",
				Push: "Tap PUSH: toggle FFT LOG / LIN axis; Hold: freeze Scope & FFT",
				LEDs: "Drives 128x64 I2C SSD1306 OLED on J8",
			},
		},
		{
			ID:         "scope.hex",
			ShortTitle: "Oscilloscope",
			Title:      "Dual-Channel Oscilloscope (200 Hz / screen)",
			Category:   "OLED Display (MCU D)",
			Role:       RoleDisplay,
			SingleMode: true,
			Summary:    "25.6 kS/s dual-trace SSD1306 oscilloscope (180-deg rotated). A 200 Hz wave draws 1 cycle across 128 px; 2000 Hz draws 10 cycles.",
			Pins: PinDoc{
				A:    "SCOPE IN A (Left 4 pins, 0..+4.34 V trace 1)",
				B:    "SCOPE IN B (Right 4 pins, 0..+4.34 V trace 2)",
				Push: "Hold PUSH to freeze/pause waveform capture",
				LEDs: "Drives 128x64 I2C SSD1306 OLED on J8",
			},
		},
		{
			ID:         "fft.hex",
			ShortTitle: "Audio FFT",
			Title:      "Audio FFT Spectrum Analyzer (50 Hz .. 15 kHz)",
			Category:   "OLED Display (MCU D)",
			Role:       RoleDisplay,
			SingleMode: true,
			Summary:    "Real-time dual-band 50 Hz .. 15 kHz FFT spectrum analyzer (20 Hz low-band + 60 Hz high-band bins, 42 dB vertical bars + peak hold) on the 180-deg SSD1306 OLED.",
			Pins: PinDoc{
				A:    "SCOPE IN A (Left 4 pins, summed with B)",
				B:    "SCOPE IN B (Right 4 pins, summed with A)",
				Push: "Tap PUSH: toggle LOG / LIN frequency axis; Hold: freeze spectrum",
				LEDs: "Drives 128x64 I2C SSD1306 OLED on J8",
			},
		},
		{
			ID:         "smiley.hex",
			ShortTitle: "Smiley Test",
			Title:      "Smiley Test Splash (SSD1306 180-deg)",
			Category:   "OLED Display (MCU D)",
			Role:       RoleDisplay,
			SingleMode: true,
			Summary:    "Draws a crisp JERBOA 1616 smiley face card on the 180-deg rotated SSD1306 OLED. Press PUSH to invert black/white.",
			Pins: PinDoc{
				Push: "Toggle normal / inverted OLED pixels",
				LEDs: "Drives 128x64 I2C SSD1306 OLED on J8",
			},
		},

		// -----------------------------------------------------------------
		// Standby / Quiet (X, Y, Z, T, or D)
		// -----------------------------------------------------------------
		{
			ID:         "single/idle.hex",
			ShortTitle: "IDLE",
			Title:      "Idle / Quiet (All LEDs Off)",
			Category:   "Standby",
			Role:       RoleAny,
			SingleMode: true,
			Summary:    "Turns R/Y/G/L/M LEDs off, parks analog F at mid-rail (+2.17 V), and turns the SSD1306 OLED off when flashed onto D.",
			Pins: PinDoc{
				F:    "Parked at mid-rail +2.17 V (DC silence)",
				L:    "0 V (OFF)",
				M:    "0 V (OFF)",
				LEDs: "R, Y, G, L, M all OFF (blanks OLED on D)",
			},
		},

		// -----------------------------------------------------------------
		// Third-Generation Modules (third/*.hex — Octal RYG + 0x3800 UPDI Mode Switch)
		// -----------------------------------------------------------------
		{
			ID:          "third/vco.hex",
			ShortTitle:  "VCO",
			Title:       "VCO — Third-Gen VCO / LFO Oscillator (TRI, SIN, LFO_TRI, LFO_SIN)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   1,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "1.00 V/oct Triangle & Sine VCO / LFO with 50:50 square on L, sub-octave gate on C (> 2.5V = -1 octave), and instant UPDI octal mode switching.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "TRI",
					Title:   "Audio-Rate Triangle VCO (55 Hz .. 1.1+ kHz; 27.5 Hz if C > 2.5V)",
					Summary: "1.00 V/oct linear triangle oscillator on F (55 Hz A1 at 0 V, 440 Hz A4 at 3.00 V; pitch = K+A+B; C > 2.5 V halves frequency by -1 octave) + 50:50 square on L.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "SIN",
					Title:   "Audio-Rate Sine VCO (55 Hz .. 1.1+ kHz; 27.5 Hz if C > 2.5V)",
					Summary: "1.00 V/oct pure sine oscillator on F (55 Hz A1 at 0 V, 440 Hz A4 at 3.00 V; pitch = K+A+B; C > 2.5 V halves frequency by -1 octave) + 50:50 square on L.",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "LFO_TRI",
					Title:   "Low-Frequency Triangle LFO (0.25 Hz .. 5+ Hz; 0.125 Hz if C > 2.5V)",
					Summary: "1.00 V/oct low-frequency triangle sweep CV on F (0.25 Hz at 0 V, 5.06 Hz at +4.34 V; rate = K+A+B; C > 2.5 V halves frequency by -1 octave) + 50:50 clock on L.",
				},
				{
					Octal:   6,
					LEDSpec: "ry",
					Label:   "LFO_SIN",
					Title:   "Low-Frequency Sine LFO (0.25 Hz .. 5+ Hz; 0.125 Hz if C > 2.5V)",
					Summary: "1.00 V/oct smooth low-frequency sine modulator CV on F (0.25 Hz at 0 V, 5.06 Hz at +4.34 V; rate = K+A+B; C > 2.5 V halves frequency by -1 octave) + 50:50 clock on L.",
				},
			},
			Pins: PinDoc{
				K:    "Pitch / rate knob + CV (1.00 V/oct, summed with A+B)",
				A:    "1.00 V/oct pitch / rate CV input",
				B:    "1.00 V/oct pitch / rate / FM CV input",
				C:    "Sub-octave gate input: if C > 2.5 V, halves VCO/LFO frequency (-1.00 octave)",
				F:    "Triangle or Sine analog output (0 .. +4.34 V)",
				L:    "50:50 square / clock wave at the active frequency (0 .. +5 V) + white LED",
				Push: "Cycles TRI [g] -> SIN [y] -> LFO_TRI [rg] -> LFO_SIN [ry]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=TRI, y=SIN, rg=LFO_TRI, ry=LFO_SIN)",
			},
		},
		{
			ID:          "third/vcf.hex",
			ShortTitle:  "VCF",
			Title:       "VCF — Third-Gen 64 kHz State-Variable & Convolution Filter (BPF, LPF4, HPF, CONV, LPF)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   11,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "2x-oversampled (64 kHz) 16.16 Chamberlin State-Variable Filter across 8 octaves (35 Hz..8.96 kHz via K+B) with Resonance Q CV on C (Q=2..14), plus 4-pole -24 dB/oct LPF4 and legacy CONV.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "BPF",
					Title:   "2-Pole (+/-6 dB/oct) Resonant State-Variable Band-Pass Filter",
					Summary: "Gain-normalized +/-6 dB/oct resonant bandpass for vocal formants & narrow sweeps (A = audio in, K+B = cutoff CV, C = Resonance Q 2.0..14.0); F = filtered audio, L = zero-crossing.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "LPF4",
					Title:   "4-Pole (-24 dB/oct) Cascaded Dual-SVF Moog/Roland Low-Pass Filter",
					Summary: "Two cascaded 2-pole SVF stages for steep -24 dB/oct analog bass punch and screaming acid resonance (A = audio in, K+B = cutoff CV, C = Resonance Q); F = filtered audio.",
				},
				{
					Octal:   3,
					LEDSpec: "yg",
					Label:   "HPF",
					Title:   "2-Pole (+12 dB/oct) Resonant State-Variable High-Pass Filter",
					Summary: "Crisp +12 dB/oct resonant high-pass (A = 32 kHz audio in, K+B = 35 Hz..8.96 kHz cutoff CV, C = Resonance Q 2.0..14.0); F = filtered audio, L = zero-crossing.",
				},
				{
					Octal:   4,
					LEDSpec: "r",
					Label:   "CONV",
					Title:   "Legacy 8-Tap Wavelet Convolution Bandpass Filter (ATtiny85 Heritage)",
					Summary: "Original Jerboa 8-tap [+1,+2,+2,+1,-1,-2,-2,-1] sparse convolution filter over a 1,024-sample ring (31 Hz..4 kHz via K+B); F = filtered audio, L = zero-crossing.",
				},
				{
					Octal:   6,
					LEDSpec: "ry",
					Label:   "LPF",
					Title:   "2-Pole (-12 dB/oct) Resonant State-Variable Low-Pass Filter",
					Summary: "Smooth stepless -12 dB/oct low-pass (A = 32 kHz audio in, K+B = 35 Hz..8.96 kHz cutoff CV, C = Resonance Q 2.0..14.0); F = filtered audio, L = zero-crossing.",
				},
			},
			Pins: PinDoc{
				K:    "Cutoff frequency knob (35 Hz .. 8,960 Hz exponential across 8 octaves, summed with B)",
				A:    "Full 32.0 kHz audio input (centered around +2.17 V mid-rail)",
				B:    "Cutoff frequency CV (patch ADSR or LFO here for dynamic filter sweeps!)",
				C:    "Resonance Q CV (unpatched 0 V = warm Q=2.0; higher C boosts Q up to 14.0 acid squelch)",
				F:    "Filtered analog audio output (0 .. +4.34 V)",
				L:    "Zero-crossing square wave (filtered output > mid-rail)",
				Push: "Cycles BPF [g] -> LPF4 [y] -> HPF [yg] -> CONV [r] -> LPF [ry]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=BPF, y=LPF4, yg=HPF, r=CONV, ry=LPF)",
			},
		},
		{
			ID:          "third/amp.hex",
			ShortTitle:  "AMP",
			Title:       "AMP — Third-Gen Digital Echo & 2Q/4Q VCA (ECHO, VCA2, VCA4)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   2,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "Audio amplifier & delay processor combining 47 ms..1.5 s Digital Echo, 2-Quadrant Envelope VCA, and 4-Quadrant Ring-Mod VCA.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "ECHO",
					Title:   "Digital Echo / Feedback Delay (47 ms .. 1.50 s)",
					Summary: "1,500-sample digital feedback delay line: A = audio in, K+B = delay time (47 ms slapback .. 1.50 s lo-fi echo), F = 50/50 dry+feedback audio, L = loop tempo pulse.",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "VCA2",
					Title:   "2-Quadrant Unsigned VCA (Envelope / Volume)",
					Summary: "Unipolar synthesizer VCA: A = AC audio in, B = envelope/gain CV (0..100%) + K manual level bias (silent when K=0, B=0), F = modulated audio, L = positive half-cycle.",
				},
				{
					Octal:   7,
					LEDSpec: "ryg",
					Label:   "VCA4",
					Title:   "4-Quadrant Bipolar VCA / Ring Modulator",
					Summary: "Bipolar 4-quadrant multiplier (ring modulator): multiplies AC carrier audio on A by signed gain (B - K), inverting phase when B < K; F = ring-mod audio, L = positive half-cycle.",
				},
			},
			Pins: PinDoc{
				K:    "Delay time (ECHO), gain bias (VCA2), carrier offset (VCA4)",
				A:    "Audio input (centered around +2.17 V mid-rail)",
				B:    "Delay CV (ECHO), envelope CV (VCA2), modulator (VCA4)",
				F:    "Processed analog audio output (0 .. +4.34 V)",
				L:    "Delay loop pulse (ECHO) or zero-crossing square wave (VCA)",
				Push: "Cycles ECHO [g] -> VCA2 [rg] -> VCA4 [ryg]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=ECHO, rg=VCA2, ryg=VCA4)",
			},
		},
		{
			ID:          "third/misc.hex",
			ShortTitle:  "MISC",
			Title:       "MISC — Third-Gen Slew, Track-Hold, Edge-Hold, ADSR, Noise & Clocked Random S&H (SLEW, HOLD, HOLDE, ADSR, RAND, RND_HOLD)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   3,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "CV & noise utility module combining Portamento Slew Limiter, Track & Hold, Rising-Edge Sample & Hold, Gate-Triggered ADSR Envelope, RC4 White Noise, and Self-Clocked Random Sample & Hold.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "SLEW",
					Title:   "Slew Limiter / Portamento Glide (0.25 ms .. 680 ms)",
					Summary: "Rate-limited CV glide: A = target CV in, K+B = glide speed (CCW = slow 680 ms portamento, CW = fast 0.25 ms tracking), F = slewed CV out, L = slewing active.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "HOLD",
					Title:   "Track & Hold (Hold While K+B Is Low)",
					Summary: "Tracks signal/noise on A while (K + B) >= +3.8 V and holds the voltage frozen on F while (K + B) is low; L = HIGH while holding frozen voltage.",
				},
				{
					Octal:   3,
					LEDSpec: "yg",
					Label:   "HOLDE",
					Title:   "Rising-Edge Sample & Hold (Sample on K+B Rising Edge)",
					Summary: "Latches one instantaneous snapshot of A onto F on each rising edge of (K + B) >= +3.8 V (re-arms < +3.5 V with Schmitt hysteresis); L = Schmitt trigger gate.",
				},
				{
					Octal:   4,
					LEDSpec: "r",
					Label:   "ADSR",
					Title:   "ADSR Envelope Generator (Gate > +2.17 V)",
					Summary: "Unipolar Attack-Decay-Sustain-Release contour on F triggered by gate on B (> +2.17 V); K sets ADR speed (10 ms .. 410 ms attack, 25% sustain), L = active gate.",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "RAND",
					Title:   "RC4 White Noise & Variable-Rate Stepped Random CV",
					Summary: "RC4 pseudo-random generator: full 32 kHz white noise on F when K is low; stepped random S&H voltages down to ~48 Hz as K turns up; L = sparse random triggers (byte > 240).",
				},
				{
					Octal:   7,
					LEDSpec: "ryg",
					Label:   "RND_HOLD",
					Title:   "Self-Clocked Random Sample & Hold: RAND(A) + LFO_SQUARE(K+B; /2 if C > 2.5V) + HOLDE",
					Summary: "Latches one clean random voltage from RAND(A) onto F at every rising edge of a 1.00 V/oct LFO_SQUARE(K+B) clock (C > 2.5 V halves LFO rate by -1 octave), with the 50:50 LFO gate emitted on L.",
				},
			},
			Pins: PinDoc{
				K:    "Glide speed (SLEW), threshold bias (HOLD / HOLDE), ADR time (ADSR), noise divider (RAND), S&H LFO rate (RND_HOLD)",
				A:    "Target CV (SLEW), signal to sample (HOLD / HOLDE), or RAND rate divider (RND_HOLD)",
				B:    "Glide CV (SLEW), sample gate/clock (HOLD / HOLDE), envelope gate > +2.17 V (ADSR), S&H LFO rate CV (RND_HOLD)",
				C:    "Sub-octave gate in RND_HOLD: if C > 2.5 V, halves LFO_SQUARE rate (-1.00 octave)",
				F:    "Slewed CV, track-held CV, edge-sampled CV, ADSR envelope, RC4 noise, or clocked stepped random CV (0 .. +4.34 V)",
				L:    "Slewing (SLEW), holding (HOLD), Schmitt gate (HOLDE), active gate (ADSR), random trigger (RAND), or 50:50 LFO gate (RND_HOLD)",
				Push: "Cycles SLEW [g] -> HOLD [y] -> HOLDE [yg] -> ADSR [r] -> RAND [rg] -> RND_HOLD [ryg]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=SLEW, y=HOLD, yg=HOLDE, r=ADSR, rg=RAND, ryg=RND_HOLD)",
			},
		},
		{
			ID:          "third/quantizer.hex",
			ShortTitle:  "QUANTIZER",
			Title:       "QUANTIZER — Third-Gen 6-Scale 1.00 V/Oct Pitch Quantizer (MAJ, MIN, CHROM, 5MAJ, 5MIN, MIN6/9)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   4,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "1.00 V/oct nearest-note pitch quantizer across 53 semitones (0..+4.34 V) with K+C tonic transposition and 15 ms note-change trigger pulse on L.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "MAJ",
					Title:   "Major Scale Quantizer (7-Note Diatonic, K+C = Tonic)",
					Summary: "Snaps 1.00 V/oct CV (A+B) to Major scale {0,2,4,5,7,9,11} transposed by tonic K+C (0..11 semitones); F = quantized pitch CV, L = 15 ms note-change trigger.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "MIN",
					Title:   "Natural Minor Scale Quantizer (7-Note Aeolian, K+C = Tonic)",
					Summary: "Snaps 1.00 V/oct CV (A+B) to Natural Minor scale {0,2,3,5,7,8,10} transposed by tonic K+C (0..11 semitones); F = quantized pitch CV, L = 15 ms note-change trigger.",
				},
				{
					Octal:   3,
					LEDSpec: "yg",
					Label:   "CHROM",
					Title:   "Chromatic Scale Quantizer (All 12 Semitones)",
					Summary: "Snaps continuous 1.00 V/oct CV (A+B) to the nearest of 53 equal-tempered semitones (0..+4.34 V) with 10-cent hysteresis; F = quantized pitch CV, L = 15 ms trigger.",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "5MAJ",
					Title:   "Major Pentatonic Quantizer (5-Note, K+C = Tonic)",
					Summary: "Snaps 1.00 V/oct CV (A+B) to Major Pentatonic {0,2,4,7,9} transposed by tonic K+C (0..11 semitones); F = quantized pitch CV, L = 15 ms note-change trigger.",
				},
				{
					Octal:   6,
					LEDSpec: "ry",
					Label:   "5MIN",
					Title:   "Minor Pentatonic Quantizer (5-Note, K+C = Tonic)",
					Summary: "Snaps 1.00 V/oct CV (A+B) to Minor Pentatonic {0,3,5,7,10} transposed by tonic K+C (0..11 semitones); F = quantized pitch CV, L = 15 ms note-change trigger.",
				},
				{
					Octal:   7,
					LEDSpec: "ryg",
					Label:   "MIN6/9",
					Title:   "Minor 1-2-b3-5-b6 Quantizer (5-Note Modal Minor, K+C = Tonic)",
					Summary: "Snaps 1.00 V/oct CV (A+B) to 1st, 2nd (9th), b3rd, 5th, b6th of Minor {0,2,3,7,8} transposed by tonic K+C; F = quantized pitch CV, L = 15 ms note-change trigger.",
				},
			},
			Pins: PinDoc{
				K:    "Tonic key root (0..11 semitones, summed with C; ignored in CHROM)",
				A:    "1.00 V/oct pitch CV input (0 .. +4.34 V = 53 semitones, summed with B)",
				B:    "1.00 V/oct transposition / modulation CV input",
				C:    "Tonic key modulation CV (summed with K)",
				F:    "Quantized 1.00 V/oct pitch CV output (0 .. +4.34 V)",
				L:    "15 ms trigger pulse (+5 V) on every quantized note change",
				Push: "Cycles MAJ [g] -> MIN [y] -> CHROM [yg] -> 5MAJ [rg] -> 5MIN [ry] -> MIN6/9 [ryg]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=MAJ, y=MIN, yg=CHROM, rg=5MAJ, ry=5MIN, ryg=MIN6/9)",
			},
		},
		{
			ID:          "third/arpeggio.hex",
			ShortTitle:  "ARPEGGIO",
			Title:       "ARPEGGIO — Third-Gen 1V/Oct Major & Minor Arpeggiator (MAJ_ARP, MIN_ARP, EXT_MAJ, EXT_MIN)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   5,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "1.00 V/oct chord arpeggiator (1..24 notes/sec via K+C) in 4-note 1-octave or extended 7-note 2-octave (+3 higher notes) Major & Minor patterns, with 75% gate on L.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "MAJ_ARP",
					Title:   "4-Note Major Arpeggio (Root + 0, 4, 7, 12 Semitones)",
					Summary: "Steps 1-octave Major triad + octave {0, 4, 7, 12} above quantized root (A+B) at 1..24 notes/s (K+C); F = 1.00 V/oct pitch CV, L = 75% envelope gate.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "MIN_ARP",
					Title:   "4-Note Minor Arpeggio (Root + 0, 3, 7, 12 Semitones)",
					Summary: "Steps 1-octave Minor triad + octave {0, 3, 7, 12} above quantized root (A+B) at 1..24 notes/s (K+C); F = 1.00 V/oct pitch CV, L = 75% envelope gate.",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "EXT_MAJ",
					Title:   "Extended 7-Note Major Arpeggio (+3 Notes Higher: 0, 4, 7, 12, 16, 19, 24)",
					Summary: "2-octave 7-note extended Major arpeggio {0, 4, 7, 12, 16, 19, 24} above quantized root (A+B) at 1..24 notes/s (K+C); F = 1.00 V/oct pitch CV, L = 75% gate.",
				},
				{
					Octal:   6,
					LEDSpec: "ry",
					Label:   "EXT_MIN",
					Title:   "Extended 7-Note Minor Arpeggio (+3 Notes Higher: 0, 3, 7, 12, 15, 19, 24)",
					Summary: "2-octave 7-note extended Minor arpeggio {0, 3, 7, 12, 15, 19, 24} above quantized root (A+B) at 1..24 notes/s (K+C); F = 1.00 V/oct pitch CV, L = 75% gate.",
				},
			},
			Pins: PinDoc{
				K:    "Arpeggio rate knob (1 .. 24 notes/second, summed with C)",
				A:    "Root 1.00 V/oct pitch CV input (chromatically quantized, summed with B)",
				B:    "Root 1.00 V/oct transposition CV input",
				C:    "Arpeggio rate modulation CV (summed with K)",
				F:    "Arpeggiated 1.00 V/oct pitch CV output (0 .. +4.34 V)",
				L:    "75% duty envelope gate pulse (+5 V) on every arpeggio note",
				Push: "Cycles MAJ_ARP [g] -> MIN_ARP [y] -> EXT_MAJ [rg] -> EXT_MIN [ry]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=MAJ_ARP, y=MIN_ARP, rg=EXT_MAJ, ry=EXT_MIN)",
			},
		},
		{
			ID:          "third/tune.hex",
			ShortTitle:  "TUNE",
			Title:       "TUNE — Third-Gen Classical Melody CV + Gate Sequencer (JESU, FREUDE, NACHT)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   6,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "1.00 V/oct classical melody sequencer in G major (Bach Jesu, Beethoven An die Freude, Mozart Eine kleine Nachtmusik) with variable-duration note gates & rests on L.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "JESU",
					Title:   "J. S. Bach — Jesu, Joy of Man's Desiring (BWV 147, 72 Notes)",
					Summary: "Plays Bach's flowing 9/8 triplet obbligato (72 notes in G major) as calibrated 1.00 V/oct pitch CV on F + 75%-duty envelope gate pulses on L; K+B = tempo.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "FREUDE",
					Title:   "L. van Beethoven — An die Freude / Ode to Joy (Symphony No. 9)",
					Summary: "Plays Beethoven's 16-bar An die Freude hymn theme in G major (quarters, dotted cadences, halves, and m. 12 syncopation) as 1.00 V/oct CV on F + duration gates on L.",
				},
				{
					Octal:   4,
					LEDSpec: "r",
					Label:   "NACHT",
					Title:   "W. A. Mozart — Eine kleine Nachtmusik (K. 525, I. Allegro)",
					Summary: "Plays Mozart's 10-bar K. 525 opening theme in G major (quarters, dramatic rests, dotted phrases, and 16th-note turns) as 1.00 V/oct CV on F + articulated gates on L.",
				},
			},
			Pins: PinDoc{
				K:    "Tempo knob (summed with B)",
				A:    "Optional 1.00 V/oct key transposition CV (0 V unpatched = G major)",
				B:    "Tempo modulation CV (summed with K)",
				F:    "Calibrated 1.00 V/oct melody pitch CV (-> patch to VCO A)",
				L:    "Variable-duration note gate pulse, LOW on rests (-> patch to MISC ADSR B)",
				Push: "Cycles JESU [g] -> FREUDE [y] -> NACHT [r]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=JESU, y=FREUDE, r=NACHT)",
			},
		},
		{
			ID:          "third/harmonics.hex",
			ShortTitle:  "HARMONICS",
			Title:       "HARMONICS — Third-Gen Additive Sine Multi-VCO (ODD, EVEN, ALL)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   7,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "1.00 V/oct additive sine multi-VCO composing harmonics 1..8 (1 loudest -> 8 softest, Nyquist band-limited) with 50:50 square on L and C > 2.5V sub-octave.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "ODD",
					Title:   "Odd Harmonics 1, 3, 5, 7 (Band-Limited Square / Clarinet)",
					Summary: "Composes 1st, 3rd, 5th, and 7th sine harmonics (1 loudest -> 7 softest) at 1.00 V/oct (pitch = K+A+B; C > 2.5 V halves frequency by -1 octave) + 50:50 square on L.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "EVEN",
					Title:   "Fundamental + Even Harmonics 1, 2, 4, 6, 8 (Octave / Pipe Organ)",
					Summary: "Composes 1st, 2nd, 4th, 6th, and 8th sine harmonics (1 loudest -> 8 softest) at 1.00 V/oct (pitch = K+A+B; C > 2.5 V halves frequency by -1 octave) + 50:50 square on L.",
				},
				{
					Octal:   4,
					LEDSpec: "r",
					Label:   "ALL",
					Title:   "All Harmonics 1, 2, 3, 4, 5, 6, 7, 8 (Band-Limited Saw / Brass)",
					Summary: "Composes all 8 sine harmonics 1..8 (1 loudest -> 8 softest) at 1.00 V/oct (pitch = K+A+B; C > 2.5 V halves frequency by -1 octave) + 50:50 square on L.",
				},
			},
			Pins: PinDoc{
				K:    "Fundamental pitch knob + CV (1.00 V/oct, summed with A+B)",
				A:    "1.00 V/oct fundamental pitch CV input",
				B:    "1.00 V/oct fundamental pitch / FM CV input",
				C:    "Sub-octave gate input: if C > 2.5 V, halves fundamental frequency (-1.00 octave)",
				F:    "Composite harmonic sine audio output (0 .. +4.34 V)",
				L:    "Fundamental-frequency 50:50 square wave output (0 .. +5 V) + white LED",
				Push: "Cycles ODD [g] -> EVEN [y] -> ALL [r]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=ODD, y=EVEN, r=ALL)",
			},
		},
		{
			ID:          "third/fm.hex",
			ShortTitle:  "FM",
			Title:       "FM — Third-Gen Through-Zero Phase-Modulated FM Synth (FM1:1, FM2:1, FM3:1, FM3:2, BELL, FBK)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   8,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "Chowning/DX7 32 kHz through-zero Phase Modulation synth: A sets 1.00 V/oct base pitch (C > 2.5V = -1 octave), K+B sweeps Modulation Index across 6 locked ratios & self-feedback.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "FM1:1",
					Title:   "1:1 FM Ratio (All Harmonics — DX7 Brass / Saw / Bass)",
					Summary: "Modulator = 1.0x carrier (pitch = A; C > 2.5 V halves pitch by -1 octave): K+B sweeps modulation index 0..2pi rad into rich integer harmonics 1,2,3...; F = FM audio, L = carrier square.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "FM2:1",
					Title:   "2:1 FM Ratio (Odd Harmonics — Woodwind / Clarinet / Hollow)",
					Summary: "Modulator = 2.0x carrier (pitch = A; C > 2.5 V halves pitch by -1 octave): K+B sweeps Bessel sidebands across odd harmonics 1,3,5,7...; F = FM audio, L = carrier square.",
				},
				{
					Octal:   3,
					LEDSpec: "yg",
					Label:   "FM3:1",
					Title:   "3:1 FM Ratio (Glassy DX7 Electric Piano / Tine)",
					Summary: "Modulator = 3.0x carrier (pitch = A; C > 2.5 V halves pitch by -1 octave): K+B sweeps crystalline 3:1 tine overtones (patch ADSR into B!); F = FM audio, L = carrier square.",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "FM3:2",
					Title:   "3:2 FM Ratio (Fifth & Sub-Octave Growl)",
					Summary: "Modulator = 1.5x carrier (pitch = A; C > 2.5 V halves pitch by -1 octave): K+B introduces sub-octave fundamental (0.5x) and fifth overtones; F = FM audio, L = carrier square.",
				},
				{
					Octal:   6,
					LEDSpec: "ry",
					Label:   "BELL",
					Title:   "sqrt(2):1 Inharmonic Chowning Ratio (Tubular Bell / Chime)",
					Summary: "Modulator = 1.4142x carrier (pitch = A; C > 2.5 V halves pitch by -1 octave): irrational sqrt(2) ratio creates metallic tubular bells & gongs; F = FM audio, L = carrier square.",
				},
				{
					Octal:   7,
					LEDSpec: "ryg",
					Label:   "FBK",
					Title:   "Single-Operator DX7 Self-Feedback PM (Sine -> Saw -> Roar)",
					Summary: "Carrier (pitch = A; C > 2.5 V = -1 octave) modulates its own phase via 2-sample anti-hunting feedback: K+B morphs smoothly from pure sine -> saw -> bowed brass -> feedback roar.",
				},
			},
			Pins: PinDoc{
				K:    "Modulation index knob (0 = pure sine, CW = deep through-zero FM; summed with B)",
				A:    "1.00 V/oct base carrier frequency CV (55 Hz @ 0 V, 440 Hz @ +3 V; 27.5 Hz if C > 2.5 V)",
				B:    "Modulation index envelope / LFO CV (patch ADSR here for dynamic FM brass/bells!)",
				C:    "Sub-octave gate input: if C > 2.5 V, halves carrier & modulator frequency (-1.00 octave)",
				F:    "Through-zero Phase-Modulated FM analog audio output (0 .. +4.34 V)",
				L:    "50:50 fundamental carrier square wave (0 .. +5 V) + white LED",
				Push: "Cycles FM1:1 [g] -> FM2:1 [y] -> FM3:1 [yg] -> FM3:2 [rg] -> BELL [ry] -> FBK [ryg]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=FM1:1, y=FM2:1, yg=FM3:1, rg=FM3:2, ry=BELL, ryg=FBK)",
			},
		},
		{
			ID:          "third/triangle.hex",
			ShortTitle:  "TRIANGLE",
			Title:       "TRIANGLE — Third-Gen 7-Range Triangle VCO/LFO (880 .. 0.215 Hz, C > 2.5V Halves Freq)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   9,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "7 1.00 V/oct Triangle VCOs/LFOs spaced 2 octaves apart (880 / 2^(2*(0..6)) Hz); K+A+B sets 1.00 V/oct pitch/rate, and C > 2.5V halves frequency (-1 octave).",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "880Hz",
					Title:   "880 Hz Base Triangle VCO (A5; 440 Hz if C > 2.5V)",
					Summary: "Starts at 880.0 Hz (A5) at 0 V + 1.00 V/oct (K+A+B up to 10 kHz); C > 2.5 V halves frequency to 440.0 Hz (-1 oct); F = triangle, L = 50:50 square.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "220Hz",
					Title:   "220 Hz Base Triangle VCO (A3; 110 Hz if C > 2.5V)",
					Summary: "Starts at 220.0 Hz (A3) at 0 V + 1.00 V/oct (K+A+B up to 10 kHz); C > 2.5 V halves frequency to 110.0 Hz (-1 oct); F = triangle, L = 50:50 square.",
				},
				{
					Octal:   3,
					LEDSpec: "yg",
					Label:   "55Hz",
					Title:   "55 Hz Base Triangle VCO (A1; 27.5 Hz if C > 2.5V)",
					Summary: "Starts at 55.0 Hz (A1) at 0 V + 1.00 V/oct (K+A+B, 440 Hz @ +3.00 V); C > 2.5 V halves frequency to 27.5 Hz (-1 oct); F = triangle, L = 50:50 square.",
				},
				{
					Octal:   4,
					LEDSpec: "r",
					Label:   "13.75Hz",
					Title:   "13.75 Hz Fast Triangle LFO / Sub-Audio VCO (6.875 Hz if C > 2.5V)",
					Summary: "Starts at 13.75 Hz at 0 V + 1.00 V/oct (K+A+B -> 278 Hz @ +4.34 V); C > 2.5 V halves frequency to 6.875 Hz (-1 oct); F = triangle, L = 50:50 square.",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "3.44Hz",
					Title:   "3.4375 Hz Medium Triangle LFO (1.71875 Hz if C > 2.5V)",
					Summary: "Starts at 3.4375 Hz at 0 V + 1.00 V/oct (K+A+B -> 69.6 Hz @ +4.34 V); C > 2.5 V halves frequency to 1.71875 Hz (-1 oct); F = triangle, L = 50:50 square.",
				},
				{
					Octal:   6,
					LEDSpec: "ry",
					Label:   "0.86Hz",
					Title:   "0.859375 Hz Slow Triangle LFO (0.4296875 Hz if C > 2.5V)",
					Summary: "Starts at 0.859375 Hz (1.16 s) at 0 V + 1.00 V/oct (K+A+B -> 17.4 Hz @ +4.34 V); C > 2.5 V halves to 0.4296875 Hz (2.33 s); F = triangle, L = 50:50 square.",
				},
				{
					Octal:   7,
					LEDSpec: "ryg",
					Label:   "0.21Hz",
					Title:   "0.21484375 Hz Ultra-Slow Triangle LFO (0.107421875 Hz if C > 2.5V)",
					Summary: "Starts at 0.21484375 Hz (4.65 s) at 0 V + 1.00 V/oct (K+A+B -> 4.35 Hz @ +4.34 V); C > 2.5 V halves to 0.107421875 Hz (9.31 s); F = triangle, L = 50:50 square.",
				},
			},
			Pins: PinDoc{
				K:    "1.00 V/oct pitch / rate knob + patch CV (summed with A + B)",
				A:    "1.00 V/oct pitch / rate CV input",
				B:    "1.00 V/oct pitch / rate CV input",
				C:    "Sub-octave gate input: if C > 2.5 V, halves triangle frequency (-1.00 octave)",
				F:    "Triangle analog wave output (0 .. +4.34 V)",
				L:    "50:50 square/clock wave at the same frequency (0 .. +5 V) + white LED",
				Push: "Cycles 880Hz [g] -> 220Hz [y] -> 55Hz [yg] -> 13.75Hz [r] -> 3.44Hz [rg] -> 0.86Hz [ry] -> 0.21Hz [ryg]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (all 7 modes 1..7 active)",
			},
		},
		{
			ID:          "third/combo.hex",
			ShortTitle:  "COMBO",
			Title:       "COMBO — Third-Gen 7-Chain Multi-Stage Synth & Effects Module ('*' = Knob K Target)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   10,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "7 complete single-chip module chains ('*' marks which internal stage Knob K controls): enveloped Triangle/Sine/External voices, swept Noise->BPF*, echoed Triangle/VCA2, and a triple FM LFO.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "TRI+E*+VCA",
					Title:   "1: tri + adsr* + vca2 (Complete Triangle Synth Voice)",
					Summary: "1.00 V/oct Triangle VCO (pitch = A; C > 2.5 V halves pitch by -1 octave) -> VCA2:A, gated by ADSR* (gate = B > +2.17 V, speed = Knob K) -> VCA2:B; F = enveloped triangle.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "SIN+E*+VCA",
					Title:   "2: sin + adsr* + vca2 (Complete Sine Synth Voice)",
					Summary: "1.00 V/oct Sine VCO (pitch = A; C > 2.5 V halves pitch by -1 octave) -> VCA2:A, gated by ADSR* (gate = B > +2.17 V, speed = Knob K) -> VCA2:B; F = enveloped sine.",
				},
				{
					Octal:   3,
					LEDSpec: "yg",
					Label:   "ADSR*+VCA2",
					Title:   "3: adsr* + vca2 (External Audio Envelope + VCA)",
					Summary: "External audio on A -> VCA2:A, gated by ADSR* (gate = B > +2.17 V, speed = Knob K) -> VCA2:B; F = enveloped audio (ideal downstream of FM or HARMONICS!).",
				},
				{
					Octal:   4,
					LEDSpec: "r",
					Label:   "RAND+BPF*",
					Title:   "4: rand + bpf* (White Noise -> 64 kHz SVF Band-Pass, C -> Resonance Q)",
					Summary: "Full 32 kHz RC4 white noise -> 2x-oversampled State-Variable BPF* (cutoff 35 Hz..8.96 kHz swept by Knob K + B; physical C controls Resonance Q = 2..14); F = resonant wind/surf/percussion.",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "TRI+ECHO*",
					Title:   "5: tri + echo* (1.00 V/Oct Triangle VCO -> Digital Delay)",
					Summary: "1.00 V/oct Triangle VCO (pitch = A+B; C > 2.5 V halves pitch by -1 octave) -> 1,500-sample digital feedback ECHO* (delay 47 ms .. 1.50 s set by Knob K); F = echoed triangle.",
				},
				{
					Octal:   6,
					LEDSpec: "ry",
					Label:   "VCA2+ECHO*",
					Title:   "6: vca2 + echo* (2-Quadrant VCA -> Digital Delay)",
					Summary: "VCA2 (audio = A, envelope/gain = B, K=0) -> 1,500-sample digital feedback ECHO* (delay 47 ms .. 1.50 s set by Knob K); F = enveloped + echoed audio, L = delay loop pulse.",
				},
				{
					Octal:   7,
					LEDSpec: "ryg",
					Label:   "LFO:T+T*+S",
					Title:   "7: lfo_tri + lfo_tri* + lfo_sin (Triple FM LFO, C -> Final B)",
					Summary: "lfo_tri(rate = A+B) -> lfo_tri*(rate = F1 + Knob K) -> lfo_sin(rate = F2 + physical C); F = complex evolving organic LFO contour, L = final LFO square clock.",
				},
			},
			Pins: PinDoc{
				K:    "Controls '*' stage: ADSR speed (1..3), BPF cutoff (4), ECHO delay (5..6), middle LFO rate (7)",
				A:    "Pitch CV (1,2,5), external audio in (3,6), or first LFO rate CV (7)",
				B:    "ADSR gate > +2.17 V (1..3), BPF cutoff CV (4), pitch CV (5), VCA2 gain CV (6), first LFO rate CV (7)",
				C:    "Sub-octave gate (C > 2.5V = -1 octave) in 1,2,5; BPF Resonance Q in 4; final lfo_sin B input in 7",
				F:    "Final chained stage analog audio or LFO CV output (0 .. +4.34 V)",
				L:    "Final stage gate/pulse: audio zero-cross (1..4), echo loop pulse (5..6), final LFO clock (7)",
				Push: "Cycles TRI+E*+VCA [g] -> SIN+E*+VCA [y] -> ADSR*+VCA2 [yg] -> RAND+BPF* [r] -> TRI+ECHO* [rg] -> VCA2+ECHO* [ry] -> LFO:T+T*+S [ryg]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (all 7 modes 1..7 active)",
			},
		},
		{
			ID:          "third/poisson.hex",
			ShortTitle:  "POISSON",
			Title:       "POISSON — Third-Gen Stochastic Poisson Arrival CV/Gate & Windchime Synth (P1/3, P1/5, P1/8, WIND3, WIND5, WIND8)",
			Category:    "Third Generation Modules (Octal RYG + Instant UPDI Mode)",
			Role:        RoleVoice,
			Generation:  3,
			ModuleTag:   12,
			DefaultMode: 1,
			SingleMode:  false,
			Summary:     "Memoryless Poisson arrival random CV + lookahead envelope gate (1/3, 1/5, 1/8 of K+B time scale, capped at 1/2 tone gap), plus 3 self-contained MIN6/9+TRI+ADSR+VCA2 windchime voices.",
			Modes: []ModeSpec{
				{
					Octal:   1,
					LEDSpec: "g",
					Label:   "P1/3",
					Title:   "Poisson Random CV (0..+4.34 V) + 1/3-Scale Lookahead Envelope Gate",
					Summary: "Poisson arrivals at K+B time scale (4.0 s .. 15.6 ms): latches uniform 0..+4.34 V CV on F and raises L for 1/3 of the time scale (or 1/2 of the lookahead gap if the next tone arrives sooner).",
				},
				{
					Octal:   3,
					LEDSpec: "yg",
					Label:   "WIND3",
					Title:   "Long-Ring Windchimes: P1/3 -> MIN6/9 -> TRI(+A; /2 if C > 2.5V) -> ADSR -> VCA2",
					Summary: "Self-contained windchimes driven by P1/3: quantizes each Poisson tone to MIN6/9 (+ A 1V/oct transpose; C > 2.5 V drops -1 octave) into TRI -> fast-attack singing ADSR -> VCA2 on F; gate on L.",
				},
				{
					Octal:   2,
					LEDSpec: "y",
					Label:   "P1/5",
					Title:   "Poisson Random CV (0..+4.34 V) + 1/5-Scale Lookahead Envelope Gate",
					Summary: "Poisson arrivals at K+B time scale (4.0 s .. 15.6 ms): latches uniform 0..+4.34 V CV on F and raises L for 1/5 of the time scale (capped at 1/2 of the lookahead tone gap).",
				},
				{
					Octal:   5,
					LEDSpec: "rg",
					Label:   "WIND5",
					Title:   "Medium Windchimes: P1/5 -> MIN6/9 -> TRI(+A; /2 if C > 2.5V) -> ADSR -> VCA2",
					Summary: "Self-contained windchimes driven by P1/5: quantizes each Poisson tone to MIN6/9 (+ A 1V/oct transpose; C > 2.5 V drops -1 octave) into TRI -> fast-attack singing ADSR -> VCA2 on F; gate on L.",
				},
				{
					Octal:   4,
					LEDSpec: "r",
					Label:   "P1/8",
					Title:   "Poisson Random CV (0..+4.34 V) + 1/8-Scale Lookahead Envelope Gate",
					Summary: "Poisson arrivals at K+B time scale (4.0 s .. 15.6 ms): latches uniform 0..+4.34 V CV on F and raises L for 1/8 of the time scale (capped at 1/2 of the lookahead tone gap).",
				},
				{
					Octal:   6,
					LEDSpec: "ry",
					Label:   "WIND8",
					Title:   "Crisp Short Windchimes: P1/8 -> MIN6/9 -> TRI(+A; /2 if C > 2.5V) -> ADSR -> VCA2",
					Summary: "Self-contained windchimes driven by P1/8: quantizes each Poisson tone to MIN6/9 (+ A 1V/oct transpose; C > 2.5 V drops -1 octave) into TRI -> fast-attack singing ADSR -> VCA2 on F; gate on L.",
				},
			},
			Pins: PinDoc{
				K:    "Poisson time scale / mean inter-arrival interval (4.0 s CCW -> 0.50 s mid -> 62.5 ms CW, summed with B)",
				A:    "Optional 1.00 V/oct upward pitch transpose in WIND3 / WIND5 / WIND8 (0 V = 55 Hz..1.1 kHz MIN6/9)",
				B:    "Poisson arrival rate / wind-gust modulation CV (patch an LFO here for natural wind gusts!)",
				C:    "Sub-octave gate in WIND3 / WIND5 / WIND8: if C > 2.5 V, halves TRI windchime frequency (-1.00 octave)",
				F:    "Latched random voltage 0..+4.34 V (P1/3, P1/5, P1/8) or shaped Windchime audio (WIND3, WIND5, WIND8)",
				L:    "Lookahead-capped envelope gate matching each tone (1/3, 1/5, or 1/8 scale, always >= 1/2 tone gap LOW)",
				Push: "Cycles P1/3 [g] -> P1/5 [y] -> P1/8 [r] -> WIND3 [yg] -> WIND5 [rg] -> WIND8 [ry]",
				LEDs: "Steady octal R/Y/G mode @ 10% PWM (g=P1/3, y=P1/5, r=P1/8, yg=WIND3, rg=WIND5, ry=WIND8)",
			},
		},

		// -----------------------------------------------------------------
		// Oscillators & LFOs (single/*.hex — Green LED @ 10% PWM)
		// -----------------------------------------------------------------
		{
			ID:         "single/vfo_sine.hex",
			ShortTitle: "VFO Sine",
			Title:      "VFO Sine + PWM Pulse (55 Hz .. 1.1+ kHz)",
			Category:   "Oscillators & LFOs (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Audio-rate 1.00 V/oct sine oscillator on F (55 Hz A1 at 0 V, 440 Hz at 3.00 V) + variable-duty pulse wave on L.",
			Pins: PinDoc{
				K:    "Pitch knob + patch CV (1.00 V/oct, summed with A+B)",
				A:    "1.00 V/oct pitch CV input",
				B:    "1.00 V/oct pitch CV / FM input",
				C:    "Pulse duty CV on L (0 V = 50:50 square, +4.34 V = 1:99 narrow)",
				F:    "Sine audio output (0 .. +4.34 V)",
				L:    "Variable-duty pulse wave (0 .. +5 V) + white LED",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/vfo_tri.hex",
			ShortTitle: "VFO Triangle",
			Title:      "VFO Triangle + PWM Pulse (55 Hz .. 1.1+ kHz)",
			Category:   "Oscillators & LFOs (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Audio-rate 1.00 V/oct triangle oscillator on F (55 Hz A1 at 0 V, 440 Hz at 3.00 V) + variable-duty pulse wave on L.",
			Pins: PinDoc{
				K:    "Pitch knob + patch CV (1.00 V/oct, summed with A+B)",
				A:    "1.00 V/oct pitch CV input",
				B:    "1.00 V/oct pitch CV / FM input",
				C:    "Pulse duty CV on L (0 V = 50:50 square, +4.34 V = 1:99 narrow)",
				F:    "Triangle audio output (0 .. +4.34 V)",
				L:    "Variable-duty pulse wave (0 .. +5 V) + white LED",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/lfo_sine.hex",
			ShortTitle: "LFO Sine",
			Title:      "LFO Sine + PWM Clock (0.25 Hz .. 5+ Hz)",
			Category:   "Oscillators & LFOs (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Low-frequency 1.00 V/oct sine modulator on F (0.25 Hz at 0 V, 5.06 Hz at +4.34 V; faster with K+A+B) + gate/clock on L.",
			Pins: PinDoc{
				K:    "LFO rate knob + patch CV (1.00 V/oct, summed with A+B)",
				A:    "Rate CV input (1.00 V/oct)",
				B:    "Rate CV input (1.00 V/oct)",
				C:    "Gate duty CV on L (0 V = 50:50, +4.34 V = 1:99 trigger)",
				F:    "Smooth LFO sine CV (0 .. +4.34 V)",
				L:    "LFO clock / gate pulse (0 .. +5 V) + white LED",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/lfo_tri.hex",
			ShortTitle: "LFO Triangle",
			Title:      "LFO Triangle + PWM Clock (0.25 Hz .. 5+ Hz)",
			Category:   "Oscillators & LFOs (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Low-frequency 1.00 V/oct linear triangle sweep on F (0.25 Hz at 0 V, 5.06 Hz at +4.34 V) + gate/clock on L.",
			Pins: PinDoc{
				K:    "LFO rate knob + patch CV (1.00 V/oct, summed with A+B)",
				A:    "Rate CV input (1.00 V/oct)",
				B:    "Rate CV input (1.00 V/oct)",
				C:    "Gate duty CV on L (0 V = 50:50, +4.34 V = 1:99 trigger)",
				F:    "Linear LFO triangle CV (0 .. +4.34 V)",
				L:    "LFO clock / gate pulse (0 .. +5 V) + white LED",
				LEDs: "Steady Green (10% PWM)",
			},
		},

		// -----------------------------------------------------------------
		// Filters, VCAs & Audio Effects (single/*.hex — Green LED @ 10% PWM)
		// -----------------------------------------------------------------
		{
			ID:         "single/vcf.hex",
			ShortTitle: "Wavelet VCF",
			Title:      "VCF — Wavelet Bandpass Filter (31 Hz .. 4 kHz)",
			Category:   "Filters, VCAs & Effects (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Resonant 8-tap wavelet bandpass convolution filter (+1,+2,+2,+1,-1,-2,-2,-1) across a 1,024-sample history buffer.",
			Pins: PinDoc{
				K:    "Cutoff frequency knob (summed with B)",
				A:    "Audio input to filter",
				B:    "Cutoff frequency CV (e.g. LFO or ADSR envelope)",
				F:    "Filtered audio output (centered at +2.17 V)",
				L:    "Zero-crossing square wave (F > mid-rail)",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/vca_2q.hex",
			ShortTitle: "2-Quad VCA",
			Title:      "2-Quadrant VCA (Unsigned Envelope / Volume)",
			Category:   "Filters, VCAs & Effects (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Classic unipolar synthesizer VCA: dead silent when B=0 and K=0; an ADSR envelope on B opens gain 0..100%, and K adds manual level/bias.",
			Pins: PinDoc{
				K:    "Manual gain / drone level (turn fully CCW for pure envelope control)",
				A:    "AC audio input (centered around +2.17 V)",
				B:    "Envelope / unipolar gain CV (0 .. +4.34 V)",
				F:    "Amplitude-modulated audio output",
				L:    "Positive half-cycle indicator (output > mid-rail)",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/vca_4q.hex",
			ShortTitle: "4-Quad VCA",
			Title:      "4-Quadrant VCA / Ring Modulator (Signed B - K)",
			Category:   "Filters, VCAs & Effects (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Bipolar four-quadrant multiplier (ring modulator): multiplies AC audio on A by signed gain (B - K), inverting phase when B < K.",
			Pins: PinDoc{
				K:    "Zero-crossing balance / carrier offset (set mid-scale for ring mod)",
				A:    "Audio input 1 (carrier, centered at +2.17 V)",
				B:    "Modulator audio or bipolar CV (multiplies by B - K)",
				F:    "Ring-modulated / bipolar VCA audio output",
				L:    "Positive half-cycle pulse (output > mid-rail)",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/echo.hex",
			ShortTitle: "Digital Echo",
			Title:      "Digital Echo / Feedback Delay (47 ms .. 1.5 s)",
			Category:   "Filters, VCAs & Effects (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "1,500-sample digital feedback delay line: clean 47 ms slapback at low K+B up to gritty lo-fi 1.50 s tape/bucket-brigade echo.",
			Pins: PinDoc{
				K:    "Echo delay time / sample-rate stretch (summed with B)",
				A:    "Audio input",
				B:    "Delay time modulation CV",
				F:    "50/50 dry+feedback delayed audio output",
				L:    "Delay loop tempo pulse (HIGH for first 1/8th of buffer)",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/random_noise.hex",
			ShortTitle: "Random Noise",
			Title:      "Random Noise & Stepped Random CV (RC4)",
			Category:   "Filters, VCAs & Effects (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "RC4 pseudo-random generator: full 32 kHz white noise when K is low; stepped random S&H voltages down to ~48 Hz as K turns up.",
			Pins: PinDoc{
				K:    "Noise sample-hold divider (CCW = 32 kHz white noise, CW = slow stepped random)",
				F:    "Random noise / stepped random CV (0 .. +4.34 V)",
				L:    "Random sparse trigger pulses (HIGH when byte > 240)",
				LEDs: "Steady Green (10% PWM)",
			},
		},

		// -----------------------------------------------------------------
		// Envelopes & CV Utilities (single/*.hex — Green LED @ 10% PWM)
		// -----------------------------------------------------------------
		{
			ID:         "single/envelope.hex",
			ShortTitle: "ADSR Envelope",
			Title:      "ADSR Envelope Generator",
			Category:   "Envelopes & CV Utilities (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Gate-triggered Attack-Decay-Sustain-Release envelope generator (1/4 sustain level, 10 ms .. 410 ms attack scaled by K).",
			Pins: PinDoc{
				K:    "Attack / Decay / Release duration knob (CCW = snappy, CW = slow)",
				B:    "Gate input (triggers Attack when B > +2.17 V; Releases when LOW)",
				F:    "Unipolar ADSR envelope CV output (0 .. +4.34 V -> patch to VCA/VCF B)",
				L:    "Gate repeat indicator (mirrors active gate)",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/sample_hold.hex",
			ShortTitle: "Sample & Hold",
			Title:      "Sample & Hold / Track & Hold",
			Category:   "Envelopes & CV Utilities (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Tracks analog input A onto F whenever (B + K) >= 88% full-scale, and freezes/holds the last voltage when LOW.",
			Pins: PinDoc{
				K:    "Trigger threshold bias (set just below threshold to sample on narrow L pulses)",
				A:    "Signal or CV to sample (e.g. Random Noise, LFO, VFO)",
				B:    "Sample clock / trigger gate input",
				F:    "Held voltage output (0 .. +4.34 V)",
				L:    "HIGH while holding, LOW while sampling",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/slew.hex",
			ShortTitle: "Slew / Glide",
			Title:      "Slew Limiter / Portamento Glide",
			Category:   "Envelopes & CV Utilities (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Limits how fast F can move toward input A (~680 ms slow portamento at K=0 up to 0.25 ms fast tracking at K=max).",
			Pins: PinDoc{
				K:    "Glide speed (CCW = slow ~680 ms portamento, CW = instant)",
				A:    "Target pitch CV or gate signal",
				B:    "Glide speed modulation CV (summed with K)",
				F:    "Slewed / smoothed CV output",
				L:    "HIGH while actively slewing toward A",
				LEDs: "Steady Green (10% PWM)",
			},
		},

		// -----------------------------------------------------------------
		// 1V/Oct Pitch Quantizers & Arpeggiators (single/*.hex — Green LED @ 10% PWM)
		// -----------------------------------------------------------------
		{
			ID:         "single/quant_chromatic.hex",
			ShortTitle: "Quant Chromatic",
			Title:      "Quantizer — Chromatic (12-Tone 1V/oct)",
			Category:   "Pitch Quantizers & Arpeggiators (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Snaps continuous 0..+4.34 V input CV to the nearest exact 12-TET chromatic semitone (53 notes, 1.00 V/oct) with hysteresis.",
			Pins: PinDoc{
				A:    "1.00 V/oct pitch CV input (summed with B)",
				B:    "Secondary pitch / transpose CV input",
				F:    "Quantized 1.00 V/oct pitch CV output",
				L:    "15 ms trigger pulse on every note change",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/quant_major.hex",
			ShortTitle: "Quant Major",
			Title:      "Quantizer — Major Scale (K = Tonic)",
			Category:   "Pitch Quantizers & Arpeggiators (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Snaps input CV to the 7-note diatonic Major scale {0,2,4,5,7,9,11} above the tonic key set by K (+ C).",
			Pins: PinDoc{
				K:    "Tonic key selector (0..11 semitones, summed with C)",
				A:    "1.00 V/oct pitch CV input (summed with B)",
				B:    "Secondary pitch CV input",
				C:    "Tonic modulation CV",
				F:    "Quantized Major-scale 1.00 V/oct CV",
				L:    "15 ms trigger pulse on every note change",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/quant_maj_penta.hex",
			ShortTitle: "Quant Maj Penta",
			Title:      "Quantizer — Major Pentatonic (K = Tonic)",
			Category:   "Pitch Quantizers & Arpeggiators (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Snaps input CV to the 5-note Major Pentatonic scale {0,2,4,7,9} above the tonic key set by K (+ C).",
			Pins: PinDoc{
				K:    "Tonic key selector (0..11 semitones, summed with C)",
				A:    "1.00 V/oct pitch CV input (summed with B)",
				B:    "Secondary pitch CV input",
				C:    "Tonic modulation CV",
				F:    "Quantized Major-Pentatonic 1.00 V/oct CV",
				L:    "15 ms trigger pulse on every note change",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/quant_min_penta.hex",
			ShortTitle: "Quant Min Penta",
			Title:      "Quantizer — Minor Pentatonic (K = Tonic)",
			Category:   "Pitch Quantizers & Arpeggiators (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Snaps input CV to the 5-note Minor Pentatonic scale {0,3,5,7,10} above the tonic key set by K (+ C).",
			Pins: PinDoc{
				K:    "Tonic key selector (0..11 semitones, summed with C)",
				A:    "1.00 V/oct pitch CV input (summed with B)",
				B:    "Secondary pitch CV input",
				C:    "Tonic modulation CV",
				F:    "Quantized Minor-Pentatonic 1.00 V/oct CV",
				L:    "15 ms trigger pulse on every note change",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/quant_min_12356.hex",
			ShortTitle: "Quant Min 12356",
			Title:      "Quantizer — Minor 1,2,b3,5,b6 Scale (K = Tonic)",
			Category:   "Pitch Quantizers & Arpeggiators (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Snaps input CV to degrees 1, 2, 3, 5, 6 of natural minor {0,2,3,7,8} (aeolian pentatonic / Hirajoshi) in tonic K (+ C).",
			Pins: PinDoc{
				K:    "Tonic key selector (0..11 semitones, summed with C)",
				A:    "1.00 V/oct pitch CV input (summed with B)",
				B:    "Secondary pitch CV input",
				C:    "Tonic modulation CV",
				F:    "Quantized Minor-12356 1.00 V/oct CV",
				L:    "15 ms trigger pulse on every note change",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/arp_major.hex",
			ShortTitle: "Major Arpeggio",
			Title:      "Arpeggiator — Major Triad + Octave (K = Rate)",
			Category:   "Pitch Quantizers & Arpeggiators (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Steps root + {0, +4, +7, +12} semitones at 1..24 notes/sec (set by K+C) over the chromatically quantized root on A+B.",
			Pins: PinDoc{
				K:    "Arpeggio speed (1 .. 24 notes/sec, summed with C)",
				A:    "Root note 1.00 V/oct CV input (summed with B)",
				B:    "Root transpose CV input",
				C:    "Arpeggio rate CV input",
				F:    "Arpeggiated 1.00 V/oct pitch CV (-> VFO A)",
				L:    "75%-duty note gate output (-> Envelope B)",
				Push: "Resets arpeggio to step 0",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/arp_minor.hex",
			ShortTitle: "Minor Arpeggio",
			Title:      "Arpeggiator — Minor Triad + Octave (K = Rate)",
			Category:   "Pitch Quantizers & Arpeggiators (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Steps root + {0, +3, +7, +12} semitones at 1..24 notes/sec (set by K+C) over the chromatically quantized root on A+B.",
			Pins: PinDoc{
				K:    "Arpeggio speed (1 .. 24 notes/sec, summed with C)",
				A:    "Root note 1.00 V/oct CV input (summed with B)",
				B:    "Root transpose CV input",
				C:    "Arpeggio rate CV input",
				F:    "Arpeggiated 1.00 V/oct pitch CV (-> VFO A)",
				L:    "75%-duty note gate output (-> Envelope B)",
				Push: "Resets arpeggio to step 0",
				LEDs: "Steady Green (10% PWM)",
			},
		},

		// -----------------------------------------------------------------
		// Sequencers & Distributed Song Voices (single/*.hex — Green LED @ 10% PWM)
		// -----------------------------------------------------------------
		{
			ID:         "single/jesu.hex",
			ShortTitle: "Jesu Sequencer",
			Title:      "Jesu, Joy of Man's Desiring — 72-Note CV+Gate",
			Category:   "Sequencers & Tritone Voices (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Plays Bach's 72-note melody as calibrated 1.00 V/oct pitch CV on F plus a 75%-duty envelope gate on L. PUSH restarts from note 1.",
			Pins: PinDoc{
				K:    "Tempo knob (summed with B)",
				B:    "Tempo modulation CV",
				F:    "1.00 V/oct melody pitch CV (-> patch to VFO A)",
				L:    "75% note gate (-> patch to Envelope B)",
				Push: "Restarts melody from note 0",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/robots_t.hex",
			ShortTitle: "Robots TX (G)",
			Title:      "Tritone 'The Robots' UART Broadcaster (Green LED)",
			Category:   "Sequencers & Tritone Voices (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Broadcasts 3-voice 20 ms UART frames (33.2 s Kraftwerk excerpt) out of M at 250,000 baud 8N2 positive logic (-> TIE -> C on X,Y,Z).",
			Pins: PinDoc{
				L:    "Pulses white LED on active 50 Hz music frames",
				M:    "250k-baud 8N2 UART packet broadcast (-> patch via TIE to X/Y/Z input C)",
				Push: "Restarts song from frame 0",
				LEDs: "Steady Green (10% PWM) + white L & M active",
			},
		},
		{
			ID:         "single/tritone_ch0.hex",
			ShortTitle: "Tritone Ch 0",
			Title:      "Tritone UART Sine Receiver — Voice 0 (Low/Bass)",
			Category:   "Sequencers & Tritone Voices (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Locked to Voice 0 of the 250k-baud UART packet stream on C; synthesizes continuous-phase sine audio on F without pushbutton setup.",
			Pins: PinDoc{
				C:    "250k-baud 8N2 positive-logic UART input (from broadcaster M via TIE)",
				F:    "Voice 0 sine audio output (-> mix into AUD J5)",
				L:    "Lights white LED when Voice 0 amplitude >= 8",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/tritone_ch1.hex",
			ShortTitle: "Tritone Ch 1",
			Title:      "Tritone UART Sine Receiver — Voice 1 (Mid)",
			Category:   "Sequencers & Tritone Voices (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Locked to Voice 1 of the 250k-baud UART packet stream on C; synthesizes continuous-phase sine audio on F without pushbutton setup.",
			Pins: PinDoc{
				C:    "250k-baud 8N2 positive-logic UART input (from broadcaster M via TIE)",
				F:    "Voice 1 sine audio output (-> mix into AUD J5)",
				L:    "Lights white LED when Voice 1 amplitude >= 8",
				LEDs: "Steady Green (10% PWM)",
			},
		},
		{
			ID:         "single/tritone_ch2.hex",
			ShortTitle: "Tritone Ch 2",
			Title:      "Tritone UART Sine Receiver — Voice 2 (High/Lead)",
			Category:   "Sequencers & Tritone Voices (Single, Green LED)",
			Role:       RoleVoice,
			SingleMode: true,
			Summary:    "Locked to Voice 2 of the 250k-baud UART packet stream on C; synthesizes continuous-phase sine audio on F without pushbutton setup.",
			Pins: PinDoc{
				C:    "250k-baud 8N2 positive-logic UART input (from broadcaster M via TIE)",
				F:    "Voice 2 sine audio output (-> mix into AUD J5)",
				L:    "Lights white LED when Voice 2 amplitude >= 8",
				LEDs: "Steady Green (10% PWM)",
			},
		},

		// -----------------------------------------------------------------
		// Multi-Mode Pushbutton Bundles (root *.hex — R/Y/G LEDs Active)
		// -----------------------------------------------------------------
		{
			ID:         "vfo1.hex",
			ShortTitle: "vfo1 (4-Mode)",
			Title:      "vfo1.hex — 4-Mode LFO/VFO Bundle (PUSH + RYG)",
			Category:   "Multi-Mode Pushbutton Bundles (RYG Active)",
			Role:       RoleVoice,
			SingleMode: false,
			Summary:    "4 pushbutton-cycled oscillator modes: LFO Sine (RY), LFO Tri (R), VFO Sine (YG), VFO Tri (G) + variable-duty pulse on L.",
			Pins: PinDoc{
				K:    "1.00 V/oct pitch knob + CV (summed with A+B)",
				A:    "1.00 V/oct pitch CV",
				B:    "1.00 V/oct pitch CV",
				C:    "Pulse duty CV for L (50:50 .. 1:99)",
				F:    "Sine or Triangle analog output",
				L:    "Variable-duty pulse wave",
				Push: "Cycles LFO Sine -> LFO Tri -> VFO Sine -> VFO Tri",
				LEDs: "R/Y/G steady mode color @ 20% PWM",
			},
		},
		{
			ID:         "mod2.hex",
			ShortTitle: "mod2 (8-Mode)",
			Title:      "mod2.hex — 8-Mode FX/Filter/Env/Jesu Bundle (PUSH + RYG)",
			Category:   "Multi-Mode Pushbutton Bundles (RYG Active)",
			Role:       RoleVoice,
			SingleMode: false,
			Summary:    "8 pushbutton modes: 0=Echo, 1=Noise, 2=VCF, 3=4Q-VCA, 4=Envelope, 5=Sample-Hold, 6=Slew, 7=Jesu. Blinks 3-bit code on RYG at 2 Hz.",
			Pins: PinDoc{
				K:    "Mode parameter (Delay / Noise rate / Cutoff / Gain / ADR / Slew / Tempo)",
				A:    "Audio or CV input (Echo, VCF, 4Q-VCA, S&H, Slew)",
				B:    "Modulation CV or Gate input",
				F:    "Processed audio or generated CV output",
				L:    "Mode gate / trigger / zero-crossing output",
				Push: "Steps modes 0 (000) .. 7 (111)",
				LEDs: "Flashes 3-bit mode number 000..111 at 2 Hz (10% PWM)",
			},
		},
		{
			ID:         "mod3.hex",
			ShortTitle: "mod3 (7-Mode)",
			Title:      "mod3.hex — 7-Mode Scale Quantizer & Arp Bundle (PUSH + RYG)",
			Category:   "Multi-Mode Pushbutton Bundles (RYG Active)",
			Role:       RoleVoice,
			SingleMode: false,
			Summary:    "7 pushbutton pitch modes: 1=Chromatic, 2=Major, 3=Maj Penta, 4=Min Penta, 5=Min 1-2-3-5-6, 6=Maj Arp, 7=Min Arp.",
			Pins: PinDoc{
				K:    "Tonic key (Modes 2..5) or Arpeggio rate (Modes 6..7), summed with C",
				A:    "1.00 V/oct pitch CV input (summed with B)",
				B:    "Secondary pitch CV",
				C:    "Tonic / rate CV",
				F:    "Quantized / arpeggiated 1.00 V/oct CV",
				L:    "15 ms note-change trigger (1..5) or 75% arp gate (6..7)",
				Push: "Steps modes 1 (001) .. 7 (111)",
				LEDs: "Flashes 3-bit mode number 001..111 at 2 Hz (10% PWM)",
			},
		},
		{
			ID:         "tritone_player.hex",
			ShortTitle: "Tritone RX (3Ch)",
			Title:      "tritone_player.hex — 3-Ch Tritone Receiver (PUSH + RYG)",
			Category:   "Multi-Mode Pushbutton Bundles (RYG Active)",
			Role:       RoleVoice,
			SingleMode: false,
			Summary:    "UART Tritone receiver booting in Ch 0 (Red); press PUSH to cycle Ch 0 (Red) -> Ch 1 (Yellow) -> Ch 2 (Green).",
			Pins: PinDoc{
				C:    "250k-baud 8N2 positive-logic UART input",
				F:    "Selected channel sine audio output",
				L:    "Lights when channel amplitude >= 8",
				Push: "Cycles Voice 0 (Red) -> Voice 1 (Yellow) -> Voice 2 (Green)",
				LEDs: "R, Y, or G shows active voice @ 10% PWM",
			},
		},
		{
			ID:         "robots_t.hex",
			ShortTitle: "Robots TX (RYG)",
			Title:      "robots_t.hex — Tritone 'The Robots' Broadcaster (RYG Active)",
			Category:   "Multi-Mode Pushbutton Bundles (RYG Active)",
			Role:       RoleVoice,
			SingleMode: false,
			Summary:    "Broadcasts 3-voice 20 ms UART frames on M at 250k baud 8N2 while showing active voices 0/1/2 on Red/Yellow/Green LEDs.",
			Pins: PinDoc{
				L:    "50 Hz loud-frame pulse",
				M:    "250k-baud 8N2 positive-logic UART output (-> TIE -> C on X,Y,Z)",
				Push: "Restarts song from frame 0",
				LEDs: "R/Y/G flash with Voice 0/1/2 activity @ 10% PWM",
			},
		},
	}
}

func defaultPresets() []BoardPreset {
	return []BoardPreset{
		{
			ID:          "subtractive-synth",
			Title:       "Classic Subtractive Voice + Scope",
			Description: "VFO Triangle (X) -> Wavelet VCF (Y) -> 2-Quadrant VCA (Z) <- ADSR Envelope (T) + Dual Scope (D)",
			PatchNotes:  "Patch X:F -> Y:A, Y:F -> Z:A, T:F -> Z:B (and optionally T:F -> Y:B), clock/gate -> T:B, Z:F -> AUD & SCOPE A.",
			Targets: map[string]string{
				"X": "single/vfo_tri.hex",
				"Y": "single/vcf.hex",
				"Z": "single/vca_2q.hex",
				"T": "single/envelope.hex",
				"D": "scope.hex",
			},
		},
		{
			ID:          "jesu-chorale",
			Title:       "Bach 'Jesu' Complete Voice + Scope",
			Description: "Jesu Sequencer (X) driving VFO Sine (Y), ADSR Envelope (T), and 2Q VCA (Z) + Dual Scope (D)",
			PatchNotes:  "Patch X:F -> Y:A (1V/oct pitch), X:L -> T:B (gate), Y:F -> Z:A (audio), T:F -> Z:B (envelope, with Z knob K fully CCW), Z:F -> AUD & SCOPE A.",
			Targets: map[string]string{
				"X": "single/jesu.hex",
				"Y": "single/vfo_sine.hex",
				"Z": "single/vca_2q.hex",
				"T": "single/envelope.hex",
				"D": "scope.hex",
			},
		},
		{
			ID:          "arp-vcf-echo",
			Title:       "Minor Arpeggiator + VCF + Tape Echo",
			Description: "Minor Arp (X) -> VFO Triangle (Y) -> Wavelet VCF (Z) -> Digital Echo (T) + Dual Scope (D)",
			PatchNotes:  "Patch X:F -> Y:A, Y:F -> Z:A, Z:F -> T:A, T:F -> AUD & SCOPE A.",
			Targets: map[string]string{
				"X": "single/arp_minor.hex",
				"Y": "single/vfo_tri.hex",
				"Z": "single/vcf.hex",
				"T": "single/echo.hex",
				"D": "scope.hex",
			},
		},
		{
			ID:          "tritone-robots-single",
			Title:       "Kraftwerk 'The Robots' 3-Voice Orchestra (No Button Needed!)",
			Description: "Fixed Voice 0, 1, 2 receivers on X, Y, Z + Robots UART broadcaster on T (steady Green LED)",
			PatchNotes:  "Patch T:M -> TIE -> X:C, Y:C, Z:C; mix X:F, Y:F, Z:F into AUD (J5) and SCOPE IN.",
			Targets: map[string]string{
				"X": "single/tritone_ch0.hex",
				"Y": "single/tritone_ch1.hex",
				"Z": "single/tritone_ch2.hex",
				"T": "single/robots_t.hex",
				"D": "scope.hex",
			},
		},
		{
			ID:          "multimode-playground",
			Title:       "Multi-Mode Pushbutton Playground",
			Description: "Multi-mode bundles vfo1 (X, T), mod2 (Y), mod3 (Z), and Dual Scope (D)",
			PatchNotes:  "Use each module's PUSH button and R/Y/G LEDs to explore modes interactively on the panel.",
			Targets: map[string]string{
				"X": "vfo1.hex",
				"Y": "mod2.hex",
				"Z": "mod3.hex",
				"T": "vfo1.hex",
				"D": "scope.hex",
			},
		},
		{
			ID:          "vcf-noise-fft",
			Title:       "Wavelet Filter Lab + 50 Hz..15 kHz FFT Analyzer",
			Description: "Random Noise (X) -> Wavelet VCF (Y) <- LFO Sine (Z) + VFO Triangle (T) + FFT Spectrum (D)",
			PatchNotes:  "Patch X:F -> Y:A (noise into filter), Z:F -> Y:B (LFO filter sweep), Y:F -> SCOPE IN A & AUD (watch resonant peak sweep live on FFT!).",
			Targets: map[string]string{
				"X": "single/random_noise.hex",
				"Y": "single/vcf.hex",
				"Z": "single/lfo_sine.hex",
				"T": "single/vfo_tri.hex",
				"D": "fft.hex",
			},
		},
		{
			ID:          "all-idle",
			Title:       "All Quiet / Standby",
			Description: "Parks X, Y, Z, T, and D in quiet standby (all LEDs and OLED off)",
			PatchNotes:  "Safe quiet state with zero LED glare and mid-rail DC outputs.",
			Targets: map[string]string{
				"X": "single/idle.hex",
				"Y": "single/idle.hex",
				"Z": "single/idle.hex",
				"T": "single/idle.hex",
				"D": "single/idle.hex",
			},
		},
	}
}
