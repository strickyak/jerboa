// Package fritz implements a pure-Go "Fritzing"-style patch wiring diagram
// generator for the jerboa-1616-four modular synthesizer PCB.
package fritz

import (
	"bytes"
	_ "embed"
	"fmt"
	"image"
	"image/draw"
	"image/png"
)

//go:embed pcb_top.png
var embeddedPCBTopPNG []byte

// Physical PCB dimensions (4.0" x 5.0" = 101.60 mm x 127.00 mm) and exact
// orthographic top-down Edge.Cuts pixel bounds inside embedded pcb_top.png
// (1176 x 1488 px, ~11.387 px/mm).
const (
	PCBWidthMM  = 101.60
	PCBHeightMM = 127.00

	PCBLeftPx   = 9.0
	PCBRightPx  = 1166.0
	PCBTopPx    = 21.0
	PCBBottomPx = 1467.0

	ScaleXPxPerMM = (PCBRightPx - PCBLeftPx) / PCBWidthMM
	ScaleYPxPerMM = (PCBBottomPx - PCBTopPx) / PCBHeightMM
)

// MMToPx converts board coordinates in millimeters (origin = top-left corner of
// Edge.Cuts) to floating-point pixel coordinates in pcb_top.png.
func MMToPx(xMM, yMM float64) (float64, float64) {
	return PCBLeftPx + xMM*ScaleXPxPerMM, PCBTopPx + yMM*ScaleYPxPerMM
}

// RectMM represents an axis-aligned rectangle in board millimeters.
type RectMM struct {
	X0, Y0, X1, Y1 float64
}

// Post represents one physical 0.1" (2.54 mm) vertical square male header post.
type Post struct {
	GlobalIdx int     // 0..111 unique index across the entire board
	HeaderRef string  // e.g. "J101", "J7", "J5", "J2"
	PinNum    int     // 1..8 KiCad pad number (odd = left col, even = right col)
	XMM, YMM  float64 // Exact board coordinates in mm
	XPx, YPx  float64 // Exact image coordinates in pixels
}

// TerminalKind categorizes logical patchable signals for semantic wire coloring
// and spotlight highlighting.
type TerminalKind int

const (
	KindSignal TerminalKind = iota
	KindPower5V
	KindGround0V
	KindTie
	KindScope
	KindAudio
)

// Terminal represents a logical patchable signal on the board (which maps to
// 2, 4, or 8 electrically tied or summed physical male posts).
type Terminal struct {
	ID        string       // Canonical ID: e.g. "F(X)", "A(Y)", "A(scope-in)", "L(audio-in)", "+5V", "0V", "L(tie1)"
	ShortName string       // Compact badge name: e.g. "F", "A", "SCOPE A", "AUDIO L", "+5V", "0V"
	PinTag    string       // Ultra-short silkscreen pin tag drawn above wires: e.g. "F", "A", "B", "C", "L", "R", "+5V", "0V"
	LabelMM   [2]float64   // Board (x, y) mm of this terminal's silkscreen pin label
	Region    string       // "X", "Y", "Z", "T", "D", or ""
	HeaderRef string       // KiCad header designator ("J1".."J5", "J7", "J101".."J402")
	Kind      TerminalKind // Semantic category
	Posts     []Post       // Ordered physical posts belonging to this terminal (len = 2, 4, or 8)
}

// HeaderDef describes one of the fourteen 2x4 SMD male patching headers.
type HeaderDef struct {
	Ref         string // KiCad reference ("J1".."J5", "J7", "J101".."J402")
	Label       string // Human description ("X INPUTS", "SCOPE IN", etc.)
	CenterXMM   float64
	CenterYMM   float64
	SpotlightMM RectMM // Bounding box covering both the 2x4 header and its silkscreen labels
	Posts       [8]Post
}

// RegionDef describes one of the five programmable MCU regions (X, Y, Z, T, D).
type RegionDef struct {
	Name        string     // "X", "Y", "Z", "T", or "D"
	OriginXMM   float64    // Top-left X of quadrant (for X, Y, Z, T)
	OriginYMM   float64    // Top-left Y of quadrant
	BadgeRectMM RectMM     // Open IC band between top controls and bottom headers for module label badge
	LetterSpot  RectMM     // Silkscreen region letter ('X', 'Y', 'Z', 'T', 'D')
	RYGSpot     RectMM     // R/Y/G LED block spotlight (zero for D)
	HasRYG      bool       // True for X, Y, Z, T
	LEDsMM      [3][2]float64 // [0]=R (bit 2=4), [1]=Y (bit 1=2), [2]=G (bit 0=1) in board mm
	OutLLEDMM   [2]float64 // White L LED coordinate in board mm
	OutMLEDMM   [2]float64 // White M LED coordinate in board mm
}

// BoardLayout holds the complete physical coordinate model of jerboa-1616-four.
type BoardLayout struct {
	Headers   []HeaderDef
	HeaderMap map[string]*HeaderDef
	Terminals map[string]*Terminal // Keyed by canonical ID
	Aliases   map[string]string    // Lowercase normalized alias -> canonical Terminal.ID
	Regions   map[string]*RegionDef
	TieOrder  []string // Canonical IDs of the four 4-pin tie strips: L(tie1), R(tie1), L(tie2), R(tie2)
}

// Standard 2x4 vertical SMD male header post offsets (mm) relative to header center:
//
//	Pin 1 (-1.27, -3.81) | Pin 2 (+1.27, -3.81)
//	Pin 3 (-1.27, -1.27) | Pin 4 (+1.27, -1.27)
//	Pin 5 (-1.27, +1.27) | Pin 6 (+1.27, +1.27)
//	Pin 7 (-1.27, +3.81) | Pin 8 (+1.27, +3.81)
var pin2x4OffsetsMM = [8][2]float64{
	{-1.27, -3.81}, {+1.27, -3.81},
	{-1.27, -1.27}, {+1.27, -1.27},
	{-1.27, +1.27}, {+1.27, +1.27},
	{-1.27, +3.81}, {+1.27, +3.81},
}

// DefaultBoard builds the exact physical pin & region geometry of jerboa-1616-four.
func DefaultBoard() *BoardLayout {
	b := &BoardLayout{
		HeaderMap: make(map[string]*HeaderDef),
		Terminals: make(map[string]*Terminal),
		Aliases:   make(map[string]string),
		Regions:   make(map[string]*RegionDef),
		TieOrder:  []string{"L(tie1)", "R(tie1)", "L(tie2)", "R(tie2)"},
	}

	nextGlobal := 0
	addHeader := func(ref, label string, cx, cy float64, spot RectMM) *HeaderDef {
		var h HeaderDef
		h.Ref = ref
		h.Label = label
		h.CenterXMM = cx
		h.CenterYMM = cy
		h.SpotlightMM = spot
		for i := 0; i < 8; i++ {
			xmm := cx + pin2x4OffsetsMM[i][0]
			ymm := cy + pin2x4OffsetsMM[i][1]
			xpx, ypx := MMToPx(xmm, ymm)
			h.Posts[i] = Post{
				GlobalIdx: nextGlobal,
				HeaderRef: ref,
				PinNum:    i + 1,
				XMM:       xmm,
				YMM:       ymm,
				XPx:       xpx,
				YPx:       ypx,
			}
			nextGlobal++
		}
		b.Headers = append(b.Headers, h)
		ptr := &b.Headers[len(b.Headers)-1]
		b.HeaderMap[ref] = ptr
		return ptr
	}

	regTerm := func(t *Terminal, aliases ...string) {
		b.Terminals[t.ID] = t
		b.Aliases[normKey(t.ID)] = t.ID
		for _, a := range aliases {
			b.Aliases[normKey(a)] = t.ID
		}
	}

	// -----------------------------------------------------------------------
	// 1. Common Region 6-Header Patch Row (y = 38.50 mm)
	// -----------------------------------------------------------------------
	j1 := addHeader("J1", "0V (330R)", 11.80, 38.50, RectMM{4.8, 25.2, 18.8, 50.2})
	j2 := addHeader("J2", "5V (330R)", 27.40, 38.50, RectMM{20.4, 25.2, 34.4, 50.2})
	j3 := addHeader("J3", "TIE 1 (L4|R4)", 43.00, 38.50, RectMM{36.6, 29.4, 49.4, 48.4})
	j4 := addHeader("J4", "TIE 2 (L4|R4)", 58.60, 38.50, RectMM{52.2, 29.4, 65.0, 48.4})
	j7 := addHeader("J7", "SCOPE IN (A|B)", 74.20, 38.50, RectMM{67.8, 29.2, 80.6, 50.2})
	j5 := addHeader("J5", "AUDIO IN (L4|R4)", 89.80, 38.50, RectMM{83.2, 25.2, 96.4, 50.2})

	regTerm(&Terminal{
		ID:        "0V",
		ShortName: "0V",
		PinTag:    "0V",
		LabelMM:   [2]float64{11.80, 48.50},
		HeaderRef: "J1",
		Kind:      KindGround0V,
		Posts:     append([]Post(nil), j1.Posts[:]...),
	}, "0v", "gnd", "ground", "0v(330r)", "j1")

	regTerm(&Terminal{
		ID:        "+5V",
		ShortName: "+5V",
		PinTag:    "+5V",
		LabelMM:   [2]float64{27.40, 48.50},
		HeaderRef: "J2",
		Kind:      KindPower5V,
		Posts:     append([]Post(nil), j2.Posts[:]...),
	}, "+5v", "5v", "+5", "5v(330r)", "vcc", "j2")

	leftCol := func(h *HeaderDef) []Post {
		return []Post{h.Posts[0], h.Posts[2], h.Posts[4], h.Posts[6]} // Pins 1, 3, 5, 7
	}
	rightCol := func(h *HeaderDef) []Post {
		return []Post{h.Posts[1], h.Posts[3], h.Posts[5], h.Posts[7]} // Pins 2, 4, 6, 8
	}

	regTerm(&Terminal{
		ID:        "L(tie1)",
		ShortName: "TIE1 L",
		PinTag:    "L4",
		LabelMM:   [2]float64{41.60, 46.20},
		HeaderRef: "J3",
		Kind:      KindTie,
		Posts:     leftCol(j3),
	}, "tie1", "a(tie1)", "l(j3)", "a(j3)")

	regTerm(&Terminal{
		ID:        "R(tie1)",
		ShortName: "TIE1 R",
		PinTag:    "R4",
		LabelMM:   [2]float64{44.40, 46.20},
		HeaderRef: "J3",
		Kind:      KindTie,
		Posts:     rightCol(j3),
	}, "tie2", "b(tie1)", "r(j3)", "b(j3)")

	regTerm(&Terminal{
		ID:        "L(tie2)",
		ShortName: "TIE2 L",
		PinTag:    "L4",
		LabelMM:   [2]float64{57.20, 46.20},
		HeaderRef: "J4",
		Kind:      KindTie,
		Posts:     leftCol(j4),
	}, "tie3", "a(tie2)", "l(j4)", "a(j4)")

	regTerm(&Terminal{
		ID:        "R(tie2)",
		ShortName: "TIE2 R",
		PinTag:    "R4",
		LabelMM:   [2]float64{60.00, 46.20},
		HeaderRef: "J4",
		Kind:      KindTie,
		Posts:     rightCol(j4),
	}, "tie4", "b(tie2)", "r(j4)", "b(j4)")

	regTerm(&Terminal{
		ID:        "A(scope-in)",
		ShortName: "SCOPE A",
		PinTag:    "A",
		LabelMM:   [2]float64{72.20, 48.60},
		Region:    "D",
		HeaderRef: "J7",
		Kind:      KindScope,
		Posts:     leftCol(j7),
	}, "a(scope)", "a(scope_in)", "a(d)", "d.a", "scope-in.a", "scope.a", "l(scope-in)", "l(scope)")

	regTerm(&Terminal{
		ID:        "B(scope-in)",
		ShortName: "SCOPE B",
		PinTag:    "B",
		LabelMM:   [2]float64{76.20, 48.60},
		Region:    "D",
		HeaderRef: "J7",
		Kind:      KindScope,
		Posts:     rightCol(j7),
	}, "b(scope)", "b(scope_in)", "b(d)", "d.b", "scope-in.b", "scope.b", "r(scope-in)", "r(scope)")

	regTerm(&Terminal{
		ID:        "L(audio-in)",
		ShortName: "AUDIO L",
		PinTag:    "L4",
		LabelMM:   [2]float64{88.35, 48.75},
		HeaderRef: "J5",
		Kind:      KindAudio,
		Posts:     leftCol(j5),
	}, "a(audio-in)", "a(audio)", "a(audio_in)", "l(audio)", "l(audio_in)", "audio-in.l", "audio-in.a", "audio.l", "audio.a", "audio_in")

	regTerm(&Terminal{
		ID:        "R(audio-in)",
		ShortName: "AUDIO R",
		PinTag:    "R4",
		LabelMM:   [2]float64{91.25, 48.75},
		HeaderRef: "J5",
		Kind:      KindAudio,
		Posts:     rightCol(j5),
	}, "b(audio-in)", "b(audio)", "b(audio_in)", "r(audio)", "r(audio_in)", "audio-in.r", "audio-in.b", "audio.r", "audio.b")

	// Display MCU D region metadata (badge placed cleanly at top OLED header zone)
	b.Regions["D"] = &RegionDef{
		Name:        "D",
		OriginXMM:   58.0,
		OriginYMM:   21.0,
		BadgeRectMM: RectMM{17.8, 0.8, 43.2, 6.2},
		LetterSpot:  RectMM{58.6, 22.4, 62.6, 27.0},
		HasRYG:      false,
	}

	// -----------------------------------------------------------------------
	// 2. Four Identical Voice Quadrants: X, Y, Z, T
	// -----------------------------------------------------------------------
	quads := []struct {
		name           string
		ox, oy         float64
		inRef, outRef  string
	}{
		{"X", 0.00, 50.80, "J101", "J102"},
		{"Y", 50.80, 50.80, "J201", "J202"},
		{"Z", 0.00, 88.90, "J301", "J302"},
		{"T", 50.80, 88.90, "J401", "J402"},
	}

	inSigs := [4]string{"K", "A", "B", "C"}
	outSigs := [4]string{"F", "L", "M", "G"}

	for _, q := range quads {
		jIn := addHeader(
			q.inRef,
			q.name+" INPUTS",
			q.ox+13.60,
			q.oy+27.80,
			RectMM{q.ox + 5.0, q.oy + 22.0, q.ox + 20.0, q.oy + 36.2},
		)
		jOut := addHeader(
			q.outRef,
			q.name+" OUTPUTS",
			q.ox+37.20,
			q.oy+27.80,
			RectMM{q.ox + 30.8, q.oy + 22.0, q.ox + 46.0, q.oy + 36.2},
		)

		for row, sig := range inSigs {
			id := fmt.Sprintf("%s(%s)", sig, q.name)
			rowY := q.oy + 27.80 + pin2x4OffsetsMM[row*2][1]
			regTerm(&Terminal{
				ID:        id,
				ShortName: sig,
				PinTag:    sig,
				LabelMM:   [2]float64{q.ox + 6.80, rowY},
				Region:    q.name,
				HeaderRef: q.inRef,
				Kind:      KindSignal,
				Posts:     []Post{jIn.Posts[row*2], jIn.Posts[row*2+1]},
			}, fmt.Sprintf("%s.%s", q.name, sig))
		}

		for row, sig := range outSigs {
			id := fmt.Sprintf("%s(%s)", sig, q.name)
			rowY := q.oy + 27.80 + pin2x4OffsetsMM[row*2][1]
			regTerm(&Terminal{
				ID:        id,
				ShortName: sig,
				PinTag:    sig,
				LabelMM:   [2]float64{q.ox + 44.00, rowY},
				Region:    q.name,
				HeaderRef: q.outRef,
				Kind:      KindSignal,
				Posts:     []Post{jOut.Posts[row*2], jOut.Posts[row*2+1]},
			}, fmt.Sprintf("%s.%s", q.name, sig))
		}

		b.Regions[q.name] = &RegionDef{
			Name:        q.name,
			OriginXMM:   q.ox,
			OriginYMM:   q.oy,
			BadgeRectMM: RectMM{q.ox + 3.2, q.oy + 14.8, q.ox + 47.6, q.oy + 20.8},
			LetterSpot:  RectMM{q.ox + 1.4, q.oy + 1.4, q.ox + 5.6, q.oy + 5.6},
			RYGSpot:     RectMM{q.ox + 16.6, q.oy + 3.2, q.ox + 29.4, q.oy + 9.6},
			HasRYG:      true,
			LEDsMM: [3][2]float64{
				{q.ox + 18.80, q.oy + 7.50}, // R (D?01, octal bit 4)
				{q.ox + 23.00, q.oy + 7.50}, // Y (D?02, octal bit 2)
				{q.ox + 27.20, q.oy + 7.50}, // G (D?03, octal bit 1)
			},
			OutLLEDMM: [2]float64{q.ox + 25.55, q.oy + 27.40},
			OutMLEDMM: [2]float64{q.ox + 25.55, q.oy + 33.60},
		}
	}

	return b
}

// LoadBasePCB decodes the embedded orthographic top-down KiCad PCB render into
// an *image.NRGBA buffer ready for compositing.
func LoadBasePCB() (*image.NRGBA, error) {
	src, err := png.Decode(bytes.NewReader(embeddedPCBTopPNG))
	if err != nil {
		return nil, fmt.Errorf("decode embedded pcb_top.png: %w", err)
	}
	b := src.Bounds()
	dst := image.NewNRGBA(image.Rect(0, 0, b.Dx(), b.Dy()))
	draw.Draw(dst, dst.Bounds(), src, b.Min, draw.Src)
	return dst, nil
}
