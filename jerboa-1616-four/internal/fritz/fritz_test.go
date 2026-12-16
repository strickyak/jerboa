package fritz

import (
	"bytes"
	"image/png"
	"testing"
)

// TestAll112PhysicalHeaderPinsAlignToGoldTips verifies that every single one of
// the 112 physical male header posts (14 x 2x4 headers) maps directly onto a
// bright gold pin-tip pixel in embedded pcb_top.png.
func TestAll112PhysicalHeaderPinsAlignToGoldTips(t *testing.T) {
	board := DefaultBoard()
	pcb, err := LoadBasePCB()
	if err != nil {
		t.Fatalf("LoadBasePCB: %v", err)
	}

	if len(board.Headers) != 14 {
		t.Fatalf("expected 14 2x4 headers, got %d", len(board.Headers))
	}

	total := 0
	for _, h := range board.Headers {
		for _, p := range h.Posts {
			total++
			ix := int(p.XPx + 0.5)
			iy := int(p.YPx + 0.5)
			c := pcb.NRGBAAt(ix, iy)
			if c.R < 225 || c.G < 205 || c.A != 255 {
				t.Errorf("%s pin %d at (%.2f, %.2f mm) -> (%d, %d px) missed gold tip: NRGBA=%+v",
					h.Ref, p.PinNum, p.XMM, p.YMM, ix, iy, c)
			}
		}
	}
	if total != 112 {
		t.Fatalf("expected 112 posts checked, got %d", total)
	}
}

func TestUserPromptSpecAndMultiPinRouting(t *testing.T) {
	promptSpec := `{ X="COMBO LFO:T+T*+S"; Y="COMBO SIN+E*+VCA"; F(X)=A(Y); L(X)=B(Y); F(Y)=A(scope-in)=A(audio-in) }`

	img, routed, err := RenderPatch(promptSpec, RenderOptions{})
	if err != nil {
		t.Fatalf("RenderPatch failed: %v", err)
	}

	// Verify Third-Generation octal LED resolution for X (ryg = 7) and Y (y = 2).
	modX, ok := routed.Spec.Modules["X"]
	if !ok || modX.ModuleName != "COMBO" || modX.ModeLabel != "LFO:T+T*+S" || modX.OctalLEDs != 7 {
		t.Fatalf("X module resolved to %+v, want COMBO LFO:T+T*+S octal=7 (ryg)", modX)
	}
	modY, ok := routed.Spec.Modules["Y"]
	if !ok || modY.ModuleName != "COMBO" || modY.ModeLabel != "SIN+E*+VCA" || modY.OctalLEDs != 2 {
		t.Fatalf("Y module resolved to %+v, want COMBO SIN+E*+VCA octal=2 (y)", modY)
	}

	// 3 nets:
	//   Net 0: F(X)=A(Y) -> 1 wire
	//   Net 1: L(X)=B(Y) -> 1 wire
	//   Net 2: F(Y)=A(scope-in)=A(audio-in) -> 2 wires (3-node spanning tree)
	// Total = 4 physical DuPont wires, 8 distinct physical male posts!
	if len(routed.Spec.Nets) != 3 {
		t.Fatalf("expected 3 nets, got %d", len(routed.Spec.Nets))
	}
	if len(routed.Wires) != 4 {
		t.Fatalf("expected 4 physical DuPont wires, got %d", len(routed.Wires))
	}

	seenPosts := make(map[int]bool)
	for _, w := range routed.Wires {
		if seenPosts[w.FromPost.GlobalIdx] {
			t.Fatalf("duplicate physical post %s.%d", w.FromPost.HeaderRef, w.FromPost.PinNum)
		}
		seenPosts[w.FromPost.GlobalIdx] = true
		if seenPosts[w.ToPost.GlobalIdx] {
			t.Fatalf("duplicate physical post %s.%d", w.ToPost.HeaderRef, w.ToPost.PinNum)
		}
		seenPosts[w.ToPost.GlobalIdx] = true
	}

	// Verify PNG encoding succeeds and yields non-trivial image dimensions.
	var buf bytes.Buffer
	if err := png.Encode(&buf, img); err != nil {
		t.Fatalf("png.Encode: %v", err)
	}
	if buf.Len() < 50_000 {
		t.Fatalf("encoded PNG suspiciously small: %d bytes", buf.Len())
	}
}

func TestSemanticColorsAndAutoTieFallback(t *testing.T) {
	// Reserve one post of F(X) first, then connect F(X) to 3 single-post explicit sinks so
	// total available posts across {F(X)[rem=1], A(Y)[1], A(Z)[1], A(T)[1]} = 4 < 2*(4-1) = 6,
	// forcing automatic promotion of a free 4-pin TIE strip on J3!
	specText := `
		# Semantic +5V and 0V rails + auto-TIE fanout
		title = "Tie Strip Fanout Test"
		C(Y) = +5V
		B(Z) = 0V
		F(X)[1] = B(Y)[1] @magenta
		F(X) = A(Y)[1] = A(Z)[1] = A(T)[1]
	`
	img, routed, err := RenderPatch(specText, RenderOptions{})
	if err != nil {
		t.Fatalf("RenderPatch failed: %v", err)
	}

	if routed.Wires[0].Color != colorPower5V {
		t.Fatalf("+5V net color = %+v, want red %+v", routed.Wires[0].Color, colorPower5V)
	}
	if routed.Wires[1].Color != colorGround0V {
		t.Fatalf("0V net color = %+v, want blue %+v", routed.Wires[1].Color, colorGround0V)
	}
	if !routed.ActiveHeaders["J3"] {
		t.Fatalf("expected automatic TIE strip promotion on J3, active headers = %+v", routed.ActiveHeaders)
	}
	if img.Bounds().Dy() <= 1488 {
		t.Fatalf("expected title banner to expand height > 1488, got %d", img.Bounds().Dy())
	}
}
