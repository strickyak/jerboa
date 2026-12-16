package fritz

import (
	"fmt"
	"image"
	"image/color"
	"math"
)

// RenderOptions configures visual appearance of the generated Fritzing PNG.
type RenderOptions struct {
	DimFactor float64 // Background PCB brightness factor in [0.15, 1.0]; 0 defaults to 0.42
}

// RenderPatch parses, routes, and renders a complete Fritzing patch diagram PNG image.
func RenderPatch(specText string, opts RenderOptions) (*image.NRGBA, *RoutedPatch, error) {
	board := DefaultBoard()
	spec, err := ParsePatch(specText, board)
	if err != nil {
		return nil, nil, err
	}
	routed, err := RoutePatch(spec, board)
	if err != nil {
		return nil, nil, err
	}
	img, err := RenderRoutedPatch(routed, opts)
	if err != nil {
		return nil, nil, err
	}
	return img, routed, nil
}

// RenderRoutedPatch composites the dimmed PCB, header spotlights, glowing R/Y/G
// LEDs, firmware badges, DuPont connector boots, and anti-aliased Bezier wires.
func RenderRoutedPatch(rp *RoutedPatch, opts RenderOptions) (*image.NRGBA, error) {
	dim := opts.DimFactor
	if dim <= 0 {
		dim = 0.42
	}
	if dim < 0.12 {
		dim = 0.12
	}
	if dim > 1.0 {
		dim = 1.0
	}

	pcbImg, err := LoadBasePCB()
	if err != nil {
		return nil, err
	}
	pcbW := pcbImg.Bounds().Dx()
	pcbH := pcbImg.Bounds().Dy()

	titleBarH := 0
	if rp.Spec.Title != "" {
		titleBarH = 56
	}
	padOuter := 16
	outW := pcbW + 2*padOuter
	outH := pcbH + 2*padOuter + titleBarH
	offX := padOuter
	offY := padOuter + titleBarH

	canvas := image.NewNRGBA(image.Rect(0, 0, outW, outH))
	// Fill dark workbench background (#0d1117).
	fillRect(canvas, canvas.Bounds(), color.NRGBA{13, 17, 23, 255})

	// Optional title bar at top.
	if titleBarH > 0 {
		drawTitleBanner(canvas, outW, titleBarH, rp.Spec.Title)
	}

	// Build spotlight list in PCB pixel space.
	type spotWindow struct {
		x0, y0, x1, y1 float64
		feather        float64
		cornerR        float64
		peakBright     float64
		activeRim      bool
	}
	var spots []spotWindow
	addSpot := func(rm RectMM, featherMM, cornerMM, peak float64, rim bool) {
		x0, y0 := MMToPx(rm.X0, rm.Y0)
		x1, y1 := MMToPx(rm.X1, rm.Y1)
		spots = append(spots, spotWindow{
			x0:         x0,
			y0:         y0,
			x1:         x1,
			y1:         y1,
			feather:    featherMM * ScaleXPxPerMM,
			cornerR:    cornerMM * ScaleXPxPerMM,
			peakBright: peak,
			activeRim:  rim,
		})
	}

	// All 14 patching headers are highlighted above the dimmed PCB; headers with
	// active wires pop at full brightness + contrast!
	for i := range rp.Board.Headers {
		h := &rp.Board.Headers[i]
		active := rp.ActiveHeaders[h.Ref]
		peak := 0.78
		if active {
			peak = 1.05
		}
		addSpot(h.SpotlightMM, 1.5, 1.4, peak, active)
	}

	// Highlight region letters ('X', 'Y', 'Z', 'T', 'D') and R/Y/G LED blocks for active regions.
	activeRegion := make(map[string]bool)
	for r := range rp.Spec.Modules {
		activeRegion[r] = true
	}
	for termID := range rp.ActiveTerms {
		if t := rp.Board.Terminals[termID]; t != nil && t.Region != "" {
			activeRegion[t.Region] = true
		}
	}
	for rName, reg := range rp.Board.Regions {
		if !activeRegion[rName] {
			continue
		}
		addSpot(reg.LetterSpot, 1.2, 1.0, 1.0, false)
		if reg.HasRYG {
			if rm, ok := rp.Spec.Modules[rName]; ok && rm.OctalLEDs != 0 {
				addSpot(reg.RYGSpot, 1.3, 1.2, 0.92, false)
			}
		}
	}

	// Composite dimmed + spotlighted PCB onto canvas at (offX, offY).
	for py := 0; py < pcbH; py++ {
		fpy := float64(py)
		for px := 0; px < pcbW; px++ {
			src := pcbImg.NRGBAAt(px, py)
			if src.A == 0 {
				continue
			}
			fpx := float64(px)

			bright := dim
			for i := range spots {
				sp := &spots[i]
				if fpx < sp.x0-sp.feather || fpx > sp.x1+sp.feather ||
					fpy < sp.y0-sp.feather || fpy > sp.y1+sp.feather {
					continue
				}
				d := roundedRectSDF(fpx, fpy, sp.x0, sp.y0, sp.x1, sp.y1, sp.cornerR)
				if d >= sp.feather {
					continue
				}
				var w float64
				if d <= 0 {
					w = 1.0
				} else {
					t := 1.0 - d/sp.feather
					w = t * t * (3.0 - 2.0*t) // smoothstep
				}
				cand := dim + w*(sp.peakBright-dim)
				if cand > bright {
					bright = cand
				}
			}

			// Apply brightness with a subtle cool dark slate floor in dimmed zones.
			coolFloor := (1.0 - math.Min(1.0, bright)) * 12.0
			r := clampByte(float64(src.R)*bright + coolFloor*0.7)
			g := clampByte(float64(src.G)*bright + coolFloor*0.9)
			b := clampByte(float64(src.B)*bright + coolFloor*1.3)
			blendPixel(canvas, offX+px, offY+py, color.NRGBA{r, g, b, src.A})
		}
	}

	// Draw subtle glowing rim borders around actively patched headers.
	for i := range spots {
		sp := &spots[i]
		if !sp.activeRim {
			continue
		}
		strokeRoundedRect(
			canvas,
			float64(offX)+sp.x0, float64(offY)+sp.y0,
			float64(offX)+sp.x1, float64(offY)+sp.y1,
			sp.cornerR, 1.5,
			color.NRGBA{76, 201, 240, 145},
		)
	}

	// Draw glowing R/Y/G status LEDs & L/M white output LEDs on active quadrants.
	for rName, reg := range rp.Board.Regions {
		if reg.HasRYG {
			if rm, ok := rp.Spec.Modules[rName]; ok && rm.OctalLEDs != 0 {
				if (rm.OctalLEDs & 4) != 0 { // Red (bit 2)
					lx, ly := MMToPx(reg.LEDsMM[0][0], reg.LEDsMM[0][1])
					drawLEDHalo(canvas, float64(offX)+lx, float64(offY)+ly, color.NRGBA{255, 48, 38, 255}, 21.0)
				}
				if (rm.OctalLEDs & 2) != 0 { // Yellow (bit 1)
					lx, ly := MMToPx(reg.LEDsMM[1][0], reg.LEDsMM[1][1])
					drawLEDHalo(canvas, float64(offX)+lx, float64(offY)+ly, color.NRGBA{255, 208, 12, 255}, 21.0)
				}
				if (rm.OctalLEDs & 1) != 0 { // Green (bit 0)
					lx, ly := MMToPx(reg.LEDsMM[2][0], reg.LEDsMM[2][1])
					drawLEDHalo(canvas, float64(offX)+lx, float64(offY)+ly, color.NRGBA{42, 232, 85, 255}, 21.0)
				}
			}
			if _, ok := rp.ActiveTerms["L("+rName+")"]; ok {
				lx, ly := MMToPx(reg.OutLLEDMM[0], reg.OutLLEDMM[1])
				drawLEDHalo(canvas, float64(offX)+lx, float64(offY)+ly, color.NRGBA{225, 240, 255, 255}, 15.0)
			}
			if _, ok := rp.ActiveTerms["M("+rName+")"]; ok {
				lx, ly := MMToPx(reg.OutMLEDMM[0], reg.OutMLEDMM[1])
				drawLEDHalo(canvas, float64(offX)+lx, float64(offY)+ly, color.NRGBA{225, 240, 255, 255}, 15.0)
			}
		}
	}

	// Draw firmware badges in assigned regions (X, Y, Z, T, D).
	for _, rName := range []string{"D", "X", "Y", "Z", "T"} {
		rm, ok := rp.Spec.Modules[rName]
		if !ok {
			continue
		}
		reg := rp.Board.Regions[rName]
		drawRegionBadge(canvas, offX, offY, reg, rm)
	}

	// Pass 1 of Fritzing wiring: Soft drop shadows for all wires (so wires float above PCB & badges).
	type flatWire struct {
		seg WireSegment
		pts [][2]float64
	}
	flatWires := make([]flatWire, len(rp.Wires))
	for i, w := range rp.Wires {
		pts := sampleCubicBezier(
			[2]float64{float64(offX) + w.P0[0], float64(offY) + w.P0[1]},
			[2]float64{float64(offX) + w.C1[0], float64(offY) + w.C1[1]},
			[2]float64{float64(offX) + w.C2[0], float64(offY) + w.C2[1]},
			[2]float64{float64(offX) + w.P3[0], float64(offY) + w.P3[1]},
			88,
		)
		flatWires[i] = flatWire{seg: w, pts: pts}
		drawPolylineSoftShadow(canvas, pts, 3.8, 5.2, 6.8, 118)
	}

	// Pass 2 of Fritzing wiring: 0.1" black DuPont 1-pin female connector housings at every plugged post.
	drawnPosts := make(map[int]bool)
	for _, w := range rp.Wires {
		if !drawnPosts[w.FromPost.GlobalIdx] {
			drawnPosts[w.FromPost.GlobalIdx] = true
			drawDuPontPlug(canvas, float64(offX)+w.FromPost.XPx, float64(offY)+w.FromPost.YPx, w.Color)
		}
		if !drawnPosts[w.ToPost.GlobalIdx] {
			drawnPosts[w.ToPost.GlobalIdx] = true
			drawDuPontPlug(canvas, float64(offX)+w.ToPost.XPx, float64(offY)+w.ToPost.YPx, w.Color)
		}
	}

	// Pass 3 of Fritzing wiring: Anti-aliased glossy PVC wire tubes + strain-relief end caps.
	for _, fw := range flatWires {
		drawFritzingWire(canvas, fw.pts, fw.seg.Color)
	}

	// Pass 4: Crisp color-coded pin-tag callout pills over every actively patched terminal
	// so crossing jumper wires never obscure which pin row (K, A, B, C, F, L, M, G, +5V, 0V) is used!
	for termID, wireCol := range rp.ActiveTerms {
		t := rp.Board.Terminals[termID]
		if t == nil || t.PinTag == "" {
			continue
		}
		lx, ly := MMToPx(t.LabelMM[0], t.LabelMM[1])
		drawPinTagPill(canvas, float64(offX)+lx, float64(offY)+ly, t.PinTag, wireCol)
	}

	return canvas, nil
}

func drawPinTagPill(canvas *image.NRGBA, cx, cy float64, tag string, wireCol color.NRGBA) {
	tw, th := MeasureText(tag, FontSmall)
	halfW := float64(tw)*0.5 + 5.5
	if halfW < 10.5 {
		halfW = 10.5
	}
	halfH := 10.0

	fillRoundedRect(canvas, cx-halfW+1, cy-halfH+1.5, cx+halfW+1, cy+halfH+1.5, 5.5, color.NRGBA{0, 0, 0, 150})
	fillRoundedRect(canvas, cx-halfW, cy-halfH, cx+halfW, cy+halfH, 5.5, color.NRGBA{14, 20, 30, 238})
	strokeRoundedRect(canvas, cx-halfW, cy-halfH, cx+halfW, cy+halfH, 5.5, 1.5, wireCol)

	tx := int(math.Round(cx)) - tw/2
	ty := int(math.Round(cy)) - th/2 - 1
	DrawText(canvas, tx, ty, tag, FontSmall, lightenColor(wireCol, 0.55))
}

func drawTitleBanner(canvas *image.NRGBA, outW, bannerH int, title string) {
	fillRoundedRect(canvas, 16, 10, float64(outW-16), float64(bannerH+2), 10, color.NRGBA{22, 30, 44, 245})
	strokeRoundedRect(canvas, 16, 10, float64(outW-16), float64(bannerH+2), 10, 1.5, color.NRGBA{76, 201, 240, 140})

	tw, th := MeasureText(title, FontLarge)
	tx := (outW - tw) / 2
	if tx < 28 {
		tx = 28
	}
	ty := 10 + (bannerH-8-th)/2 + 4
	DrawText(canvas, tx, ty, title, FontLarge, color.NRGBA{236, 244, 252, 255})
}

func drawRegionBadge(canvas *image.NRGBA, offX, offY int, reg *RegionDef, rm RegionModule) {
	bx0, by0 := MMToPx(reg.BadgeRectMM.X0, reg.BadgeRectMM.Y0)
	bx1, by1 := MMToPx(reg.BadgeRectMM.X1, reg.BadgeRectMM.Y1)
	x0 := float64(offX) + bx0
	y0 := float64(offY) + by0
	x1 := float64(offX) + bx1
	y1 := float64(offY) + by1

	accent := color.NRGBA{76, 201, 240, 215}
	if reg.Name == "D" {
		accent = color.NRGBA{199, 125, 255, 215}
	}

	// Subtle drop shadow + dark translucent pill background
	fillRoundedRect(canvas, x0+2, y0+3, x1+2, y1+3, 10, color.NRGBA{0, 0, 0, 120})
	fillRoundedRect(canvas, x0, y0, x1, y1, 10, color.NRGBA{15, 22, 33, 228})
	strokeRoundedRect(canvas, x0, y0, x1, y1, 10, 1.8, accent)

	prefix := reg.Name + ": "
	label := rm.DisplayBadge()
	full := prefix + label

	dotsSpace := 0
	if reg.HasRYG && rm.OctalLEDs != 0 {
		dotsSpace = 54
	}
	availTextW := int(x1-x0) - 24 - dotsSpace

	sz := FontLarge
	tw, th := MeasureText(full, sz)
	if tw > availTextW {
		sz = FontSmall
		tw, th = MeasureText(full, sz)
		if tw > availTextW {
			// Truncate gracefully if an extremely long custom string was passed
			cellW := smCellW
			maxChars := availTextW / cellW
			if maxChars > len(prefix)+3 {
				runes := []rune(label)
				keep := maxChars - len(prefix) - 2
				if keep > 0 && keep < len(runes) {
					label = string(runes[:keep]) + ".."
				}
			}
			_, th = MeasureText(prefix+label, sz)
		}
	}

	pw, _ := MeasureText(prefix, sz)
	tx := int(math.Round(x0)) + 12
	ty := int(math.Round(0.5*(y0+y1))) - th/2

	DrawText(canvas, tx, ty, prefix, sz, accent)
	DrawText(canvas, tx+pw, ty, label, sz, color.NRGBA{240, 246, 252, 255})

	// Mini octal R/Y/G indicator dots on the right side of the badge
	if dotsSpace > 0 {
		cy := 0.5 * (y0 + y1)
		rightX := x1 - 16.0
		dotCols := [3]struct {
			bit uint8
			on  color.NRGBA
			off color.NRGBA
		}{
			{4, color.NRGBA{255, 68, 58, 255}, color.NRGBA{68, 36, 36, 180}},
			{2, color.NRGBA{255, 214, 18, 255}, color.NRGBA{68, 60, 28, 180}},
			{1, color.NRGBA{48, 228, 88, 255}, color.NRGBA{30, 64, 38, 180}},
		}
		for i := 0; i < 3; i++ {
			dx := rightX - float64(2-i)*15.0
			if (rm.OctalLEDs & dotCols[i].bit) != 0 {
				fillCircleAA(canvas, dx, cy, 5.2, dotCols[i].on)
			} else {
				fillCircleAA(canvas, dx, cy, 4.2, dotCols[i].off)
			}
		}
	}
}

func drawLEDHalo(canvas *image.NRGBA, cx, cy float64, col color.NRGBA, radius float64) {
	minX := int(math.Floor(cx - radius))
	maxX := int(math.Ceil(cx + radius))
	minY := int(math.Floor(cy - radius))
	maxY := int(math.Ceil(cy + radius))
	b := canvas.Bounds()

	for py := minY; py <= maxY; py++ {
		if py < b.Min.Y || py >= b.Max.Y {
			continue
		}
		for px := minX; px <= maxX; px++ {
			if px < b.Min.X || px >= b.Max.X {
				continue
			}
			d := math.Hypot(float64(px)+0.5-cx, float64(py)+0.5-cy)
			if d >= radius {
				continue
			}
			t := 1.0 - d/radius
			// Outer soft colored glow + hot white-tinted LED die center
			glow := math.Pow(t, 2.1)
			core := math.Pow(math.Max(0, 1.0-d/(radius*0.32)), 1.6)
			r := clampByte(float64(col.R) + core*(255.0-float64(col.R)))
			g := clampByte(float64(col.G) + core*(255.0-float64(col.G)))
			bl := clampByte(float64(col.B) + core*(255.0-float64(col.B)))
			a := clampByte(235.0*glow + 20.0*core)
			blendPixel(canvas, px, py, color.NRGBA{r, g, bl, a})
		}
	}
}

// drawDuPontPlug renders a top-down 0.1" (2.24 mm -> 25.5 px) black female
// DuPont 1-pin jumper housing centered on a male post.
func drawDuPontPlug(canvas *image.NRGBA, cx, cy float64, wireCol color.NRGBA) {
	half := 12.4 // ~2.18 mm -> leaves a crisp 3.9 px gap between adjacent 2.54 mm posts
	// Subtle contact shadow
	fillRoundedRect(canvas, cx-half+1.5, cy-half+2.0, cx+half+1.5, cy+half+2.0, 3.2, color.NRGBA{0, 0, 0, 150})
	// Matte charcoal DuPont plastic body
	fillRoundedRect(canvas, cx-half, cy-half, cx+half, cy+half, 3.2, color.NRGBA{24, 28, 35, 255})
	// Crisp beveled plastic edge
	strokeRoundedRect(canvas, cx-half, cy-half, cx+half, cy+half, 3.2, 1.4, color.NRGBA{86, 98, 114, 235})
	// Inner metallic crimp ring
	fillCircleAA(canvas, cx, cy, 6.2, color.NRGBA{52, 60, 72, 255})
	fillCircleAA(canvas, cx, cy, 4.4, darkenColor(wireCol, 0.75))
}

func drawFritzingWire(canvas *image.NRGBA, pts [][2]float64, col color.NRGBA) {
	if len(pts) < 2 {
		return
	}
	jacketRim := darkenColor(col, 0.34)
	specCol := lightenColor(col, 0.72)

	// Compute bounding box of polyline
	minX, minY := pts[0][0], pts[0][1]
	maxX, maxY := minX, minY
	for _, p := range pts[1:] {
		if p[0] < minX {
			minX = p[0]
		}
		if p[0] > maxX {
			maxX = p[0]
		}
		if p[1] < minY {
			minY = p[1]
		}
		if p[1] > maxY {
			maxY = p[1]
		}
	}

	const outerR = 5.2
	const bodyR = 3.9
	const specR = 1.35

	pad := int(math.Ceil(outerR + 3))
	b := canvas.Bounds()
	x0 := maxInt(b.Min.X, int(math.Floor(minX))-pad)
	x1 := minInt(b.Max.X-1, int(math.Ceil(maxX))+pad)
	y0 := maxInt(b.Min.Y, int(math.Floor(minY))-pad)
	y1 := minInt(b.Max.Y-1, int(math.Ceil(maxY))+pad)

	// Offset shifted polyline for glossy top-left specular highlight
	specPts := make([][2]float64, len(pts))
	for i, p := range pts {
		specPts[i] = [2]float64{p[0] - 1.05, p[1] - 1.15}
	}

	for py := y0; py <= y1; py++ {
		fpy := float64(py) + 0.5
		for px := x0; px <= x1; px++ {
			fpx := float64(px) + 0.5
			d := minDistToPolyline(fpx, fpy, pts)
			if d >= outerR+0.75 {
				continue
			}

			// 1. Dark outer jacket outline
			outerCov := smoothCov(d, outerR)
			if outerCov > 0 {
				blendPixel(canvas, px, py, color.NRGBA{
					R: jacketRim.R,
					G: jacketRim.G,
					B: jacketRim.B,
					A: clampByte(255.0 * outerCov),
				})
			}

			// 2. Vibrant wire core
			bodyCov := smoothCov(d, bodyR)
			if bodyCov > 0 {
				blendPixel(canvas, px, py, color.NRGBA{
					R: col.R,
					G: col.G,
					B: col.B,
					A: clampByte(255.0 * bodyCov),
				})
			}

			// 3. Glossy Fritzing top-left specular highlight stripe (clipped inside body)
			if bodyCov > 0.35 {
				ds := minDistToPolyline(fpx, fpy, specPts)
				specCov := smoothCov(ds, specR) * bodyCov
				if specCov > 0 {
					blendPixel(canvas, px, py, color.NRGBA{
						R: specCol.R,
						G: specCol.G,
						B: specCol.B,
						A: clampByte(195.0 * specCov),
					})
				}
			}
		}
	}

	// Crisp strain-relief end caps where the wire enters both DuPont boots:
	pStart := pts[0]
	pEnd := pts[len(pts)-1]
	for _, ep := range [][2]float64{pStart, pEnd} {
		fillCircleAA(canvas, ep[0], ep[1], 5.6, jacketRim)
		fillCircleAA(canvas, ep[0], ep[1], 4.2, col)
		fillCircleAA(canvas, ep[0]-1.0, ep[1]-1.0, 1.5, specCol)
	}
}

func drawPolylineSoftShadow(canvas *image.NRGBA, pts [][2]float64, dx, dy, radius float64, maxAlpha uint8) {
	if len(pts) < 2 {
		return
	}
	sPts := make([][2]float64, len(pts))
	minX, minY := math.MaxFloat64, math.MaxFloat64
	maxX, maxY := -math.MaxFloat64, -math.MaxFloat64
	for i, p := range pts {
		sx, sy := p[0]+dx, p[1]+dy
		sPts[i] = [2]float64{sx, sy}
		if sx < minX {
			minX = sx
		}
		if sx > maxX {
			maxX = sx
		}
		if sy < minY {
			minY = sy
		}
		if sy > maxY {
			maxY = sy
		}
	}

	pad := int(math.Ceil(radius + 2))
	b := canvas.Bounds()
	x0 := maxInt(b.Min.X, int(math.Floor(minX))-pad)
	x1 := minInt(b.Max.X-1, int(math.Ceil(maxX))+pad)
	y0 := maxInt(b.Min.Y, int(math.Floor(minY))-pad)
	y1 := minInt(b.Max.Y-1, int(math.Ceil(maxY))+pad)

	for py := y0; py <= y1; py++ {
		fpy := float64(py) + 0.5
		for px := x0; px <= x1; px++ {
			fpx := float64(px) + 0.5
			d := minDistToPolyline(fpx, fpy, sPts)
			if d >= radius {
				continue
			}
			t := 1.0 - d/radius
			w := t * t
			a := clampByte(float64(maxAlpha) * w)
			if a > 0 {
				blendPixel(canvas, px, py, color.NRGBA{0, 0, 0, a})
			}
		}
	}
}

func sampleCubicBezier(p0, c1, c2, p3 [2]float64, steps int) [][2]float64 {
	if steps < 8 {
		steps = 8
	}
	out := make([][2]float64, steps+1)
	for i := 0; i <= steps; i++ {
		t := float64(i) / float64(steps)
		u := 1.0 - t
		b0 := u * u * u
		b1 := 3.0 * u * u * t
		b2 := 3.0 * u * t * t
		b3 := t * t * t
		out[i] = [2]float64{
			b0*p0[0] + b1*c1[0] + b2*c2[0] + b3*p3[0],
			b0*p0[1] + b1*c1[1] + b2*c2[1] + b3*p3[1],
		}
	}
	return out
}

func minDistToPolyline(px, py float64, pts [][2]float64) float64 {
	bestSq := math.MaxFloat64
	for i := 0; i < len(pts)-1; i++ {
		ax, ay := pts[i][0], pts[i][1]
		bx, by := pts[i+1][0], pts[i+1][1]
		vx, vy := bx-ax, by-ay
		wx, wy := px-ax, py-ay
		lenSq := vx*vx + vy*vy
		var t float64
		if lenSq > 1e-9 {
			t = (wx*vx + wy*vy) / lenSq
			if t < 0 {
				t = 0
			} else if t > 1 {
				t = 1
			}
		}
		dx := px - (ax + t*vx)
		dy := py - (ay + t*vy)
		dSq := dx*dx + dy*dy
		if dSq < bestSq {
			bestSq = dSq
		}
	}
	return math.Sqrt(bestSq)
}

func smoothCov(dist, radius float64) float64 {
	// 1.1 px anti-aliased edge transition around radius
	edge := radius - dist + 0.55
	if edge <= 0 {
		return 0
	}
	if edge >= 1.1 {
		return 1.0
	}
	t := edge / 1.1
	return t * t * (3.0 - 2.0*t)
}

func roundedRectSDF(px, py, x0, y0, x1, y1, r float64) float64 {
	cx := 0.5 * (x0 + x1)
	cy := 0.5 * (y0 + y1)
	hx := 0.5*(x1-x0) - r
	hy := 0.5*(y1-y0) - r
	if hx < 0 {
		hx = 0
	}
	if hy < 0 {
		hy = 0
	}
	dx := math.Abs(px-cx) - hx
	dy := math.Abs(py-cy) - hy
	outX := math.Max(dx, 0)
	outY := math.Max(dy, 0)
	outside := math.Hypot(outX, outY)
	inside := math.Min(math.Max(dx, dy), 0)
	return outside + inside - r
}

func fillRoundedRect(canvas *image.NRGBA, x0, y0, x1, y1, r float64, col color.NRGBA) {
	b := canvas.Bounds()
	ix0 := maxInt(b.Min.X, int(math.Floor(x0))-1)
	ix1 := minInt(b.Max.X-1, int(math.Ceil(x1))+1)
	iy0 := maxInt(b.Min.Y, int(math.Floor(y0))-1)
	iy1 := minInt(b.Max.Y-1, int(math.Ceil(y1))+1)
	for py := iy0; py <= iy1; py++ {
		fpy := float64(py) + 0.5
		for px := ix0; px <= ix1; px++ {
			fpx := float64(px) + 0.5
			d := roundedRectSDF(fpx, fpy, x0, y0, x1, y1, r)
			cov := smoothCov(d, 0)
			if cov <= 0 {
				continue
			}
			blendPixel(canvas, px, py, color.NRGBA{
				R: col.R,
				G: col.G,
				B: col.B,
				A: clampByte(float64(col.A) * cov),
			})
		}
	}
}

func strokeRoundedRect(canvas *image.NRGBA, x0, y0, x1, y1, r, width float64, col color.NRGBA) {
	halfW := 0.5 * width
	b := canvas.Bounds()
	ix0 := maxInt(b.Min.X, int(math.Floor(x0-halfW))-2)
	ix1 := minInt(b.Max.X-1, int(math.Ceil(x1+halfW))+2)
	iy0 := maxInt(b.Min.Y, int(math.Floor(y0-halfW))-2)
	iy1 := minInt(b.Max.Y-1, int(math.Ceil(y1+halfW))+2)
	for py := iy0; py <= iy1; py++ {
		fpy := float64(py) + 0.5
		for px := ix0; px <= ix1; px++ {
			fpx := float64(px) + 0.5
			d := math.Abs(roundedRectSDF(fpx, fpy, x0, y0, x1, y1, r))
			cov := smoothCov(d, halfW)
			if cov <= 0 {
				continue
			}
			blendPixel(canvas, px, py, color.NRGBA{
				R: col.R,
				G: col.G,
				B: col.B,
				A: clampByte(float64(col.A) * cov),
			})
		}
	}
}

func fillCircleAA(canvas *image.NRGBA, cx, cy, r float64, col color.NRGBA) {
	b := canvas.Bounds()
	ix0 := maxInt(b.Min.X, int(math.Floor(cx-r))-2)
	ix1 := minInt(b.Max.X-1, int(math.Ceil(cx+r))+2)
	iy0 := maxInt(b.Min.Y, int(math.Floor(cy-r))-2)
	iy1 := minInt(b.Max.Y-1, int(math.Ceil(cy+r))+2)
	for py := iy0; py <= iy1; py++ {
		fpy := float64(py) + 0.5
		for px := ix0; px <= ix1; px++ {
			fpx := float64(px) + 0.5
			d := math.Hypot(fpx-cx, fpy-cy)
			cov := smoothCov(d, r)
			if cov <= 0 {
				continue
			}
			blendPixel(canvas, px, py, color.NRGBA{
				R: col.R,
				G: col.G,
				B: col.B,
				A: clampByte(float64(col.A) * cov),
			})
		}
	}
}

func fillRect(dst *image.NRGBA, r image.Rectangle, col color.NRGBA) {
	r = r.Intersect(dst.Bounds())
	for y := r.Min.Y; y < r.Max.Y; y++ {
		off := dst.PixOffset(r.Min.X, y)
		for x := r.Min.X; x < r.Max.X; x++ {
			dst.Pix[off+0] = col.R
			dst.Pix[off+1] = col.G
			dst.Pix[off+2] = col.B
			dst.Pix[off+3] = col.A
			off += 4
		}
	}
}

func blendPixel(dst *image.NRGBA, x, y int, src color.NRGBA) {
	if src.A == 0 {
		return
	}
	off := dst.PixOffset(x, y)
	if src.A == 255 {
		dst.Pix[off+0] = src.R
		dst.Pix[off+1] = src.G
		dst.Pix[off+2] = src.B
		dst.Pix[off+3] = 255
		return
	}
	dr := uint32(dst.Pix[off+0])
	dg := uint32(dst.Pix[off+1])
	db := uint32(dst.Pix[off+2])
	da := uint32(dst.Pix[off+3])

	sa := uint32(src.A)
	inv := 255 - sa

	outA := sa + (da*inv+127)/255
	if outA == 0 {
		return
	}
	outR := (uint32(src.R)*sa + ((dr*da+127)/255)*inv + outA/2) / outA
	outG := (uint32(src.G)*sa + ((dg*da+127)/255)*inv + outA/2) / outA
	outB := (uint32(src.B)*sa + ((db*da+127)/255)*inv + outA/2) / outA
	if outR > 255 {
		outR = 255
	}
	if outG > 255 {
		outG = 255
	}
	if outB > 255 {
		outB = 255
	}
	dst.Pix[off+0] = uint8(outR)
	dst.Pix[off+1] = uint8(outG)
	dst.Pix[off+2] = uint8(outB)
	dst.Pix[off+3] = uint8(outA)
}

func darkenColor(c color.NRGBA, factor float64) color.NRGBA {
	return color.NRGBA{
		R: clampByte(float64(c.R) * factor),
		G: clampByte(float64(c.G) * factor),
		B: clampByte(float64(c.B) * factor),
		A: c.A,
	}
}

func lightenColor(c color.NRGBA, mixWhite float64) color.NRGBA {
	return color.NRGBA{
		R: clampByte(float64(c.R)*(1.0-mixWhite) + 255.0*mixWhite),
		G: clampByte(float64(c.G)*(1.0-mixWhite) + 255.0*mixWhite),
		B: clampByte(float64(c.B)*(1.0-mixWhite) + 255.0*mixWhite),
		A: c.A,
	}
}

func clampByte(v float64) uint8 {
	if v <= 0 {
		return 0
	}
	if v >= 255 {
		return 255
	}
	return uint8(math.Round(v))
}

func minInt(a, b int) int {
	if a < b {
		return a
	}
	return b
}

func maxInt(a, b int) int {
	if a > b {
		return a
	}
	return b
}

// SummaryString formats a concise human-readable summary of the routed wires.
func (rp *RoutedPatch) SummaryString() string {
	return fmt.Sprintf("%d nets (%d physical DuPont wires across %d headers)",
		len(rp.Spec.Nets), len(rp.Wires), len(rp.ActiveHeaders))
}
