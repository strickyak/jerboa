package fritz

import (
	"bytes"
	_ "embed"
	"image"
	"image/color"
	"image/png"
	"sync"
)

//go:embed font_atlas.png
var embeddedFontAtlasPNG []byte

// FontSize selects between the two pre-baked anti-aliased DejaVu Sans Mono Bold sizes.
type FontSize int

const (
	FontLarge FontSize = iota // 20px bold (13 x 26 cell)
	FontSmall                 // 14px bold ( 9 x 18 cell)
)

const (
	lgCellW = 13
	lgCellH = 26
	smCellW = 9
	smCellH = 18
)

var (
	atlasOnce sync.Once
	atlasGray *image.Gray
)

func loadAtlas() *image.Gray {
	atlasOnce.Do(func() {
		img, err := png.Decode(bytes.NewReader(embeddedFontAtlasPNG))
		if err != nil {
			panic("decode embedded font_atlas.png: " + err.Error())
		}
		if g, ok := img.(*image.Gray); ok {
			atlasGray = g
			return
		}
		b := img.Bounds()
		g := image.NewGray(image.Rect(0, 0, b.Dx(), b.Dy()))
		for y := 0; y < b.Dy(); y++ {
			for x := 0; x < b.Dx(); x++ {
				g.Set(x, y, img.At(b.Min.X+x, b.Min.Y+y))
			}
		}
		atlasGray = g
	})
	return atlasGray
}

func glyphIndex(r rune) int {
	if r == '·' || r == '•' {
		return 95
	}
	if r >= 32 && r <= 126 {
		return int(r - 32)
	}
	return int('?' - 32)
}

// MeasureText returns the pixel width and cell height of text at sz.
func MeasureText(text string, sz FontSize) (int, int) {
	n := 0
	for range text {
		n++
	}
	if sz == FontLarge {
		return n * lgCellW, lgCellH
	}
	return n * smCellW, smCellH
}

// DrawText renders anti-aliased monospace bold text onto dst with top-left cell
// origin at (x, y).
func DrawText(dst *image.NRGBA, x, y int, text string, sz FontSize, col color.NRGBA) {
	g := loadAtlas()
	cellW, cellH, srcY0 := lgCellW, lgCellH, 0
	if sz == FontSmall {
		cellW, cellH, srcY0 = smCellW, smCellH, lgCellH
	}

	bounds := dst.Bounds()
	cx := x
	for _, r := range text {
		gi := glyphIndex(r)
		srcX0 := gi * cellW
		for dy := 0; dy < cellH; dy++ {
			py := y + dy
			if py < bounds.Min.Y || py >= bounds.Max.Y {
				continue
			}
			for dx := 0; dx < cellW; dx++ {
				px := cx + dx
				if px < bounds.Min.X || px >= bounds.Max.X {
					continue
				}
				cov := g.GrayAt(srcX0+dx, srcY0+dy).Y
				if cov == 0 {
					continue
				}
				alpha := uint8((uint32(col.A)*uint32(cov) + 127) / 255)
				blendPixel(dst, px, py, color.NRGBA{col.R, col.G, col.B, alpha})
			}
		}
		cx += cellW
	}
}
