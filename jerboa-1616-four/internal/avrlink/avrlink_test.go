package avrlink

import (
	"bytes"
	"os"
	"path/filepath"
	"testing"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/updi"
)

func TestFirmwareHexIntegrity(t *testing.T) {
	root := filepath.Join("..", "..")
	cases := []struct {
		objRel string
		hexRel string
	}{
		{"mod-vfo1/vfo1.o", "vfo1.hex"},
		{"mod-disp-smiley/smiley.o", "smiley.hex"},
		{"mod-disp-scope/scope.o", "scope.hex"},
		{"mod-mod2/mod2.o", "mod2.hex"},
	}

	for _, tc := range cases {
		objPath := filepath.Join(root, tc.objRel)
		hexPath := filepath.Join(root, tc.hexRel)
		if _, err := os.Stat(objPath); err != nil {
			t.Skipf("skipping %s check: %v", objPath, err)
		}

		linkedBin, stats, err := LinkObject(objPath)
		if err != nil {
			t.Fatalf("LinkObject(%s) failed: %v", objPath, err)
		}
		if stats.VectorsBytes != 60 {
			t.Fatalf("%s: VectorsBytes = %d, want 60", tc.hexRel, stats.VectorsBytes)
		}
		if stats.TotalFlash <= 60 || stats.TotalFlash > ATtiny1616FlashSize {
			t.Fatalf("%s: unexpected TotalFlash = %d", tc.hexRel, stats.TotalFlash)
		}

		baseOff, parsedHex, err := updi.LoadFirmwareFile(hexPath)
		if err != nil {
			t.Fatalf("LoadFirmwareFile(%s) failed: %v", hexPath, err)
		}
		if baseOff != 0 {
			t.Fatalf("%s: base offset = 0x%04X, want 0x0000", tc.hexRel, baseOff)
		}
		if !bytes.Equal(parsedHex, linkedBin) {
			t.Fatalf("%s: payload (%d B) != linked binary (%d B)", tc.hexRel, len(parsedHex), len(linkedBin))
		}
	}
}
