package avrlink

import (
	"bytes"
	"os"
	"path/filepath"
	"testing"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/updi"
)

func TestVFO1HexIntegrity(t *testing.T) {
	root := filepath.Join("..", "..")
	objPath := filepath.Join(root, "mod-vfo1", "vfo1.o")
	hexPath := filepath.Join(root, "vfo1.hex")

	if _, err := os.Stat(objPath); err != nil {
		t.Skipf("skipping %s check: %v", objPath, err)
	}

	linkedBin, stats, err := LinkObject(objPath)
	if err != nil {
		t.Fatalf("LinkObject(%s) failed: %v", objPath, err)
	}
	if stats.VectorsBytes != 60 {
		t.Fatalf("VectorsBytes = %d, want 60 (30 ATtiny1616 rjmp vectors)", stats.VectorsBytes)
	}
	if stats.TotalFlash <= 6400 || stats.TotalFlash > ATtiny1616FlashSize {
		t.Fatalf("unexpected TotalFlash = %d", stats.TotalFlash)
	}

	baseOff, parsedHex, err := updi.LoadFirmwareFile(hexPath)
	if err != nil {
		t.Fatalf("LoadFirmwareFile(%s) failed: %v", hexPath, err)
	}
	if baseOff != 0 {
		t.Fatalf("vfo1.hex base offset = 0x%04X, want 0x0000", baseOff)
	}
	if !bytes.Equal(parsedHex, linkedBin) {
		t.Fatalf("vfo1.hex payload (%d B) does not match linked binary (%d B)", len(parsedHex), len(linkedBin))
	}
}
