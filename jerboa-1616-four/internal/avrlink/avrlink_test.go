package avrlink

import (
	"bytes"
	"debug/elf"
	"os"
	"path/filepath"
	"strings"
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
		{"mod-disp-fft/fft.o", "fft.hex"},
		{"mod-disp-dual/dual.o", "dual.hex"},
		{"mod-disp-quad/quad.o", "quad.hex"},
		{"mod-disp-quint/quint.o", "quint.hex"},
		{"mod-disp-display/display.o", "display.hex"},
		{"mod-mod2/mod2.o", "mod2.hex"},
		{"mod-mod3/mod3.o", "mod3.hex"},
		{"mod-robots-t/robots_t.o", "robots_t.hex"},
		{"mod-tritone-player/tritone_player.o", "tritone_player.hex"},
		{".build/single/idle.o", "single/idle.hex"},
		{".build/single/lfo_sine.o", "single/lfo_sine.hex"},
		{".build/single/lfo_tri.o", "single/lfo_tri.hex"},
		{".build/single/vfo_sine.o", "single/vfo_sine.hex"},
		{".build/single/vfo_tri.o", "single/vfo_tri.hex"},
		{".build/single/echo.o", "single/echo.hex"},
		{".build/single/random_noise.o", "single/random_noise.hex"},
		{".build/single/vcf.o", "single/vcf.hex"},
		{".build/single/vca_2q.o", "single/vca_2q.hex"},
		{".build/single/vca_4q.o", "single/vca_4q.hex"},
		{".build/single/envelope.o", "single/envelope.hex"},
		{".build/single/sample_hold.o", "single/sample_hold.hex"},
		{".build/single/slew.o", "single/slew.hex"},
		{".build/single/jesu.o", "single/jesu.hex"},
		{".build/single/quant_chromatic.o", "single/quant_chromatic.hex"},
		{".build/single/quant_major.o", "single/quant_major.hex"},
		{".build/single/quant_maj_penta.o", "single/quant_maj_penta.hex"},
		{".build/single/quant_min_penta.o", "single/quant_min_penta.hex"},
		{".build/single/quant_min_12356.o", "single/quant_min_12356.hex"},
		{".build/single/arp_major.o", "single/arp_major.hex"},
		{".build/single/arp_minor.o", "single/arp_minor.hex"},
		{".build/single/tritone_ch0.o", "single/tritone_ch0.hex"},
		{".build/single/tritone_ch1.o", "single/tritone_ch1.hex"},
		{".build/single/tritone_ch2.o", "single/tritone_ch2.hex"},
		{".build/single/robots_t.o", "single/robots_t.hex"},
		{".build/third/vco.o", "third/vco.hex"},
		{".build/third/vcf.o", "third/vcf.hex"},
		{".build/third/amp.o", "third/amp.hex"},
		{".build/third/misc.o", "third/misc.hex"},
		{".build/third/quantizer.o", "third/quantizer.hex"},
		{".build/third/arpeggio.o", "third/arpeggio.hex"},
		{".build/third/tune.o", "third/tune.hex"},
		{".build/third/harmonics.o", "third/harmonics.hex"},
		{".build/third/fm.o", "third/fm.hex"},
		{".build/third/triangle.o", "third/triangle.hex"},
		{".build/third/combo.o", "third/combo.hex"},
		{".build/third/poisson.o", "third/poisson.hex"},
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

		// Verify robots_t.hex's .rodata frame table contains zero 0xFE/0xFF packet sentinels.
		if tc.hexRel == "robots_t.hex" {
			roStart := stats.VectorsBytes + stats.TextBytes
			roEnd := roStart + stats.RodataBytes
			if stats.RodataBytes == 0 || stats.RodataBytes%9 != 0 {
				t.Fatalf("robots_t.hex: unexpected RodataBytes = %d (want non-zero multiple of 9)", stats.RodataBytes)
			}
			for i, b := range linkedBin[roStart:roEnd] {
				if b >= 0xFE {
					t.Fatalf("robots_t.hex: .rodata[%d] = 0x%02X collides with BEGIN(0xFE)/END(0xFF)", i, b)
				}
			}
		}
		// Verify every Third-Generation module reserves g_updi_mailbox (4 bytes) at exact SRAM base 0x3800.
		if strings.HasPrefix(tc.hexRel, "third/") {
			if stats.MailboxBytes != 4 {
				t.Fatalf("%s: MailboxBytes = %d, want 4", tc.hexRel, stats.MailboxBytes)
			}
			ef, err := elf.Open(objPath)
			if err != nil {
				t.Fatalf("elf.Open(%s): %v", objPath, err)
			}
			syms, err := ef.Symbols()
			ef.Close()
			if err != nil {
				t.Fatalf("ef.Symbols(%s): %v", objPath, err)
			}
			foundMailbox := false
			for _, sym := range syms {
				if sym.Name == "g_updi_mailbox" {
					sec := ef.Sections[sym.Section]
					if sec.Name != ".updi_mailbox" || sym.Value != 0 {
						t.Fatalf("%s: g_updi_mailbox in section %q+0x%X, want .updi_mailbox+0x0",
							tc.hexRel, sec.Name, sym.Value)
					}
					foundMailbox = true
				}
			}
			if !foundMailbox {
				t.Fatalf("%s: missing global symbol g_updi_mailbox", tc.hexRel)
			}
		}
	}
}
