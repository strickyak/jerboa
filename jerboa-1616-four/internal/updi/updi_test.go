package updi

import (
	"bytes"
	"testing"
)

func TestIntelHexRoundTrip(t *testing.T) {
	orig := []byte{0x0C, 0x94, 0x34, 0x00, 0xDE, 0xAD, 0xBE, 0xEF}
	txt := FormatIntelHex(0x0000, orig)
	base, got, err := ParseIntelHex([]byte(txt))
	if err != nil {
		t.Fatalf("ParseIntelHex failed: %v", err)
	}
	if base != 0 {
		t.Fatalf("base = 0x%04X, want 0", base)
	}
	if !bytes.Equal(got, orig) {
		t.Fatalf("got % X, want % X", got, orig)
	}
}

func TestDecodeDeviceName(t *testing.T) {
	if got := DecodeDeviceName(ATtiny1616Signature); got != "ATtiny1616" {
		t.Fatalf("DecodeDeviceName(1E 94 21) = %q, want ATtiny1616", got)
	}
}
