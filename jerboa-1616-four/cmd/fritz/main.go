// Command fritz renders "Fritzing"-style patch wiring diagrams (.png) for the
// jerboa-1616-four modular synthesizer board from a concise text wiring list.
//
// Examples:
//
//	./fritz -spec '{ X="COMBO LFO:T+T*+S"; Y="COMBO SIN+E*+VCA"; F(X)=A(Y); L(X)=B(Y); F(Y)=A(scope-in)=A(audio-in) }' -out patch.png
//	./fritz -in demo1.jfz -out demo1.png
package main

import (
	"flag"
	"fmt"
	"image/png"
	"io"
	"os"
	"strings"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/fritz"
)

func main() {
	specFlag := flag.String("spec", "", "Inline Jerboa Fritzing wiring specification")
	inFlag := flag.String("in", "", "Input .jfz wiring specification file (defaults to stdin if -spec is empty)")
	outFlag := flag.String("out", "patch.png", "Output PNG file path")
	dimFlag := flag.Float64("dim", 0.42, "Dimming factor for non-spotlighted PCB background (0.15..1.0)")
	flag.Parse()

	var specText string
	switch {
	case strings.TrimSpace(*specFlag) != "":
		specText = *specFlag
	case strings.TrimSpace(*inFlag) != "":
		raw, err := os.ReadFile(*inFlag)
		if err != nil {
			fatalf("read %s: %v", *inFlag, err)
		}
		specText = string(raw)
	case flag.NArg() == 1:
		raw, err := os.ReadFile(flag.Arg(0))
		if err != nil {
			fatalf("read %s: %v", flag.Arg(0), err)
		}
		specText = string(raw)
	default:
		raw, err := io.ReadAll(os.Stdin)
		if err != nil {
			fatalf("read stdin: %v", err)
		}
		specText = string(raw)
	}

	if strings.TrimSpace(specText) == "" {
		fatalf("empty patch specification (pass -spec '{ ... }' or -in file.jfz)")
	}

	img, routed, err := fritz.RenderPatch(specText, fritz.RenderOptions{
		DimFactor: *dimFlag,
	})
	if err != nil {
		fatalf("%v", err)
	}

	f, err := os.Create(*outFlag)
	if err != nil {
		fatalf("create %s: %v", *outFlag, err)
	}
	if err := png.Encode(f, img); err != nil {
		_ = f.Close()
		fatalf("encode PNG %s: %v", *outFlag, err)
	}
	if err := f.Close(); err != nil {
		fatalf("close %s: %v", *outFlag, err)
	}

	fmt.Fprintf(os.Stderr, "Wrote %s (%dx%d): %s\n",
		*outFlag, img.Bounds().Dx(), img.Bounds().Dy(), routed.SummaryString())
}

func fatalf(format string, args ...any) {
	fmt.Fprintf(os.Stderr, "fritz: "+format+"\n", args...)
	os.Exit(1)
}
