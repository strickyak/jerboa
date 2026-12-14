// Command avrlink links a freestanding ATtiny1616 ELF32-AVR object file (.o)
// compiled by `clang --target=avr -mmcu=attiny1616 -c` into an Intel HEX (.hex)
// or raw binary (.bin) image.
package main

import (
	"flag"
	"fmt"
	"os"
	"path/filepath"
	"strings"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/avrlink"
	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/updi"
)

func main() {
	inPath := flag.String("in", "", "Input ELF32-AVR relocatable object (.o)")
	outPath := flag.String("out", "", "Output firmware file (.hex or .bin)")
	binOut := flag.String("bin", "", "Optional raw binary output path (for llvm-objdump inspection)")
	flag.Parse()

	if *inPath == "" || *outPath == "" {
		fmt.Fprintf(os.Stderr, "Usage: avrlink -in <file.o> -out <file.hex> [-bin <file.bin>]\n")
		os.Exit(2)
	}

	flash, stats, err := avrlink.LinkObject(*inPath)
	if err != nil {
		fmt.Fprintf(os.Stderr, "avrlink error: %v\n", err)
		os.Exit(1)
	}

	if *binOut != "" {
		if err := os.WriteFile(*binOut, flash, 0644); err != nil {
			fmt.Fprintf(os.Stderr, "write %s: %v\n", *binOut, err)
			os.Exit(1)
		}
	}

	ext := strings.ToLower(filepath.Ext(*outPath))
	if ext == ".hex" || ext == ".ihex" {
		txt := updi.FormatIntelHex(0x0000, flash)
		if err := os.WriteFile(*outPath, []byte(txt), 0644); err != nil {
			fmt.Fprintf(os.Stderr, "write %s: %v\n", *outPath, err)
			os.Exit(1)
		}
	} else {
		if err := os.WriteFile(*outPath, flash, 0644); err != nil {
			fmt.Fprintf(os.Stderr, "write %s: %v\n", *outPath, err)
			os.Exit(1)
		}
	}

	fmt.Printf("Linked %s -> %s: Flash %d / %d B (.vectors=%d, .text=%d, .rodata=%d, .data=%d), SRAM %d / %d B (.data=%d, .bss=%d)\n",
		*inPath, *outPath,
		stats.TotalFlash, avrlink.ATtiny1616FlashSize,
		stats.VectorsBytes, stats.TextBytes, stats.RodataBytes, stats.DataBytes,
		stats.TotalSRAM, avrlink.ATtiny1616SRAMSize,
		stats.DataBytes, stats.BSSBytes,
	)
}
