// Package avrlink links single-object freestanding ELF32-AVR files produced by
// `clang --target=avr -mmcu=attiny1616 -c` into flat binary and Intel HEX
// firmware images for ATtiny1616 (avrxmega3 unified memory architecture).
//
// ATtiny1616 Memory Layout (avrxmega3):
//   - Program Flash (PC space): 0x0000..0x3FFF (16 KiB)
//   - Mapped Flash (LD space) : 0x8000..0xBFFF (mirrors Flash 0x0000..0x3FFF)
//   - Internal SRAM           : 0x3800..0x3FFF (2 KiB)
package avrlink

import (
	"debug/elf"
	"encoding/binary"
	"fmt"
	"strings"
)

const (
	ATtiny1616FlashSize     = 16384
	ATtiny1616FlashDataBase = 0x8000
	ATtiny1616SRAMBase      = 0x3800
	ATtiny1616SRAMSize      = 2048
)

// AVR ELF relocation type numbers (from AVR ABI / LLVM ELF/AVR.def).
const (
	R_AVR_NONE         = 0
	R_AVR_32           = 1
	R_AVR_7_PCREL      = 2
	R_AVR_13_PCREL     = 3
	R_AVR_16           = 4
	R_AVR_16_PM        = 5
	R_AVR_LO8_LDI      = 6
	R_AVR_HI8_LDI      = 7
	R_AVR_HH8_LDI      = 8
	R_AVR_LO8_LDI_NEG  = 9
	R_AVR_HI8_LDI_NEG  = 10
	R_AVR_HH8_LDI_NEG  = 11
	R_AVR_LO8_LDI_PM   = 12
	R_AVR_HI8_LDI_PM   = 13
	R_AVR_HH8_LDI_PM   = 14
	R_AVR_CALL         = 18
	R_AVR_LDI          = 19
	R_AVR_6            = 20
	R_AVR_6_ADIW       = 21
	R_AVR_MS8_LDI      = 22
	R_AVR_MS8_LDI_NEG  = 23
	R_AVR_LO8_LDI_GS   = 24
	R_AVR_HI8_LDI_GS   = 25
	R_AVR_8            = 26
	R_AVR_8_LO8        = 27
	R_AVR_8_HI8        = 28
	R_AVR_8_HLO8       = 29
)

// LinkStats summarizes section sizes after linking an ATtiny1616 ELF object.
type LinkStats struct {
	VectorsBytes int
	TextBytes    int
	RodataBytes  int
	MailboxBytes int
	DataBytes    int
	BSSBytes     int
	TotalFlash   int
	TotalSRAM    int
}

type secPlacement struct {
	flashOff int  // offset in 0..0x3FFF Flash image (-1 if NOBITS)
	vma      int  // address used by symbols in this section
	size     int
	isCode   bool
	data     []byte
}

// LinkObject links a single relocatable ELF32-AVR object file (.o) for ATtiny1616
// and returns the linked Flash binary image along with section size statistics.
func LinkObject(objPath string) ([]byte, LinkStats, error) {
	var stats LinkStats
	ef, err := elf.Open(objPath)
	if err != nil {
		return nil, stats, fmt.Errorf("open ELF %s: %w", objPath, err)
	}
	defer ef.Close()

	if ef.Machine != elf.EM_AVR {
		return nil, stats, fmt.Errorf("%s: ELF machine is %v, want EM_AVR", objPath, ef.Machine)
	}

	placements := make(map[int]*secPlacement)
	flashPos := 0

	alignEven := func(n int) int {
		if n%2 != 0 {
			return n + 1
		}
		return n
	}

	// 1. Place .vectors at Flash 0x0000 if present.
	for idx, sec := range ef.Sections {
		if sec.Type == elf.SHT_PROGBITS && sec.Name == ".vectors" {
			b, err := sec.Data()
			if err != nil {
				return nil, stats, err
			}
			placements[idx] = &secPlacement{
				flashOff: flashPos,
				vma:      flashPos,
				size:     len(b),
				isCode:   true,
				data:     b,
			}
			stats.VectorsBytes += len(b)
			flashPos = alignEven(flashPos + len(b))
		}
	}

	// 2. Place executable .init* / .text* sections in Flash (VMA = 0x0000 + flashOff).
	for idx, sec := range ef.Sections {
		if _, done := placements[idx]; done {
			continue
		}
		if sec.Type == elf.SHT_PROGBITS && (sec.Flags&elf.SHF_EXECINSTR) != 0 {
			b, err := sec.Data()
			if err != nil {
				return nil, stats, err
			}
			placements[idx] = &secPlacement{
				flashOff: flashPos,
				vma:      flashPos,
				size:     len(b),
				isCode:   true,
				data:     b,
			}
			stats.TextBytes += len(b)
			flashPos = alignEven(flashPos + len(b))
		}
	}

	// 3. Place read-only .rodata* / .progmem* sections in Flash, mapped into
	//    ATtiny1616 unified data space at VMA = 0x8000 + flashOff!
	for idx, sec := range ef.Sections {
		if _, done := placements[idx]; done {
			continue
		}
		if sec.Type == elf.SHT_PROGBITS && (sec.Flags&elf.SHF_ALLOC) != 0 && (sec.Flags&elf.SHF_WRITE) == 0 {
			b, err := sec.Data()
			if err != nil {
				return nil, stats, err
			}
			placements[idx] = &secPlacement{
				flashOff: flashPos,
				vma:      ATtiny1616FlashDataBase + flashPos,
				size:     len(b),
				isCode:   false,
				data:     b,
			}
			stats.RodataBytes += len(b)
			flashPos = alignEven(flashPos + len(b))
		}
	}

	// 3b. Place optional .updi_mailbox section at fixed SRAM base 0x3800..0x3803
	//     (used by Third-Generation modules for instant UPDI mode switching; omitted
	//     by Gen 1/2 modules so their binary images remain bit-for-bit identical).
	sramPos := ATtiny1616SRAMBase
	for idx, sec := range ef.Sections {
		if _, done := placements[idx]; done {
			continue
		}
		if sec.Name == ".updi_mailbox" && (sec.Flags&elf.SHF_ALLOC) != 0 {
			sz := int(sec.Size)
			placements[idx] = &secPlacement{
				flashOff: -1,
				vma:      sramPos,
				size:     sz,
				isCode:   false,
			}
			stats.MailboxBytes += sz
			sramPos += sz
		}
	}

	// 4. Place writable .data* sections: LMA in Flash at flashPos, VMA in SRAM after .updi_mailbox.
	dataSRAMStart := sramPos
	dataFlashStart := flashPos
	for idx, sec := range ef.Sections {
		if _, done := placements[idx]; done {
			continue
		}
		if sec.Type == elf.SHT_PROGBITS && (sec.Flags&elf.SHF_ALLOC) != 0 && (sec.Flags&elf.SHF_WRITE) != 0 {
			b, err := sec.Data()
			if err != nil {
				return nil, stats, err
			}
			placements[idx] = &secPlacement{
				flashOff: flashPos,
				vma:      sramPos,
				size:     len(b),
				isCode:   false,
				data:     b,
			}
			stats.DataBytes += len(b)
			sramPos += len(b)
			flashPos = alignEven(flashPos + len(b))
		}
	}

	// 5. Place .bss* (SHT_NOBITS) in SRAM right after .data.
	bssSRAMStart := sramPos
	for idx, sec := range ef.Sections {
		if _, done := placements[idx]; done {
			continue
		}
		if sec.Type == elf.SHT_NOBITS && (sec.Flags&elf.SHF_ALLOC) != 0 {
			sz := int(sec.Size)
			placements[idx] = &secPlacement{
				flashOff: -1,
				vma:      sramPos,
				size:     sz,
				isCode:   false,
			}
			stats.BSSBytes += sz
			sramPos += sz
		}
	}

	stats.TotalFlash = flashPos
	stats.TotalSRAM = sramPos - ATtiny1616SRAMBase
	if stats.TotalFlash > ATtiny1616FlashSize {
		return nil, stats, fmt.Errorf("linked flash size %d exceeds ATtiny1616 16384 B", stats.TotalFlash)
	}
	if stats.TotalSRAM > ATtiny1616SRAMSize {
		return nil, stats, fmt.Errorf("linked SRAM size %d exceeds ATtiny1616 2048 B", stats.TotalSRAM)
	}

	// Assemble raw Flash buffer.
	flash := make([]byte, flashPos)
	for i := range flash {
		flash[i] = 0xFF
	}
	for _, pl := range placements {
		if pl.flashOff >= 0 && len(pl.data) > 0 {
			copy(flash[pl.flashOff:], pl.data)
		}
	}

	// Provide built-in linker symbols for startup code (__data_load_start, etc.).
	builtinSyms := map[string]int{
		"__data_load_start": ATtiny1616FlashDataBase + dataFlashStart,
		"__data_start":      dataSRAMStart,
		"__data_end":        dataSRAMStart + stats.DataBytes,
		"__bss_start":       bssSRAMStart,
		"__bss_end":         bssSRAMStart + stats.BSSBytes,
		"__stack":           ATtiny1616SRAMBase + ATtiny1616SRAMSize - 1, // 0x3FFF
	}

	syms, err := ef.Symbols()
	if err != nil {
		return nil, stats, fmt.Errorf("read symbols: %w", err)
	}

	resolveSym := func(symIdx uint32) (int, string, error) {
		if symIdx == 0 || int(symIdx) > len(syms) {
			return 0, "", fmt.Errorf("invalid symbol index %d", symIdx)
		}
		sym := syms[symIdx-1] // debug/elf.Symbols() omits symbol 0
		if sym.Section == elf.SHN_UNDEF {
			// Clang emits benign undefined marker references to __do_copy_data / __do_clear_bss
			// that only appear in symbol table (never in relocations) unless startup isn't custom.
			if val, ok := builtinSyms[sym.Name]; ok {
				return val, sym.Name, nil
			}
			return 0, sym.Name, fmt.Errorf("undefined symbol %q", sym.Name)
		}
		if sym.Section == elf.SHN_ABS {
			return int(sym.Value), sym.Name, nil
		}
		pl, ok := placements[int(sym.Section)]
		if !ok {
			return 0, sym.Name, fmt.Errorf("symbol %q references unplaced section %d", sym.Name, sym.Section)
		}
		return pl.vma + int(sym.Value), sym.Name, nil
	}

	// 6. Apply all SHT_RELA sections targeting placed PROGBITS sections.
	for _, sec := range ef.Sections {
		if sec.Type != elf.SHT_RELA {
			continue
		}
		targetIdx := int(sec.Info)
		targetPl, ok := placements[targetIdx]
		if !ok || targetPl.flashOff < 0 {
			continue
		}
		relaBytes, err := sec.Data()
		if err != nil {
			return nil, stats, err
		}
		if len(relaBytes)%12 != 0 {
			return nil, stats, fmt.Errorf("section %s size %d not a multiple of 12 (Elf32_Rela)", sec.Name, len(relaBytes))
		}
		for off := 0; off < len(relaBytes); off += 12 {
			rOffset := int(binary.LittleEndian.Uint32(relaBytes[off : off+4]))
			rInfo := binary.LittleEndian.Uint32(relaBytes[off+4 : off+8])
			rAddend := int(int32(binary.LittleEndian.Uint32(relaBytes[off+8 : off+12])))

			symIdx := rInfo >> 8
			rType := rInfo & 0xFF
			if rType == R_AVR_NONE {
				continue
			}

			symAddr, symName, err := resolveSym(symIdx)
			if err != nil {
				return nil, stats, fmt.Errorf("reloc in %s+0x%X: %w", ef.Sections[targetIdx].Name, rOffset, err)
			}
			S := symAddr + rAddend
			P := targetPl.vma + rOffset
			imgPos := targetPl.flashOff + rOffset

			if err := applyAVRReloc(flash, imgPos, rType, S, P, symName); err != nil {
				return nil, stats, fmt.Errorf("reloc %s+0x%X (%s): %w", ef.Sections[targetIdx].Name, rOffset, symName, err)
			}
		}
	}

	// Verify no unexpected undefined symbols exist outside Clang's inert markers.
	for _, sym := range syms {
		if sym.Section == elf.SHN_UNDEF && sym.Name != "" {
			if _, ok := builtinSyms[sym.Name]; ok {
				continue
			}
			if strings.HasPrefix(sym.Name, "__do_copy_data") || strings.HasPrefix(sym.Name, "__do_clear_bss") {
				continue
			}
			return nil, stats, fmt.Errorf("unresolved external symbol %q (avoid libgcc helper calls)", sym.Name)
		}
	}

	return flash, stats, nil
}

// patchLDI patches an AVR immediate instruction (LDI, SUBI, SBCI, ANDI, ORI, CPI):
// opcode word encoding: 0bxxxx_KKKK_dddd_KKKK where high nibble of imm8 is bits 11..8
// and low nibble of imm8 is bits 3..0.
func patchLDI(flash []byte, pos int, imm8 uint8) {
	insn := binary.LittleEndian.Uint16(flash[pos : pos+2])
	insn &^= 0x0F0F
	insn |= (uint16(imm8&0xF0) << 4) | uint16(imm8&0x0F)
	binary.LittleEndian.PutUint16(flash[pos:pos+2], insn)
}

func applyAVRReloc(flash []byte, pos int, rType uint32, S int, P int, symName string) error {
	switch rType {
	case R_AVR_16:
		binary.LittleEndian.PutUint16(flash[pos:pos+2], uint16(S))

	case R_AVR_16_PM, R_AVR_LO8_LDI_GS:
		if rType == R_AVR_16_PM {
			binary.LittleEndian.PutUint16(flash[pos:pos+2], uint16(S>>1))
		} else {
			patchLDI(flash, pos, uint8((S>>1)&0xFF))
		}

	case R_AVR_HI8_LDI_GS:
		patchLDI(flash, pos, uint8((S>>9)&0xFF))

	case R_AVR_32:
		binary.LittleEndian.PutUint32(flash[pos:pos+4], uint32(S))

	case R_AVR_8:
		flash[pos] = uint8(S & 0xFF)
	case R_AVR_8_LO8:
		flash[pos] = uint8(S & 0xFF)
	case R_AVR_8_HI8:
		flash[pos] = uint8((S >> 8) & 0xFF)
	case R_AVR_8_HLO8:
		flash[pos] = uint8((S >> 16) & 0xFF)

	case R_AVR_LDI, R_AVR_LO8_LDI:
		patchLDI(flash, pos, uint8(S&0xFF))
	case R_AVR_HI8_LDI:
		patchLDI(flash, pos, uint8((S>>8)&0xFF))
	case R_AVR_HH8_LDI, R_AVR_MS8_LDI:
		patchLDI(flash, pos, uint8((S>>16)&0xFF))

	case R_AVR_LO8_LDI_NEG:
		neg := -S
		patchLDI(flash, pos, uint8(neg&0xFF))
	case R_AVR_HI8_LDI_NEG:
		neg := -S
		patchLDI(flash, pos, uint8((neg>>8)&0xFF))
	case R_AVR_HH8_LDI_NEG, R_AVR_MS8_LDI_NEG:
		neg := -S
		patchLDI(flash, pos, uint8((neg>>16)&0xFF))

	case R_AVR_LO8_LDI_PM:
		pm := S >> 1
		patchLDI(flash, pos, uint8(pm&0xFF))
	case R_AVR_HI8_LDI_PM:
		pm := S >> 1
		patchLDI(flash, pos, uint8((pm>>8)&0xFF))
	case R_AVR_HH8_LDI_PM:
		pm := S >> 1
		patchLDI(flash, pos, uint8((pm>>16)&0xFF))

	case R_AVR_13_PCREL:
		// RJMP / RCALL: 12-bit signed word offset from (P + 2).
		deltaBytes := S - (P + 2)
		if deltaBytes%2 != 0 {
			return fmt.Errorf("R_AVR_13_PCREL odd byte delta %d", deltaBytes)
		}
		k := deltaBytes / 2
		// On 16 KiB AVR, PC wraps modulo 8192 words, or check [-2048..2047].
		if k < -2048 || k > 2047 {
			return fmt.Errorf("R_AVR_13_PCREL word offset %d out of [-2048..2047]", k)
		}
		insn := binary.LittleEndian.Uint16(flash[pos : pos+2])
		insn = (insn & 0xF000) | (uint16(k) & 0x0FFF)
		binary.LittleEndian.PutUint16(flash[pos:pos+2], insn)

	case R_AVR_7_PCREL:
		// Conditional branch BRxx: 7-bit signed word offset [-64..63] in bits 9..3.
		deltaBytes := S - (P + 2)
		if deltaBytes%2 != 0 {
			return fmt.Errorf("R_AVR_7_PCREL odd byte delta %d", deltaBytes)
		}
		k := deltaBytes / 2
		if k < -64 || k > 63 {
			return fmt.Errorf("R_AVR_7_PCREL word offset %d out of [-64..63]", k)
		}
		insn := binary.LittleEndian.Uint16(flash[pos : pos+2])
		insn = (insn &^ (0x7F << 3)) | ((uint16(k) & 0x7F) << 3)
		binary.LittleEndian.PutUint16(flash[pos:pos+2], insn)

	case R_AVR_CALL:
		// 32-bit JMP / CALL: 22-bit word address k = S >> 1.
		// First 16-bit word holds k[21:17] in bits 8..4 and k[16] in bit 0;
		// Second 16-bit word holds k[15:0].
		if S%2 != 0 {
			return fmt.Errorf("R_AVR_CALL odd target address 0x%X", S)
		}
		k := uint32(S >> 1)
		w0 := binary.LittleEndian.Uint16(flash[pos : pos+2])
		w0 &^= 0x01F1
		w0 |= uint16(((k >> 17) & 0x1F) << 4)
		w0 |= uint16((k >> 16) & 0x01)
		binary.LittleEndian.PutUint16(flash[pos:pos+2], w0)
		binary.LittleEndian.PutUint16(flash[pos+2:pos+4], uint16(k&0xFFFF))

	case R_AVR_6:
		// LDD / STD Y+q or Z+q: 6-bit unsigned offset q (0..63) in bits [13, 11:10, 2:0].
		if S < 0 || S > 63 {
			return fmt.Errorf("R_AVR_6 offset %d out of [0..63]", S)
		}
		q := uint16(S)
		insn := binary.LittleEndian.Uint16(flash[pos : pos+2])
		insn &^= (1 << 13) | (3 << 10) | 7
		insn |= ((q >> 5) & 1) << 13
		insn |= ((q >> 3) & 3) << 10
		insn |= q & 7
		binary.LittleEndian.PutUint16(flash[pos:pos+2], insn)

	case R_AVR_6_ADIW:
		// ADIW / SBIW: 6-bit immediate K (0..63) in bits [7:6, 3:0].
		if S < 0 || S > 63 {
			return fmt.Errorf("R_AVR_6_ADIW immediate %d out of [0..63]", S)
		}
		k := uint16(S)
		insn := binary.LittleEndian.Uint16(flash[pos : pos+2])
		insn &^= (3 << 6) | 0x0F
		insn |= ((k >> 4) & 3) << 6
		insn |= k & 0x0F
		binary.LittleEndian.PutUint16(flash[pos:pos+2], insn)

	default:
		return fmt.Errorf("unsupported AVR relocation type %d for %s", rType, symName)
	}
	return nil
}
