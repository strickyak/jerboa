package updi

import (
	"bufio"
	"bytes"
	"encoding/hex"
	"fmt"
	"os"
	"path/filepath"
	"strconv"
	"strings"
)

// LoadFirmwareFile loads either an Intel HEX (.hex / .ihex) file or a raw
// binary (.bin) image bounded to ATtiny1616's 16 KiB Flash (0x0000..0x3FFF, or
// mapped addresses 0x8000..0xBFFF). Returns the base flash offset and image bytes.
func LoadFirmwareFile(path string) (uint16, []byte, error) {
	raw, err := os.ReadFile(path)
	if err != nil {
		return 0, nil, err
	}
	ext := strings.ToLower(filepath.Ext(path))
	trimmed := bytes.TrimSpace(raw)
	if ext == ".hex" || ext == ".ihex" || (len(trimmed) > 0 && trimmed[0] == ':') {
		return ParseIntelHex(raw)
	}
	if len(raw) > FlashSize {
		return 0, nil, fmt.Errorf("binary file %s (%d bytes) exceeds 16 KiB flash", path, len(raw))
	}
	return 0, raw, nil
}

// ParseIntelHex parses an Intel HEX image into a contiguous Flash byte slice
// filled with 0xFF for unpopulated gaps. Supports both 0-based (0x0000..0x3FFF)
// and UPDI-mapped (0x8000..0xBFFF) AVR Flash addresses.
func ParseIntelHex(data []byte) (uint16, []byte, error) {
	mem := make([]byte, FlashSize)
	for i := range mem {
		mem[i] = 0xFF
	}
	minAddr := FlashSize
	maxAddr := -1
	upperBase := uint32(0)

	scanner := bufio.NewScanner(bytes.NewReader(data))
	lineNum := 0
	for scanner.Scan() {
		lineNum++
		line := strings.TrimSpace(scanner.Text())
		if line == "" {
			continue
		}
		if !strings.HasPrefix(line, ":") {
			return 0, nil, fmt.Errorf("ihex line %d: missing ':' prefix", lineNum)
		}
		rec, err := hex.DecodeString(line[1:])
		if err != nil || len(rec) < 5 {
			return 0, nil, fmt.Errorf("ihex line %d: invalid hex record", lineNum)
		}
		count := int(rec[0])
		if len(rec) != 5+count {
			return 0, nil, fmt.Errorf("ihex line %d: byte count %d != record payload %d", lineNum, count, len(rec)-5)
		}
		var sum uint8
		for _, b := range rec {
			sum += b
		}
		if sum != 0 {
			return 0, nil, fmt.Errorf("ihex line %d: checksum mismatch (sum=0x%02X)", lineNum, sum)
		}

		addr := uint32(rec[1])<<8 | uint32(rec[2])
		recType := rec[3]
		payload := rec[4 : 4+count]

		switch recType {
		case 0x00: // Data
			fullAddr := upperBase + addr
			if fullAddr >= AddrFLASH && fullAddr < AddrFLASH+FlashSize {
				fullAddr -= AddrFLASH
			}
			if int(fullAddr)+count > FlashSize {
				return 0, nil, fmt.Errorf("ihex line %d: address 0x%X..0x%X out of 16 KiB flash range",
					lineNum, fullAddr, int(fullAddr)+count)
			}
			copy(mem[fullAddr:], payload)
			if count > 0 {
				if int(fullAddr) < minAddr {
					minAddr = int(fullAddr)
				}
				if int(fullAddr)+count-1 > maxAddr {
					maxAddr = int(fullAddr) + count - 1
				}
			}
		case 0x01: // EOF
			goto done
		case 0x02: // Extended Segment Address
			if count != 2 {
				return 0, nil, fmt.Errorf("ihex line %d: invalid type 02 length", lineNum)
			}
			upperBase = (uint32(payload[0])<<8 | uint32(payload[1])) << 4
		case 0x04: // Extended Linear Address
			if count != 2 {
				return 0, nil, fmt.Errorf("ihex line %d: invalid type 04 length", lineNum)
			}
			upperBase = (uint32(payload[0])<<8 | uint32(payload[1])) << 16
		case 0x03, 0x05: // Start Segment / Start Linear Address (ignore)
		default:
			return 0, nil, fmt.Errorf("ihex line %d: unsupported record type 0x%02X", lineNum, recType)
		}
	}
	if err := scanner.Err(); err != nil {
		return 0, nil, err
	}

done:
	if maxAddr < 0 {
		return 0, nil, fmt.Errorf("ihex contains no data records")
	}
	// Align base down to a 64-byte Flash page boundary.
	alignedBase := (minAddr / FlashPageSize) * FlashPageSize
	return uint16(alignedBase), mem[alignedBase : maxAddr+1], nil
}

// FormatIntelHex encodes data at baseAddr into Intel HEX text format.
func FormatIntelHex(baseAddr uint16, data []byte) string {
	var sb strings.Builder
	const rowBytes = 16
	for off := 0; off < len(data); off += rowBytes {
		n := len(data) - off
		if n > rowBytes {
			n = rowBytes
		}
		addr := baseAddr + uint16(off)
		sum := uint8(n) + uint8(addr>>8) + uint8(addr&0xFF)
		sb.WriteString(fmt.Sprintf(":%02X%04X00", n, addr))
		for i := 0; i < n; i++ {
			b := data[off+i]
			sum += b
			sb.WriteString(fmt.Sprintf("%02X", b))
		}
		checksum := uint8(-int8(sum))
		sb.WriteString(fmt.Sprintf("%02X\n", checksum))
	}
	sb.WriteString(":00000001FF\n")
	return sb.String()
}

// ParseUintAuto parses a decimal or 0x-prefixed hex integer.
func ParseUintAuto(s string) (uint64, error) {
	return strconv.ParseUint(strings.TrimSpace(s), 0, 64)
}
