// Package pubweb serves the jerboa-1616-four firmware catalog (.hex files) and
// browser-side Chrome Web Serial programmer UI with zero server-side serial or
// hardware dependencies. It can run standalone via cmd/pubweb or mount inside a
// larger Go HTTP server (for example under "/jerboa/*").
package pubweb

import (
	"bufio"
	"bytes"
	"encoding/hex"
	"fmt"
	"strings"
)

const (
	// FlashSize is ATtiny1616's 16 KiB internal Flash capacity.
	FlashSize = 16384
	// FlashPageSize is ATtiny1616's 64-byte NVM erase/write page size.
	FlashPageSize = 64
	// AddrFLASH is ATtiny1616's UPDI data-space mapped Flash base address.
	AddrFLASH = 0x8000
	// FlashSampleHeadPages is the 42-page (2,688-byte) initial Flash read used
	// to fingerprint on-chip firmware over Web Serial.
	FlashSampleHeadPages = 42
	// FlashSampleHeadBytes is 42 * 64 = 2,688 bytes.
	FlashSampleHeadBytes = FlashSampleHeadPages * FlashPageSize
	// MaxHexFileBytes caps individual .hex file reads from --hex-dir.
	MaxHexFileBytes = 128 * 1024
)

// ParseIntelHex parses and validates an Intel HEX firmware image bounded to
// ATtiny1616's 16 KiB Flash, returning the 64-byte-aligned base offset and
// unpadded binary payload.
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
			return 0, nil, fmt.Errorf("ihex line %d: byte count %d != payload %d", lineNum, count, len(rec)-5)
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
		case 0x00: // Data record
			fullAddr := upperBase + addr
			if fullAddr >= AddrFLASH && fullAddr < AddrFLASH+FlashSize {
				fullAddr -= AddrFLASH
			}
			if int(fullAddr)+count > FlashSize {
				return 0, nil, fmt.Errorf("ihex line %d: address 0x%X..0x%X exceeds 16 KiB flash",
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
		case 0x01: // EOF record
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
		case 0x03, 0x05: // Start Segment / Start Linear Address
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
	alignedBase := (minAddr / FlashPageSize) * FlashPageSize
	return uint16(alignedBase), mem[alignedBase : maxAddr+1], nil
}
