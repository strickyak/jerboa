//go:build linux

package serial

import (
	"path/filepath"
	"sort"
)

// DiscoverPorts returns candidate Linux serial devices for CH340 / jerboa-1616-four.
// Prefers stable /dev/serial/by-id/ symlinks for QinHeng CH340 (1a86:*) over /dev/ttyUSB*,
// deduplicating by resolved real path.
func DiscoverPorts() []string {
	seenReal := make(map[string]bool)
	var out []string

	addGlob := func(pattern string) {
		matches, err := filepath.Glob(pattern)
		if err != nil {
			return
		}
		sort.Strings(matches)
		for _, m := range matches {
			realPath, err := filepath.EvalSymlinks(m)
			if err != nil {
				realPath = m
			}
			if seenReal[realPath] {
				continue
			}
			seenReal[realPath] = true
			out = append(out, m)
		}
	}

	addGlob("/dev/serial/by-id/usb-1a86_*")
	addGlob("/dev/serial/by-id/*CH340*")
	addGlob("/dev/ttyUSB*")
	return out
}
