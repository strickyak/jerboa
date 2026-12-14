//go:build darwin

package serial

import (
	"path/filepath"
	"sort"
)

// DiscoverPorts returns macOS CH340 / USB serial callout devices.
func DiscoverPorts() []string {
	seen := make(map[string]bool)
	var out []string
	for _, pattern := range []string{"/dev/cu.wchusbserial*", "/dev/cu.usbserial*"} {
		matches, err := filepath.Glob(pattern)
		if err != nil {
			continue
		}
		sort.Strings(matches)
		for _, m := range matches {
			if !seen[m] {
				seen[m] = true
				out = append(out, m)
			}
		}
	}
	return out
}
