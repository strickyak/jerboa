// Package jerboa embeds prebuilt ATtiny1616 Intel HEX firmware images (both
// root multi-mode/display *.hex and single-purpose single/*.hex) so the jerboa
// CLI and HTTP programmer (`jerboa --listen=:8080`) work as a self-contained
// cross-platform binary.
package jerboa

import "embed"

// EmbeddedHexFS holds all compiled root *.hex and single/*.hex firmware files.
//
//go:embed *.hex single/*.hex
var EmbeddedHexFS embed.FS
