// Package jerboa embeds prebuilt ATtiny1616 Intel HEX firmware images (both
// root multi-mode/display *.hex and single-purpose single/*.hex) so the jerboa
// CLI and HTTP programmer (`jerboa --listen=:8080`) work as a self-contained
// cross-platform binary.
package jerboa

import "embed"

// EmbeddedHexFS holds all compiled root *.hex, single/*.hex, and third/*.hex firmware files.
//
//go:embed *.hex single/*.hex third/*.hex
var EmbeddedHexFS embed.FS
