// Package pubwebhandler exports the read-only Jerboa Web Serial HTTP handler
// implemented in internal/pubweb so external Go web servers can mount it under
// a path prefix such as "/jerboa/*":
//
//	h, err := pubwebhandler.NewHandler(pubwebhandler.Config{
//	    HexDir: "/path/to/jerboa-hex",
//	    Prefix: "/jerboa",
//	})
//	mux.Handle("/jerboa", h)
//	mux.Handle("/jerboa/", h)
package pubwebhandler

import "github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/pubweb"

// Config configures the firmware .hex directory and URL mount prefix.
type Config = pubweb.Config

// Handler is an http.Handler serving the Chrome Web Serial programmer UI and
// allowlisted .hex firmware files.
type Handler = pubweb.Handler

// Catalog holds the validated firmware catalog metadata loaded from HexDir.
type Catalog = pubweb.Catalog

// NewHandler validates HexDir and returns a read-only http.Handler ready to
// mount at "/" or under a path prefix such as "/jerboa/*".
func NewHandler(cfg Config) (*Handler, error) {
	return pubweb.NewHandler(cfg)
}
