// Command pubweb runs a standalone, read-only HTTP/HTTPS web server that serves
// jerboa-1616-four firmware .hex files and the browser-side Chrome Web Serial
// programmer UI without any server-side USB or serial-port access.
package main

import (
	"flag"
	"fmt"
	"log"
	"net/http"
	"os"
	"strings"
	"time"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/pubweb"
)

func main() {
	hexDir := flag.String("hex-dir", ".", "Path to directory containing firmware .hex files (e.g. *.hex, single/*.hex, third/*.hex)")
	listenAddr := flag.String("listen", ":8080", "HTTP/HTTPS listen address")
	prefix := flag.String("prefix", "", "Optional URL mount prefix (e.g. /jerboa to serve under /jerboa/*)")
	tlsCert := flag.String("tls-cert", "", "Optional TLS certificate file for serving HTTPS directly")
	tlsKey := flag.String("tls-key", "", "Optional TLS private key file for serving HTTPS directly")
	flag.Parse()

	if (*tlsCert != "") != (*tlsKey != "") {
		fmt.Fprintln(os.Stderr, "Error: --tls-cert and --tls-key must be provided together")
		os.Exit(2)
	}

	logger := log.New(os.Stdout, "pubweb: ", log.LstdFlags)
	handler, err := pubweb.NewHandler(pubweb.Config{
		HexDir: *hexDir,
		Prefix: *prefix,
		Logger: logger,
	})
	if err != nil {
		fmt.Fprintf(os.Stderr, "Error: %v\n", err)
		os.Exit(1)
	}

	mux := http.NewServeMux()
	pfx := handler.Prefix()
	if pfx == "" {
		mux.Handle("/", handler)
	} else {
		mux.Handle(pfx, handler)
		mux.Handle(pfx+"/", handler)
	}

	scheme := "http"
	if *tlsCert != "" {
		scheme = "https"
	}
	hostPart := *listenAddr
	if strings.HasPrefix(hostPart, ":") {
		hostPart = "localhost" + hostPart
	}
	baseURL := fmt.Sprintf("%s://%s%s/", scheme, hostPart, pfx)

	logger.Printf("serving %d allowlisted .hex firmwares from %q on %s (Canvas: %s | Expert: %sexpert)",
		len(handler.Catalog().Entries), *hexDir, *listenAddr, baseURL, baseURL)

	srv := &http.Server{
		Addr:              *listenAddr,
		Handler:           mux,
		ReadHeaderTimeout: 5 * time.Second,
		ReadTimeout:       10 * time.Second,
		WriteTimeout:      30 * time.Second,
		IdleTimeout:       60 * time.Second,
	}

	if *tlsCert != "" {
		err = srv.ListenAndServeTLS(*tlsCert, *tlsKey)
	} else {
		err = srv.ListenAndServe()
	}
	if err != nil && err != http.ErrServerClosed {
		fmt.Fprintf(os.Stderr, "Error: %v\n", err)
		os.Exit(1)
	}
}
