package pubweb

import (
	"embed"
	"encoding/json"
	"errors"
	"io/fs"
	"log"
	"net/http"
	"strings"
)

//go:embed static/*
var staticFS embed.FS

// Config configures the standalone or mounted public Web Serial HTTP handler.
type Config struct {
	// HexDir is the filesystem directory containing .hex firmware files to serve
	// (e.g. *.hex, single/*.hex, third/*.hex). Required unless HexFS is provided.
	HexDir string

	// HexFS is an optional fs.FS alternative to HexDir (useful for testing or
	// custom VFS mounts).
	HexFS fs.FS

	// Prefix is an optional URL mount prefix such as "/jerboa" when installed
	// inside a larger Go web server under "/jerboa/*". Leave "" or "/" for root.
	// Note: the handler also works automatically if wrapped by http.StripPrefix.
	Prefix string

	// Logger receives startup notices (defaults to log.Default() if nil).
	Logger *log.Logger
}

// Handler is a read-only http.Handler serving the Chrome Web Serial UI, catalog
// metadata, and allowlisted .hex firmware files.
type Handler struct {
	prefix      string
	cat         *Catalog
	logger      *log.Logger
	catalogJSON []byte
}

// NewHandler validates the firmware .hex directory and constructs an http.Handler
// ready to mount at "/" or under a path prefix such as "/jerboa/*".
func NewHandler(cfg Config) (*Handler, error) {
	logger := cfg.Logger
	if logger == nil {
		logger = log.Default()
	}

	var (
		cat *Catalog
		err error
	)
	if cfg.HexFS != nil {
		cat, err = LoadCatalogFromFS(cfg.HexFS)
	} else if strings.TrimSpace(cfg.HexDir) != "" {
		cat, err = LoadCatalogFromDir(cfg.HexDir)
	} else {
		return nil, errors.New("pubweb.Config requires HexDir (or HexFS)")
	}
	if err != nil {
		return nil, err
	}

	catPayload := struct {
		Entries []*FirmwareEntry `json:"entries"`
		Presets []BoardPreset    `json:"presets"`
	}{
		Entries: cat.Entries,
		Presets: cat.Presets,
	}
	catBytes, err := json.MarshalIndent(catPayload, "", "  ")
	if err != nil {
		return nil, err
	}
	catBytes = append(catBytes, '\n')

	return &Handler{
		prefix:      normalizePrefix(cfg.Prefix),
		cat:         cat,
		logger:      logger,
		catalogJSON: catBytes,
	}, nil
}

// Catalog returns the loaded firmware catalog.
func (h *Handler) Catalog() *Catalog {
	return h.cat
}

// Prefix returns the normalized mount prefix ("" for root, or e.g. "/jerboa").
func (h *Handler) Prefix() string {
	return h.prefix
}

// ServeHTTP handles read-only GET/HEAD requests for the Web Serial UI, plain JS
// assets, catalog JSON, and allowlisted .hex files.
func (h *Handler) ServeHTTP(w http.ResponseWriter, r *http.Request) {
	setSecurityHeaders(w)

	if r.Method != http.MethodGet && r.Method != http.MethodHead {
		w.Header().Set("Allow", "GET, HEAD")
		writeJSONError(w, http.StatusMethodNotAllowed, "method not allowed (read-only server)")
		return
	}

	reqPath := r.URL.Path
	if reqPath == "" {
		reqPath = "/"
	}

	// Support both direct mounting (mux.Handle("/jerboa/", h)) and external
	// http.StripPrefix("/jerboa", h) wrapping.
	relPath := reqPath
	if h.prefix != "" {
		if reqPath == h.prefix {
			redirectWithQuery(w, r, h.prefix+"/")
			return
		}
		if strings.HasPrefix(reqPath, h.prefix+"/") {
			relPath = strings.TrimPrefix(reqPath, h.prefix)
		}
	}
	if relPath == "" {
		relPath = "/"
	}

	baseRoot := "/"
	if h.prefix != "" {
		baseRoot = h.prefix + "/"
	}

	switch relPath {
	case "/":
		serveEmbeddedAsset(w, r, "static/canvas.html", "text/html; charset=utf-8")
		return
	case "/canvas", "/canvas/":
		redirectWithQuery(w, r, baseRoot)
		return
	case "/expert":
		serveEmbeddedAsset(w, r, "static/expert.html", "text/html; charset=utf-8")
		return
	case "/expert/":
		redirectWithQuery(w, r, baseRoot+"expert")
		return
	case "/updi_webserial.js":
		serveEmbeddedAsset(w, r, "static/updi_webserial.js", "application/javascript; charset=utf-8")
		return
	case "/canvas_app.js":
		serveEmbeddedAsset(w, r, "static/canvas_app.js", "application/javascript; charset=utf-8")
		return
	case "/expert_app.js":
		serveEmbeddedAsset(w, r, "static/expert_app.js", "application/javascript; charset=utf-8")
		return
	case "/api/catalog":
		w.Header().Set("Content-Type", "application/json; charset=utf-8")
		w.Header().Set("Cache-Control", "no-cache")
		w.WriteHeader(http.StatusOK)
		if r.Method == http.MethodGet {
			_, _ = w.Write(h.catalogJSON)
		}
		return
	}

	if strings.HasPrefix(relPath, "/hex/") {
		fwID := strings.TrimPrefix(relPath, "/hex/")
		entry, ok := h.cat.Lookup(fwID)
		if !ok {
			http.NotFound(w, r)
			return
		}
		w.Header().Set("Content-Type", "text/plain; charset=utf-8")
		w.Header().Set("Cache-Control", "no-cache")
		w.WriteHeader(http.StatusOK)
		if r.Method == http.MethodGet {
			_, _ = w.Write(entry.RawHex())
		}
		return
	}

	http.NotFound(w, r)
}

func normalizePrefix(p string) string {
	p = strings.TrimSpace(p)
	if p == "" || p == "/" {
		return ""
	}
	if !strings.HasPrefix(p, "/") {
		p = "/" + p
	}
	return strings.TrimRight(p, "/")
}

func redirectWithQuery(w http.ResponseWriter, r *http.Request, target string) {
	if r.URL.RawQuery != "" {
		target += "?" + r.URL.RawQuery
	}
	http.Redirect(w, r, target, http.StatusTemporaryRedirect)
}

func setSecurityHeaders(w http.ResponseWriter) {
	h := w.Header()
	h.Set("X-Content-Type-Options", "nosniff")
	h.Set("X-Frame-Options", "DENY")
	h.Set("Referrer-Policy", "no-referrer")
	h.Set("Content-Security-Policy", "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'")
}

func serveEmbeddedAsset(w http.ResponseWriter, r *http.Request, assetPath string, contentType string) {
	data, err := staticFS.ReadFile(assetPath)
	if err != nil {
		http.NotFound(w, r)
		return
	}
	w.Header().Set("Content-Type", contentType)
	w.Header().Set("Cache-Control", "no-cache")
	w.WriteHeader(http.StatusOK)
	if r.Method == http.MethodGet {
		_, _ = w.Write(data)
	}
}

func writeJSONError(w http.ResponseWriter, status int, msg string) {
	w.Header().Set("Content-Type", "application/json; charset=utf-8")
	w.Header().Set("Cache-Control", "no-store")
	w.WriteHeader(status)
	_ = json.NewEncoder(w).Encode(map[string]string{"error": msg})
}
