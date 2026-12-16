package pubweb_test

import (
	"bytes"
	"encoding/json"
	"io"
	"net/http"
	"net/http/httptest"
	"os/exec"
	"path/filepath"
	"strings"
	"testing"
	"testing/fstest"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/pubweb"
	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/pubwebhandler"
)

func TestMountUnderJerboaPrefixAndStripPrefix(t *testing.T) {
	hexRoot := filepath.Join("..", "..")

	// Style 1: Mount directly on a larger Go web server mux with Prefix: "/jerboa"
	jerboaHandler, err := pubwebhandler.NewHandler(pubwebhandler.Config{
		HexDir: hexRoot,
		Prefix: "/jerboa",
	})
	if err != nil {
		t.Fatalf("NewHandler(Prefix=/jerboa): %v", err)
	}
	if got := len(jerboaHandler.Catalog().Entries); got != 47 {
		t.Fatalf("expected 47 allowlisted .hex entries loaded from %s, got %d", hexRoot, got)
	}

	parentMux := http.NewServeMux()
	parentMux.HandleFunc("/healthz", func(w http.ResponseWriter, _ *http.Request) {
		w.WriteHeader(http.StatusOK)
		_, _ = w.Write([]byte("parent-ok"))
	})
	parentMux.Handle("/jerboa", jerboaHandler)
	parentMux.Handle("/jerboa/", jerboaHandler)

	ts := httptest.NewServer(parentMux)
	defer ts.Close()

	// 1. Sibling route on the larger Go server remains untouched.
	res, err := http.Get(ts.URL + "/healthz")
	if err != nil {
		t.Fatalf("GET /healthz: %v", err)
	}
	body, _ := io.ReadAll(res.Body)
	res.Body.Close()
	if res.StatusCode != http.StatusOK || string(body) != "parent-ok" {
		t.Fatalf("unexpected /healthz response: status=%d body=%q", res.StatusCode, string(body))
	}

	// 2. Bare /jerboa redirects cleanly to /jerboa/ so relative asset URLs resolve under /jerboa/.
	noRedirectClient := &http.Client{
		CheckRedirect: func(_ *http.Request, _ []*http.Request) error {
			return http.ErrUseLastResponse
		},
	}
	res, err = noRedirectClient.Get(ts.URL + "/jerboa?brush=TRI")
	if err != nil {
		t.Fatalf("GET /jerboa: %v", err)
	}
	res.Body.Close()
	if res.StatusCode != http.StatusTemporaryRedirect || res.Header.Get("Location") != "/jerboa/?brush=TRI" {
		t.Fatalf("GET /jerboa status=%d Location=%q, want 307 /jerboa/?brush=TRI",
			res.StatusCode, res.Header.Get("Location"))
	}

	// 3. Static HTML and plain JS assets load under /jerboa/*.
	assetChecks := []struct {
		path   string
		substr string
	}{
		{"/jerboa/", `src="updi_webserial.js"`},
		{"/jerboa/expert", `src="expert_app.js"`},
		{"/jerboa/updi_webserial.js", "window.JerboaWebSerial"},
		{"/jerboa/canvas_app.js", "+ Add USB"},
		{"/jerboa/expert_app.js", "EXPERT"},
	}
	// Note: expert_app.js does not contain literal "EXPERT" (that's in expert.html); check "Program All Changed"
	assetChecks[4].substr = "Program All Changed"

	for _, ac := range assetChecks {
		res, err := http.Get(ts.URL + ac.path)
		if err != nil {
			t.Fatalf("GET %s: %v", ac.path, err)
		}
		b, _ := io.ReadAll(res.Body)
		res.Body.Close()
		if res.StatusCode != http.StatusOK || !bytes.Contains(b, []byte(ac.substr)) {
			t.Fatalf("GET %s: status=%d, missing %q", ac.path, res.StatusCode, ac.substr)
		}
		if csp := res.Header.Get("Content-Security-Policy"); !strings.Contains(csp, "script-src 'self'") {
			t.Fatalf("GET %s: expected strict CSP header, got %q", ac.path, csp)
		}
	}

	// 4. GET /jerboa/api/catalog returns all 44 entries with pageCrc32 fingerprints.
	res, err = http.Get(ts.URL + "/jerboa/api/catalog")
	if err != nil {
		t.Fatalf("GET /jerboa/api/catalog: %v", err)
	}
	var catResp struct {
		Entries []pubweb.FirmwareEntry `json:"entries"`
		Presets []pubweb.BoardPreset   `json:"presets"`
	}
	if err := json.NewDecoder(res.Body).Decode(&catResp); err != nil {
		t.Fatalf("decode catalog: %v", err)
	}
	res.Body.Close()
	if len(catResp.Entries) != 47 {
		t.Fatalf("expected 47 catalog entries, got %d", len(catResp.Entries))
	}

	// 5. Every single allowlisted .hex file downloads cleanly and parses back to exact FlashBytes.
	for _, e := range catResp.Entries {
		res, err := http.Get(ts.URL + "/jerboa/hex/" + e.ID)
		if err != nil {
			t.Fatalf("GET /jerboa/hex/%s: %v", e.ID, err)
		}
		rawHex, _ := io.ReadAll(res.Body)
		res.Body.Close()
		if res.StatusCode != http.StatusOK {
			t.Fatalf("GET /jerboa/hex/%s: status=%d", e.ID, res.StatusCode)
		}
		baseOff, img, err := pubweb.ParseIntelHex(rawHex)
		if err != nil {
			t.Fatalf("ParseIntelHex(/jerboa/hex/%s): %v", e.ID, err)
		}
		if baseOff != 0 || len(img) != e.FlashBytes {
			t.Fatalf("/jerboa/hex/%s: base=0x%X len=%d, want 0x0 %d", e.ID, baseOff, len(img), e.FlashBytes)
		}
	}

	// 6. Traversal / unlisted paths are rejected with 404, and non-GET/HEAD methods return 405.
	for _, badPath := range []string{
		"/jerboa/hex/../Makefile",
		"/jerboa/hex/../../go.mod",
		"/jerboa/hex/evil.hex",
		"/jerboa/api/boards",
		"/jerboa/api/program",
	} {
		res, err := http.Get(ts.URL + badPath)
		if err != nil {
			t.Fatalf("GET %s: %v", badPath, err)
		}
		res.Body.Close()
		if res.StatusCode != http.StatusNotFound {
			t.Fatalf("GET %s: status=%d, want 404", badPath, res.StatusCode)
		}
	}

	res, err = http.Post(ts.URL+"/jerboa/api/catalog", "application/json", strings.NewReader(`{}`))
	if err != nil {
		t.Fatalf("POST /jerboa/api/catalog: %v", err)
	}
	res.Body.Close()
	if res.StatusCode != http.StatusMethodNotAllowed {
		t.Fatalf("POST /jerboa/api/catalog: status=%d, want 405", res.StatusCode)
	}

	// Style 2: Also verify external http.StripPrefix("/jerboa", h) mounting works seamlessly.
	strippedHandler, err := pubwebhandler.NewHandler(pubwebhandler.Config{
		HexDir: hexRoot,
	})
	if err != nil {
		t.Fatalf("NewHandler(root): %v", err)
	}
	mux2 := http.NewServeMux()
	mux2.Handle("/jerboa/", http.StripPrefix("/jerboa", strippedHandler))
	ts2 := httptest.NewServer(mux2)
	defer ts2.Close()

	res, err = http.Get(ts2.URL + "/jerboa/hex/third/harmonics.hex")
	if err != nil {
		t.Fatalf("StripPrefix GET harmonics.hex: %v", err)
	}
	res.Body.Close()
	if res.StatusCode != http.StatusOK {
		t.Fatalf("StripPrefix GET harmonics.hex status=%d, want 200", res.StatusCode)
	}
}

func TestPageCRC32FingerprintsAllOverwritePairs(t *testing.T) {
	cat, err := pubweb.LoadCatalogFromDir(filepath.Join("..", ".."))
	if err != nil {
		t.Fatalf("LoadCatalogFromDir: %v", err)
	}
	if len(cat.Entries) != 47 {
		t.Fatalf("expected 47 entries, got %d", len(cat.Entries))
	}

	blank := make([]byte, pubweb.FlashSampleHeadBytes)
	for i := range blank {
		blank[i] = 0xFF
	}
	if id, isBlank := cat.MatchFlashPages(blank, nil); !isBlank || id != "" {
		t.Fatalf("blank flash matched (%q, %v), want (\"\", true)", id, isBlank)
	}

	// Exhaustively test all 44 x 44 = 1,936 page-overwrite pairs using ONLY PageCRC32.
	flashBuf := make([]byte, pubweb.FlashSize)
	for _, bg := range cat.Entries {
		bgImg := bg.PaddedImage()
		for _, fg := range cat.Entries {
			fgImg := fg.PaddedImage()
			for i := range flashBuf {
				flashBuf[i] = 0xFF
			}
			copy(flashBuf, bgImg)
			copy(flashBuf, fgImg)

			gotID, isBlank := cat.MatchFlashPages(
				flashBuf[:pubweb.FlashSampleHeadBytes],
				func(pageIdx int) ([]byte, error) {
					off := pageIdx * pubweb.FlashPageSize
					return flashBuf[off : off+pubweb.FlashPageSize], nil
				},
			)
			if isBlank {
				t.Fatalf("fg=%s over bg=%s falsely reported blank", fg.ID, bg.ID)
			}
			if gotID != fg.ID {
				t.Fatalf("fg=%s over bg=%s matched %q, want %q", fg.ID, bg.ID, gotID, fg.ID)
			}
		}
	}
}

func TestCuratedSubsetAndEmptyHexFS(t *testing.T) {
	if _, err := pubweb.LoadCatalogFromFS(fstest.MapFS{}); err == nil {
		t.Fatalf("expected error on empty HexFS, got nil")
	}

	minHex := ":040000000C9400005C\n:00000001FF\n"
	subFS := fstest.MapFS{
		"display.hex":     {Data: []byte(minHex)},
		"single/idle.hex": {Data: []byte(minHex)},
		"third/vco.hex":   {Data: []byte(minHex)},
		"ignored.txt":     {Data: []byte("not allowlisted")},
	}
	cat, err := pubweb.LoadCatalogFromFS(subFS)
	if err != nil {
		t.Fatalf("LoadCatalogFromFS(subFS): %v", err)
	}
	if len(cat.Entries) != 3 {
		t.Fatalf("expected 3 curated entries, got %d", len(cat.Entries))
	}
	if len(cat.Presets) != 1 || cat.Presets[0].ID != "all-idle" {
		t.Fatalf("expected only all-idle preset when subset loaded, got %+v", cat.Presets)
	}
}

func TestPubwebZeroHardwareDependencies(t *testing.T) {
	cmd := exec.Command(
		"go", "list",
		"-f", "{{if not .Standard}}{{.ImportPath}}{{end}}",
		"-deps", "../../cmd/pubweb", "../../pubwebhandler",
	)
	cmd.Env = append(cmd.Environ(), "GOWORK=off", "CGO_ENABLED=0")
	out, err := cmd.CombinedOutput()
	if err != nil {
		t.Fatalf("go list -deps failed: %v\n%s", err, string(out))
	}
	const modBase = "github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four"
	allowed := map[string]bool{
		modBase + "/internal/pubweb": true,
		modBase + "/cmd/pubweb":      true,
		modBase + "/pubwebhandler":   true,
	}
	for _, line := range strings.Split(strings.TrimSpace(string(out)), "\n") {
		pkg := strings.TrimSpace(line)
		if pkg == "" {
			continue
		}
		if !allowed[pkg] {
			t.Fatalf("pubweb unexpectedly depends on non-stdlib package %q", pkg)
		}
	}
}
