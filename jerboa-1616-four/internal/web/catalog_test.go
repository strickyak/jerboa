package web

import (
	"bytes"
	"encoding/json"
	"fmt"
	"io"
	"log"
	"net/http"
	"net/http/httptest"
	"strings"
	"sync"
	"testing"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/mux"
	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/updi"
)

func TestCatalogLoadsAndUniqueFingerprints(t *testing.T) {
	// Load purely from EmbeddedHexFS (workDir = "") to verify embedded binary standalone mode.
	cat, err := LoadCatalog("")
	if err != nil {
		t.Fatalf("LoadCatalog(\"\") failed: %v", err)
	}
	if len(cat.Entries) != 49 {
		t.Fatalf("expected 49 catalog entries (25 single + 12 root + 12 third), got %d", len(cat.Entries))
	}

	// Verify every catalog entry has a concise ShortTitle sized for the 1500x800 Canvas UI,
	// and validate Third-Generation octal mode metadata.
	seenTags := make(map[uint8]string)
	for _, e := range cat.Entries {
		st := strings.TrimSpace(e.ShortTitle)
		if st == "" {
			t.Fatalf("catalog entry %s has empty ShortTitle", e.ID)
		}
		if len(st) > 22 {
			t.Fatalf("catalog entry %s ShortTitle %q is too long (%d chars > 22)", e.ID, st, len(st))
		}
		if e.Generation == 3 {
			if e.ModuleTag == 0 {
				t.Fatalf("Third-Gen entry %s missing ModuleTag", e.ID)
			}
			if prev, dup := seenTags[e.ModuleTag]; dup {
				t.Fatalf("duplicate Third-Gen ModuleTag %d on %s and %s", e.ModuleTag, prev, e.ID)
			}
			seenTags[e.ModuleTag] = e.ID
			if _, ok := e.ModeByOctal(e.DefaultMode); !ok {
				t.Fatalf("Third-Gen entry %s DefaultMode %d not found in Modes", e.ID, e.DefaultMode)
			}
			for _, m := range e.Modes {
				if m.Octal < 1 || m.Octal > 7 {
					t.Fatalf("%s: invalid octal mode %d (mode 0 is reserved)", e.ID, m.Octal)
				}
				if wantLED := updi.FormatLEDSpec(m.Octal); m.LEDSpec != wantLED {
					t.Fatalf("%s mode %d: LEDSpec = %q, want %q", e.ID, m.Octal, m.LEDSpec, wantLED)
				}
				if strings.TrimSpace(m.Label) == "" || strings.TrimSpace(m.Title) == "" {
					t.Fatalf("%s mode %d: missing Label or Title", e.ID, m.Octal)
				}
			}
		}
	}

	// Verify every preset references valid catalog entries compatible with each target.
	for _, p := range cat.Presets {
		for _, tgt := range mux.AllTargets {
			fwID, ok := p.Targets[string(tgt)]
			if !ok {
				t.Fatalf("preset %s missing target %s", p.ID, tgt)
			}
			entry, exists := cat.Lookup(fwID)
			if !exists {
				t.Fatalf("preset %s references unknown firmware %q", p.ID, fwID)
			}
			if !entry.SupportsTarget(tgt) {
				t.Fatalf("preset %s assigns %s (role=%s) to incompatible target %s", p.ID, fwID, entry.Role, tgt)
			}
		}
	}

	// Verify blank 16 KiB Flash is detected as blank.
	blankFlash := make([]byte, updi.FlashSize)
	for i := range blankFlash {
		blankFlash[i] = 0xFF
	}
	if id, blank := cat.MatchFlashSample(blankFlash[:FlashSampleHeadBytes], nil); !blank || id != "" {
		t.Fatalf("blank flash matched (%q, blank=%v), want (\"\", true)", id, blank)
	}

	// Exhaustively test all 32 x 32 = 1,024 ordered pairs (fg flashed on top of bg
	// using page-level 64B ERWP without full chip erase) and ensure MatchFlashSample
	// uniquely identifies fg every single time!
	flashBuf := make([]byte, updi.FlashSize)
	for _, bg := range cat.Entries {
		for _, fg := range cat.Entries {
			for i := range flashBuf {
				flashBuf[i] = 0xFF
			}
			// Simulate previous larger/different image bg in Flash:
			copy(flashBuf, bg.paddedImg)
			// Simulate page-erased write of fg over bg (only pages 0..len(fg.paddedImg) overwritten):
			copy(flashBuf, fg.paddedImg)

			head := flashBuf[:FlashSampleHeadBytes]
			gotID, blank := cat.MatchFlashSample(head, func(off uint16, n int) ([]byte, error) {
				return flashBuf[off : int(off)+n], nil
			})
			if blank {
				t.Fatalf("fg=%s over bg=%s falsely reported blank", fg.ID, bg.ID)
			}
			if gotID != fg.ID {
				t.Fatalf("fg=%s flashed over bg=%s matched %q, want %q", fg.ID, bg.ID, gotID, fg.ID)
			}
		}
	}
}

// mockBoardDriver simulates two attached jerboa-1616-four boards with 16 KiB
// per-MCU Flash arrays so we can test the entire HTTP API end-to-end.
type mockBoardDriver struct {
	mu          sync.Mutex
	ports       []string
	boardIDs    map[string]string
	dSerials    map[string]string
	flashByPort map[string]map[mux.Target][]byte
	modeByPort  map[string]map[mux.Target]uint8
	identified  []string
}

func newMockBoardDriver(cat *Catalog) *mockBoardDriver {
	d := &mockBoardDriver{
		// Deliberately give mockUSB0 a HIGHER D-chip serial than mockUSB1 so tests verify
		// that /api/boards sorts left-to-right by D's serial number rather than port name!
		ports:    []string{"/dev/mockUSB0", "/dev/mockUSB1"},
		boardIDs: map[string]string{"/dev/mockUSB0": "J1616-EF8B02", "/dev/mockUSB1": "J1616-13B559"},
		dSerials: map[string]string{
			"/dev/mockUSB0": "3054304C493227FF1422",
			"/dev/mockUSB1": "3054304C493227931B41",
		},
		flashByPort: make(map[string]map[mux.Target][]byte),
		modeByPort:  make(map[string]map[mux.Target]uint8),
	}
	for _, p := range d.ports {
		d.flashByPort[p] = make(map[mux.Target][]byte)
		d.modeByPort[p] = make(map[mux.Target]uint8)
		for _, tgt := range mux.AllTargets {
			mem := make([]byte, updi.FlashSize)
			for i := range mem {
				mem[i] = 0xFF
			}
			d.flashByPort[p][tgt] = mem
		}
	}
	// Pre-populate board 0 like our live workbench board:
	// X,Y,Z = tritone_player.hex, T = mod3.hex, D = scope.hex.
	preload := map[mux.Target]string{
		mux.TargetX: "tritone_player.hex",
		mux.TargetY: "tritone_player.hex",
		mux.TargetZ: "tritone_player.hex",
		mux.TargetT: "mod3.hex",
		mux.TargetD: "scope.hex",
	}
	for tgt, fwID := range preload {
		e, _ := cat.Lookup(fwID)
		copy(d.flashByPort["/dev/mockUSB0"][tgt], e.paddedImg)
	}
	return d
}

func (m *mockBoardDriver) DiscoverPorts(pinned string) []DiscoveredPort {
	if pinned != "" {
		return []DiscoveredPort{{Port: pinned}}
	}
	out := make([]DiscoveredPort, 0, len(m.ports))
	for _, p := range m.ports {
		out = append(out, DiscoveredPort{Port: p})
	}
	return out
}

func (m *mockBoardDriver) ScanBoard(dp DiscoveredPort, baud uint, cat *Catalog) (BoardStatus, error) {
	m.mu.Lock()
	defer m.mu.Unlock()
	tMap, ok := m.flashByPort[dp.Port]
	if !ok {
		return BoardStatus{}, fmt.Errorf("no board at %s", dp.Port)
	}
	bs := BoardStatus{
		Port:    dp.Port,
		BoardID: m.boardIDs[dp.Port],
		Baud:    baud,
	}
	for idx, t := range mux.AllTargets {
		mem := tMap[t]
		fwID, blank := cat.MatchFlashSample(mem[:FlashSampleHeadBytes], func(off uint16, n int) ([]byte, error) {
			return mem[off : int(off)+n], nil
		})
		title := "Blank (Unprogrammed)"
		if !blank {
			if e, ok := cat.Lookup(fwID); ok {
				title = e.Title
			} else {
				title = "Custom"
			}
		}
		ser := fmt.Sprintf("0102030405060708090%d", idx)
		if t == mux.TargetD && m.dSerials[dp.Port] != "" {
			ser = m.dSerials[dp.Port]
		}
		bs.Targets = append(bs.Targets, TargetStatus{
			Target:             string(t),
			Role:               targetSlotRole(t),
			Label:              targetSlotLabel(t),
			Position:           targetSlotPosition(t),
			DeviceName:         "ATtiny1616",
			SiliconRev:         "B",
			SerialHex:          ser,
			Unlocked:           true,
			FlashBlank:         blank,
			DetectedFirmwareID: fwID,
			DetectedTitle:      title,
			DetectedMode:       m.modeByPort[dp.Port][t],
		})
	}
	return bs, nil
}

func (m *mockBoardDriver) ProgramTargets(portPath string, baud uint, cat *Catalog, items []ResolvedProgramItem) ([]ProgramTargetResult, error) {
	m.mu.Lock()
	defer m.mu.Unlock()
	tMap, ok := m.flashByPort[portPath]
	if !ok {
		return nil, fmt.Errorf("unknown port %s", portPath)
	}
	var results []ProgramTargetResult
	for _, it := range items {
		mem := tMap[it.Target]
		curID, blank := cat.MatchFlashSample(mem[:FlashSampleHeadBytes], func(off uint16, n int) ([]byte, error) {
			return mem[off : int(off)+n], nil
		})
		res := ProgramTargetResult{
			Target:             string(it.Target),
			FirmwareID:         it.Entry.ID,
			FirmwareShortTitle: it.Entry.ShortTitle,
			FirmwareTitle:      it.Entry.Title,
			Mode:               it.Mode,
			DurationMs:         12,
			Verified:           true,
		}
		if it.Mode != 0 {
			if ms, ok := it.Entry.ModeByOctal(it.Mode); ok {
				res.ModeLabel = ms.Label
				res.LEDSpec = ms.LEDSpec
			}
		}
		if it.Entry.Generation == 3 && !blank && curID == it.Entry.ID && it.Mode != 0 {
			// Mode-only UPDI switch @ 0x3800 without writing Flash!
			m.modeByPort[portPath][it.Target] = it.Mode
			res.ModeOnly = true
			res.Bytes = 0
		} else {
			padded := padToFlashPage(it.Image)
			copy(mem[it.BaseOffset:], padded)
			m.modeByPort[portPath][it.Target] = it.Mode
			res.Bytes = len(it.Image)
		}
		results = append(results, res)
	}
	return results, nil
}

func (m *mockBoardDriver) IdentifyLEDs(portPath string, baud uint, targets []mux.Target) error {
	m.mu.Lock()
	defer m.mu.Unlock()
	if _, ok := m.flashByPort[portPath]; !ok {
		return fmt.Errorf("unknown port %s", portPath)
	}
	var names []string
	for _, t := range targets {
		names = append(names, string(t))
	}
	m.identified = append(m.identified, portPath+":"+strings.Join(names, ","))
	return nil
}

func TestWebServerAPIEndToEnd(t *testing.T) {
	cat, err := LoadCatalog("")
	if err != nil {
		t.Fatalf("LoadCatalog: %v", err)
	}
	drv := newMockBoardDriver(cat)
	srv, err := NewServer(Config{
		Catalog: cat,
		Driver:  drv,
		Logger:  log.New(io.Discard, "", 0),
	})
	if err != nil {
		t.Fatalf("NewServer: %v", err)
	}
	ts := httptest.NewServer(srv.Handler())
	defer ts.Close()

	// 1. GET / and GET /canvas serve the 1500x800 Canvas web mode; GET /expert serves Expert web mode.
	for _, route := range []string{"/", "/canvas"} {
		res, err := http.Get(ts.URL + route)
		if err != nil {
			t.Fatalf("GET %s: %v", route, err)
		}
		htmlBytes, _ := io.ReadAll(res.Body)
		res.Body.Close()
		if res.StatusCode != http.StatusOK ||
			!bytes.Contains(htmlBytes, []byte("Scan USB")) ||
			!bytes.Contains(htmlBytes, []byte("Visit LEDs")) ||
			!bytes.Contains(htmlBytes, []byte(`width="1500"`)) ||
			!bytes.Contains(htmlBytes, []byte(`height="800"`)) {
			t.Fatalf("unexpected GET %s response: status=%d len=%d", route, res.StatusCode, len(htmlBytes))
		}
	}
	res, err := http.Get(ts.URL + "/expert")
	if err != nil {
		t.Fatalf("GET /expert: %v", err)
	}
	expertBytes, _ := io.ReadAll(res.Body)
	res.Body.Close()
	if res.StatusCode != http.StatusOK ||
		!bytes.Contains(expertBytes, []byte("EXPERT MODE")) ||
		!bytes.Contains(expertBytes, []byte("Canvas Mode")) {
		t.Fatalf("unexpected GET /expert response: status=%d len=%d", res.StatusCode, len(expertBytes))
	}

	// 2. GET /api/boards discovers both mock boards, orders them ascending by D serial
	//    (/dev/mockUSB1 with ...931B41 BEFORE /dev/mockUSB0 with ...FF1422), and populates ShortTitle.
	res, err = http.Get(ts.URL + "/api/boards")
	if err != nil {
		t.Fatalf("GET /api/boards: %v", err)
	}
	var boardsResp BoardsResponse
	if err := json.NewDecoder(res.Body).Decode(&boardsResp); err != nil {
		t.Fatalf("decode /api/boards: %v", err)
	}
	res.Body.Close()
	if len(boardsResp.Boards) != 2 {
		t.Fatalf("expected 2 boards, got %d", len(boardsResp.Boards))
	}
	if boardsResp.Boards[0].Port != "/dev/mockUSB1" || boardsResp.Boards[1].Port != "/dev/mockUSB0" {
		t.Fatalf("expected D-serial board order [mockUSB1, mockUSB0], got [%s (%s), %s (%s)]",
			boardsResp.Boards[0].Port, boardsResp.Boards[0].DSerialHex,
			boardsResp.Boards[1].Port, boardsResp.Boards[1].DSerialHex)
	}
	if !boardsResp.Boards[0].Targets[0].FlashBlank || boardsResp.Boards[0].Targets[0].DetectedShortTitle != "Blank" {
		t.Fatalf("Board 0 (mockUSB1) [X] expected blank flash, got %+v", boardsResp.Boards[0].Targets[0])
	}
	if boardsResp.Boards[1].Targets[3].DetectedFirmwareID != "mod3.hex" ||
		boardsResp.Boards[1].Targets[3].DetectedShortTitle != "mod3 (7-Mode)" {
		t.Fatalf("Board 1 (mockUSB0) [T] detected (%q, %q), want (mod3.hex, mod3 (7-Mode))",
			boardsResp.Boards[1].Targets[3].DetectedFirmwareID,
			boardsResp.Boards[1].Targets[3].DetectedShortTitle)
	}

	// 3. Reject incompatible target/role (e.g. flashing scope.hex onto voice channel X).
	badBody := `{"port":"/dev/mockUSB0","assignments":[{"target":"X","firmwareId":"scope.hex"}]}`
	res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(badBody))
	if err != nil {
		t.Fatalf("POST /api/program (bad role): %v", err)
	}
	res.Body.Close()
	if res.StatusCode != http.StatusBadRequest {
		t.Fatalf("expected 400 for scope.hex -> X, got %d", res.StatusCode)
	}

	// 4. Program smaller single-purpose firmware (single/vca_2q.hex, 640 B) over
	//    larger mod3.hex (3,398 B) on T, and verify subsequent /api/boards scan
	//    detects single/vca_2q.hex despite leftover pages!
	progBody := `{"port":"/dev/mockUSB0","assignments":[{"target":"T","firmwareId":"single/vca_2q.hex"},{"target":"D","firmwareId":"single/idle.hex"}]}`
	res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(progBody))
	if err != nil {
		t.Fatalf("POST /api/program: %v", err)
	}
	var progResp ProgramResponse
	if err := json.NewDecoder(res.Body).Decode(&progResp); err != nil {
		t.Fatalf("decode /api/program: %v", err)
	}
	res.Body.Close()
	if res.StatusCode != http.StatusOK || len(progResp.Results) != 2 || !progResp.Results[0].Verified {
		t.Fatalf("unexpected POST /api/program result: status=%d %+v", res.StatusCode, progResp)
	}

	res, err = http.Get(ts.URL + "/api/boards")
	if err != nil {
		t.Fatalf("GET /api/boards after program: %v", err)
	}
	_ = json.NewDecoder(res.Body).Decode(&boardsResp)
	res.Body.Close()
	if got := boardsResp.Boards[1].Targets[3].DetectedFirmwareID; got != "single/vca_2q.hex" {
		t.Fatalf("Board 1 (mockUSB0) [T] after overwrite detected %q, want single/vca_2q.hex", got)
	}
	if got := boardsResp.Boards[1].Targets[4].DetectedFirmwareID; got != "single/idle.hex" {
		t.Fatalf("Board 1 (mockUSB0) [D] after overwrite detected %q, want single/idle.hex", got)
	}

	// 5. POST /api/identify walks LEDs cleanly.
	idBody := `{"port":"/dev/mockUSB1","target":"ALL"}`
	res, err = http.Post(ts.URL+"/api/identify", "application/json", strings.NewReader(idBody))
	if err != nil {
		t.Fatalf("POST /api/identify: %v", err)
	}
	res.Body.Close()
	if res.StatusCode != http.StatusOK {
		t.Fatalf("expected 200 from /api/identify, got %d", res.StatusCode)
	}
	if len(drv.identified) != 1 || drv.identified[0] != "/dev/mockUSB1:X,Y,Z,T" {
		t.Fatalf("unexpected identified log: %+v", drv.identified)
	}

	// 6. Third-Generation VCO: flash + seed initial mode 6 (ry = LFO_SIN), then fast-switch
	//    via UPDI mailbox @ 0x3800 to mode 1 (g = TRI) with ModeOnly=true (0 Flash bytes),
	//    and reject unassigned octal mode 3.
	badModeBody := `{"port":"/dev/mockUSB1","assignments":[{"target":"X","firmwareId":"third/vco.hex","mode":3}]}`
	res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(badModeBody))
	if err != nil {
		t.Fatalf("POST /api/program (bad mode): %v", err)
	}
	res.Body.Close()
	if res.StatusCode != http.StatusBadRequest {
		t.Fatalf("expected 400 for unassigned VCO mode 3, got %d", res.StatusCode)
	}

	vcoFlashBody := `{"port":"/dev/mockUSB1","assignments":[{"target":"X","firmwareId":"third/vco.hex","mode":6}]}`
	res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(vcoFlashBody))
	if err != nil {
		t.Fatalf("POST /api/program (third/vco.hex mode 6): %v", err)
	}
	_ = json.NewDecoder(res.Body).Decode(&progResp)
	res.Body.Close()
	if res.StatusCode != http.StatusOK || progResp.Results[0].ModeOnly || progResp.Results[0].Bytes == 0 ||
		progResp.Results[0].Mode != 6 || progResp.Results[0].ModeLabel != "LFO_SIN" || progResp.Results[0].LEDSpec != "ry" {
		t.Fatalf("unexpected initial VCO flash result: %+v", progResp)
	}

	// Second request on same target switches mode 6 -> mode 1 without reflashing!
	vcoSwitchBody := `{"port":"/dev/mockUSB1","assignments":[{"target":"X","firmwareId":"third/vco.hex","mode":1}]}`
	res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(vcoSwitchBody))
	if err != nil {
		t.Fatalf("POST /api/program (third/vco.hex fast switch mode 1): %v", err)
	}
	_ = json.NewDecoder(res.Body).Decode(&progResp)
	res.Body.Close()
	if res.StatusCode != http.StatusOK || !progResp.Results[0].ModeOnly || progResp.Results[0].Bytes != 0 ||
		progResp.Results[0].Mode != 1 || progResp.Results[0].ModeLabel != "TRI" || progResp.Results[0].LEDSpec != "g" {
		t.Fatalf("expected ModeOnly=true fast UPDI switch to TRI [g], got %+v", progResp)
	}

	res, err = http.Get(ts.URL + "/api/boards")
	if err != nil {
		t.Fatalf("GET /api/boards after VCO mode switch: %v", err)
	}
	_ = json.NewDecoder(res.Body).Decode(&boardsResp)
	res.Body.Close()
	gotX := boardsResp.Boards[0].Targets[0]
	if gotX.DetectedFirmwareID != "third/vco.hex" || gotX.DetectedMode != 1 ||
		gotX.DetectedModeLabel != "TRI" || gotX.DetectedLEDSpec != "g" {
		t.Fatalf("Board 0 (mockUSB1) [X] after mode switch = %+v, want third/vco.hex mode 1 TRI [g]", gotX)
	}

	// 7. Third-Generation AMP: flash + seed mode 1 (g = ECHO), then fast-switch to mode 5 (rg = VCA2).
	filterFlashBody := `{"port":"/dev/mockUSB1","assignments":[{"target":"Y","firmwareId":"third/amp.hex","mode":1}]}`
	res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(filterFlashBody))
	if err != nil {
		t.Fatalf("POST /api/program (third/amp.hex mode 1): %v", err)
	}
	var filterFlashResp ProgramResponse
	_ = json.NewDecoder(res.Body).Decode(&filterFlashResp)
	res.Body.Close()
	if res.StatusCode != http.StatusOK || filterFlashResp.Results[0].ModeOnly ||
		filterFlashResp.Results[0].Mode != 1 || filterFlashResp.Results[0].ModeLabel != "ECHO" || filterFlashResp.Results[0].LEDSpec != "g" {
		t.Fatalf("unexpected initial AMP flash result: %+v", filterFlashResp)
	}

	filterSwitchBody := `{"port":"/dev/mockUSB1","assignments":[{"target":"Y","firmwareId":"third/amp.hex","mode":7}]}`
	res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(filterSwitchBody))
	if err != nil {
		t.Fatalf("POST /api/program (third/amp.hex fast switch mode 7): %v", err)
	}
	var filterSwitchResp ProgramResponse
	_ = json.NewDecoder(res.Body).Decode(&filterSwitchResp)
	res.Body.Close()
	if res.StatusCode != http.StatusOK || !filterSwitchResp.Results[0].ModeOnly || filterSwitchResp.Results[0].Bytes != 0 ||
		filterSwitchResp.Results[0].Mode != 7 || filterSwitchResp.Results[0].ModeLabel != "VCA4" || filterSwitchResp.Results[0].LEDSpec != "ryg" {
		t.Fatalf("expected ModeOnly=true fast UPDI switch to VCA4 [ryg], got %+v", filterSwitchResp)
	}

	// 8. Third-Generation MISC, QUANTIZER, ARPEGGIO, TUNE, HARMONICS, FM, and TRIANGLE: flash + seed + zero-flash fast mode switch.
	thirdChecks := []struct {
		target      string
		fwID        string
		initMode    uint8
		initLabel   string
		initLED     string
		switchMode  uint8
		switchLabel string
		switchLED   string
	}{
		{"Z", "third/misc.hex", 3, "HOLDE", "yg", 7, "RND_HOLD", "ryg"},
		{"T", "third/quantizer.hex", 3, "CHROM", "yg", 7, "MIN6/9", "ryg"},
		{"Z", "third/arpeggio.hex", 1, "MAJ_ARP", "g", 5, "EXT_MAJ", "rg"},
		{"T", "third/tune.hex", 2, "FREUDE", "y", 4, "NACHT", "r"},
		{"X", "third/harmonics.hex", 1, "ODD", "g", 4, "ALL", "r"},
		{"Y", "third/fm.hex", 1, "FM1:1", "g", 6, "BELL", "ry"},
		{"Z", "third/triangle.hex", 1, "880Hz", "g", 7, "0.21Hz", "ryg"},
		{"T", "third/combo.hex", 1, "TRI+E*+VCA", "g", 4, "RAND+BPF*", "r"},
		{"X", "third/vcf.hex", 1, "BPF", "g", 6, "LPF", "ry"},
		{"Y", "third/poisson.hex", 1, "P1/3", "g", 5, "WIND5", "rg"},
	}
	for _, tc := range thirdChecks {
		flashReq := fmt.Sprintf(`{"port":"/dev/mockUSB1","assignments":[{"target":%q,"firmwareId":%q,"mode":%d}]}`,
			tc.target, tc.fwID, tc.initMode)
		res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(flashReq))
		if err != nil {
			t.Fatalf("POST /api/program (%s mode %d): %v", tc.fwID, tc.initMode, err)
		}
		var fResp ProgramResponse
		_ = json.NewDecoder(res.Body).Decode(&fResp)
		res.Body.Close()
		if res.StatusCode != http.StatusOK || fResp.Results[0].ModeOnly || fResp.Results[0].Bytes == 0 ||
			fResp.Results[0].Mode != tc.initMode || fResp.Results[0].ModeLabel != tc.initLabel || fResp.Results[0].LEDSpec != tc.initLED {
			t.Fatalf("unexpected initial %s flash result: %+v", tc.fwID, fResp)
		}

		switchReq := fmt.Sprintf(`{"port":"/dev/mockUSB1","assignments":[{"target":%q,"firmwareId":%q,"mode":%d}]}`,
			tc.target, tc.fwID, tc.switchMode)
		res, err = http.Post(ts.URL+"/api/program", "application/json", strings.NewReader(switchReq))
		if err != nil {
			t.Fatalf("POST /api/program (%s fast switch mode %d): %v", tc.fwID, tc.switchMode, err)
		}
		var sResp ProgramResponse
		_ = json.NewDecoder(res.Body).Decode(&sResp)
		res.Body.Close()
		if res.StatusCode != http.StatusOK || !sResp.Results[0].ModeOnly || sResp.Results[0].Bytes != 0 ||
			sResp.Results[0].Mode != tc.switchMode || sResp.Results[0].ModeLabel != tc.switchLabel || sResp.Results[0].LEDSpec != tc.switchLED {
			t.Fatalf("expected ModeOnly=true fast UPDI switch on %s to %s [%s], got %+v",
				tc.fwID, tc.switchLabel, tc.switchLED, sResp)
		}
	}
}
