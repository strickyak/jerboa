package web

import (
	"crypto/sha256"
	_ "embed"
	"encoding/hex"
	"encoding/json"
	"errors"
	"fmt"
	"log"
	"net/http"
	"path/filepath"
	"sort"
	"strings"
	"sync"
	"time"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/mux"
	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/serial"
	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/updi"
)

//go:embed ui.html
var uiHTML []byte

//go:embed canvas.html
var canvasHTML []byte

// TargetStatus reports the live state of one ATtiny1616 slot (X, Y, Z, T, or D).
type TargetStatus struct {
	Target             string     `json:"target"`
	Role               TargetRole `json:"role"`
	Label              string     `json:"label"`
	Position           string     `json:"position"`
	DeviceName         string     `json:"deviceName,omitempty"`
	SiliconRev         string     `json:"siliconRev,omitempty"`
	SerialHex          string     `json:"serialHex,omitempty"`
	OscFreq            string     `json:"oscFreq,omitempty"`
	Unlocked           bool       `json:"unlocked"`
	FlashBlank         bool       `json:"flashBlank"`
	DetectedFirmwareID string     `json:"detectedFirmwareId"` // "" if blank or unknown custom image
	DetectedShortTitle string     `json:"detectedShortTitle,omitempty"`
	DetectedTitle      string     `json:"detectedTitle"`
	DetectedMode       uint8      `json:"detectedMode,omitempty"`      // Active octal mode 1..7 for Third-Gen modules
	DetectedModeLabel  string     `json:"detectedModeLabel,omitempty"` // Short mode label, e.g. "TRI", "LFO_SIN"
	DetectedLEDSpec    string     `json:"detectedLedSpec,omitempty"`   // "g", "y", "rg", "ry", ...
	Error              string     `json:"error,omitempty"`
}

// BoardStatus describes one discovered jerboa-1616-four board attached via USB.
type BoardStatus struct {
	Port        string         `json:"port"`               // Canonical OS port path (resolved symlink if possible)
	AliasPort   string         `json:"aliasPort"`          // Original discovery path (e.g. /dev/serial/by-id/...) if different
	BoardID     string         `json:"boardId"`            // Deterministic hardware ID derived from 5x ATtiny1616 serials
	DSerialHex  string         `json:"dSerialHex"`         // Factory 80-bit serial of Display MCU D (used for left-to-right board sort)
	Baud        uint           `json:"baud"`               // SerialUPDI baud rate (230400)
	ScanMs      int64          `json:"scanMs"`      // Total scan duration in milliseconds
	ScannedAt   string         `json:"scannedAt"`   // RFC3339 timestamp
	Targets     []TargetStatus `json:"targets"`     // Ordered X, Y, Z, T, D
}

// SkippedPort records a candidate serial port that did not respond as a jerboa-1616-four.
type SkippedPort struct {
	Port   string `json:"port"`
	Reason string `json:"reason"`
}

// BoardsResponse is returned by GET /api/boards.
type BoardsResponse struct {
	PinnedPort   string        `json:"pinnedPort,omitempty"`
	Boards       []BoardStatus `json:"boards"`
	SkippedPorts []SkippedPort `json:"skippedPorts,omitempty"`
}

// ProgramAssignment specifies one target MCU, the catalog firmware ID, and an
// optional Third-Generation octal mode (1..7).
type ProgramAssignment struct {
	Target     string `json:"target"`
	FirmwareID string `json:"firmwareId"`
	Mode       uint8  `json:"mode,omitempty"`
}

// ProgramRequest is sent to POST /api/program.
type ProgramRequest struct {
	Port        string              `json:"port"`
	Assignments []ProgramAssignment `json:"assignments"`
}

// ProgramTargetResult summarizes the outcome of flashing or fast-mode-switching one ATtiny1616 target.
type ProgramTargetResult struct {
	Target             string `json:"target"`
	FirmwareID         string `json:"firmwareId"`
	FirmwareShortTitle string `json:"firmwareShortTitle"`
	FirmwareTitle      string `json:"firmwareTitle"`
	Mode               uint8  `json:"mode,omitempty"`
	ModeLabel          string `json:"modeLabel,omitempty"`
	LEDSpec            string `json:"ledSpec,omitempty"`
	ModeOnly           bool   `json:"modeOnly,omitempty"`
	Bytes              int    `json:"bytes"`
	DurationMs         int64  `json:"durationMs"`
	Verified           bool   `json:"verified"`
	SerialHex          string `json:"serialHex,omitempty"`
	Error              string `json:"error,omitempty"`
}

// ProgramResponse is returned by POST /api/program.
type ProgramResponse struct {
	Port    string                `json:"port"`
	TotalMs int64                 `json:"totalMs"`
	Results []ProgramTargetResult `json:"results"`
}

// IdentifyRequest is sent to POST /api/identify.
type IdentifyRequest struct {
	Port   string `json:"port"`
	Target string `json:"target"` // "ALL" / "" for X,Y,Z,T, or a single channel "X","Y","Z","T"
}

// IdentifyResponse is returned by POST /api/identify.
type IdentifyResponse struct {
	OK         bool   `json:"ok"`
	Port       string `json:"port"`
	Targets    string `json:"targets"`
	DurationMs int64  `json:"durationMs"`
}

// HardwareDriver abstracts USB SerialUPDI board operations so HTTP handlers can
// be unit-tested deterministically without physical serial devices.
type HardwareDriver interface {
	DiscoverPorts(pinnedPort string) []DiscoveredPort
	ScanBoard(dp DiscoveredPort, baud uint, cat *Catalog) (BoardStatus, error)
	ProgramTargets(portPath string, baud uint, cat *Catalog, items []ResolvedProgramItem) ([]ProgramTargetResult, error)
	IdentifyLEDs(portPath string, baud uint, targets []mux.Target) error
}

// DiscoveredPort pairs a canonical port path with an optional symlink alias.
type DiscoveredPort struct {
	Port      string
	AliasPort string
}

// ResolvedProgramItem holds a validated firmware payload (and optional Third-Gen octal mode) ready to apply.
type ResolvedProgramItem struct {
	Target     mux.Target
	Entry      *FirmwareEntry
	Mode       uint8 // 1..7 for Generation == 3, 0 otherwise
	BaseOffset uint16
	Image      []byte
}

// Config configures the HTTP programmer server.
type Config struct {
	ListenAddr string
	PinnedPort string
	Baud       uint
	WorkDir    string
	Catalog    *Catalog
	Driver     HardwareDriver
	Logger     *log.Logger
}

// Server serves the jerboa-1616-four web programmer UI and REST API.
type Server struct {
	cfg     Config
	cat     *Catalog
	driver  HardwareDriver
	logger  *log.Logger
	mux     *http.ServeMux

	portMuGuard sync.Mutex
	portLocks   map[string]*sync.Mutex
}

// NewServer constructs a new web programmer Server.
func NewServer(cfg Config) (*Server, error) {
	if cfg.Baud == 0 {
		cfg.Baud = 230400
	}
	if cfg.Logger == nil {
		cfg.Logger = log.Default()
	}
	cat := cfg.Catalog
	if cat == nil {
		var err error
		cat, err = LoadCatalog(cfg.WorkDir)
		if err != nil {
			return nil, err
		}
	}
	drv := cfg.Driver
	if drv == nil {
		drv = &SerialUPDIDriver{}
	}

	s := &Server{
		cfg:       cfg,
		cat:       cat,
		driver:    drv,
		logger:    cfg.Logger,
		mux:       http.NewServeMux(),
		portLocks: make(map[string]*sync.Mutex),
	}
	s.routes()
	return s, nil
}

// Handler returns the HTTP handler for use with http.Server or httptest.
func (s *Server) Handler() http.Handler {
	return s.mux
}

// ListenAndServe starts serving HTTP requests on cfg.ListenAddr.
func (s *Server) ListenAndServe() error {
	addr := s.cfg.ListenAddr
	if addr == "" {
		addr = ":8080"
	}
	displayURL := addr
	if strings.HasPrefix(addr, ":") {
		displayURL = "http://localhost" + addr
	} else if !strings.HasPrefix(addr, "http://") && !strings.HasPrefix(addr, "https://") {
		displayURL = "http://" + addr
	}
	s.logger.Printf("jerboa web programmer listening on %s (Canvas: %s  |  Expert: %s/expert) — %d firmware images",
		addr, displayURL, strings.TrimRight(displayURL, "/"), len(s.cat.Entries))
	if s.cfg.PinnedPort != "" {
		s.logger.Printf("pinned serial port: %s @ %d 8E2", s.cfg.PinnedPort, s.cfg.Baud)
	}
	srv := &http.Server{
		Addr:              addr,
		Handler:           s.mux,
		ReadHeaderTimeout: 10 * time.Second,
	}
	return srv.ListenAndServe()
}

func (s *Server) portMutex(portPath string) *sync.Mutex {
	canon := canonicalPortPath(portPath)
	s.portMuGuard.Lock()
	defer s.portMuGuard.Unlock()
	m, ok := s.portLocks[canon]
	if !ok {
		m = &sync.Mutex{}
		s.portLocks[canon] = m
	}
	return m
}

func (s *Server) routes() {
	s.mux.HandleFunc("/", s.handleCanvas)
	s.mux.HandleFunc("/canvas", s.handleCanvas)
	s.mux.HandleFunc("/expert", s.handleExpert)
	s.mux.HandleFunc("/api/catalog", s.handleCatalog)
	s.mux.HandleFunc("/api/boards", s.handleBoards)
	s.mux.HandleFunc("/api/program", s.handleProgram)
	s.mux.HandleFunc("/api/identify", s.handleIdentify)
}

func (s *Server) handleCanvas(w http.ResponseWriter, r *http.Request) {
	if r.URL.Path != "/" && r.URL.Path != "/canvas" {
		http.NotFound(w, r)
		return
	}
	if r.Method != http.MethodGet && r.Method != http.MethodHead {
		writeJSONError(w, http.StatusMethodNotAllowed, "method not allowed")
		return
	}
	w.Header().Set("Content-Type", "text/html; charset=utf-8")
	w.Header().Set("Cache-Control", "no-cache")
	_, _ = w.Write(canvasHTML)
}

func (s *Server) handleExpert(w http.ResponseWriter, r *http.Request) {
	if r.URL.Path != "/expert" {
		http.NotFound(w, r)
		return
	}
	if r.Method != http.MethodGet && r.Method != http.MethodHead {
		writeJSONError(w, http.StatusMethodNotAllowed, "method not allowed")
		return
	}
	w.Header().Set("Content-Type", "text/html; charset=utf-8")
	w.Header().Set("Cache-Control", "no-cache")
	_, _ = w.Write(uiHTML)
}

func (s *Server) handleCatalog(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		writeJSONError(w, http.StatusMethodNotAllowed, "method not allowed")
		return
	}
	writeJSON(w, http.StatusOK, map[string]any{
		"entries": s.cat.Entries,
		"presets": s.cat.Presets,
	})
}

func (s *Server) handleBoards(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodGet {
		writeJSONError(w, http.StatusMethodNotAllowed, "method not allowed")
		return
	}

	ports := s.driver.DiscoverPorts(s.cfg.PinnedPort)
	resp := BoardsResponse{
		PinnedPort: s.cfg.PinnedPort,
		Boards:     make([]BoardStatus, 0, len(ports)),
	}
	if len(ports) == 0 {
		writeJSON(w, http.StatusOK, resp)
		return
	}

	type scanOutcome struct {
		idx   int
		board BoardStatus
		err   error
		port  string
	}
	outcomes := make([]scanOutcome, len(ports))
	var wg sync.WaitGroup
	for i, dp := range ports {
		wg.Add(1)
		go func(i int, dp DiscoveredPort) {
			defer wg.Done()
			mu := s.portMutex(dp.Port)
			mu.Lock()
			defer mu.Unlock()
			b, err := s.driver.ScanBoard(dp, s.cfg.Baud, s.cat)
			outcomes[i] = scanOutcome{idx: i, board: b, err: err, port: dp.Port}
		}(i, dp)
	}
	wg.Wait()

	for _, o := range outcomes {
		if o.err != nil {
			s.logger.Printf("scan %s skipped: %v", o.port, o.err)
			resp.SkippedPorts = append(resp.SkippedPorts, SkippedPort{
				Port:   o.port,
				Reason: o.err.Error(),
			})
			continue
		}
		if o.board.DSerialHex == "" {
			o.board.DSerialHex = extractBoardDSerial(o.board)
		} else {
			o.board.DSerialHex = strings.ToUpper(strings.TrimSpace(o.board.DSerialHex))
		}
		for ti := range o.board.Targets {
			ts := &o.board.Targets[ti]
			if ts.DetectedShortTitle == "" {
				ts.DetectedShortTitle = shortTitleForTarget(s.cat, *ts)
			}
			populateThirdGenModeFields(s.cat, ts)
		}
		resp.Boards = append(resp.Boards, o.board)
	}

	// Order boards left-to-right ascending by the factory 80-bit serial number
	// of each board's "D" ATtiny1616 chip (with deterministic fallback if D is unavailable).
	sort.Slice(resp.Boards, func(i, j int) bool {
		di := resp.Boards[i].DSerialHex
		dj := resp.Boards[j].DSerialHex
		if (di != "") != (dj != "") {
			return di != ""
		}
		if di != dj {
			return di < dj
		}
		if resp.Boards[i].BoardID != resp.Boards[j].BoardID {
			return resp.Boards[i].BoardID < resp.Boards[j].BoardID
		}
		return resp.Boards[i].Port < resp.Boards[j].Port
	})

	writeJSON(w, http.StatusOK, resp)
}

func (s *Server) handleProgram(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodPost {
		writeJSONError(w, http.StatusMethodNotAllowed, "method not allowed")
		return
	}

	var req ProgramRequest
	if err := json.NewDecoder(http.MaxBytesReader(w, r.Body, 1<<20)).Decode(&req); err != nil {
		writeJSONError(w, http.StatusBadRequest, fmt.Sprintf("invalid JSON request: %v", err))
		return
	}

	portPath := strings.TrimSpace(req.Port)
	if portPath == "" && s.cfg.PinnedPort != "" {
		portPath = canonicalPortPath(s.cfg.PinnedPort)
	}
	if portPath == "" {
		writeJSONError(w, http.StatusBadRequest, "missing serial port")
		return
	}
	if s.cfg.PinnedPort != "" && canonicalPortPath(portPath) != canonicalPortPath(s.cfg.PinnedPort) {
		writeJSONError(w, http.StatusBadRequest, fmt.Sprintf("server is pinned to port %s", s.cfg.PinnedPort))
		return
	}
	if len(req.Assignments) == 0 {
		writeJSONError(w, http.StatusBadRequest, "no target assignments provided")
		return
	}

	seenTargets := make(map[mux.Target]bool, len(req.Assignments))
	items := make([]ResolvedProgramItem, 0, len(req.Assignments))
	for _, a := range req.Assignments {
		tgt, err := mux.ParseTarget(a.Target)
		if err != nil || tgt == mux.TargetIdle {
			writeJSONError(w, http.StatusBadRequest, fmt.Sprintf("invalid MCU target %q", a.Target))
			return
		}
		if seenTargets[tgt] {
			writeJSONError(w, http.StatusBadRequest, fmt.Sprintf("duplicate target %s in request", tgt))
			return
		}
		seenTargets[tgt] = true

		baseOff, img, entry, err := s.cat.LoadImage(strings.TrimSpace(a.FirmwareID))
		if err != nil {
			writeJSONError(w, http.StatusBadRequest, err.Error())
			return
		}
		if !entry.SupportsTarget(tgt) {
			writeJSONError(w, http.StatusBadRequest,
				fmt.Sprintf("firmware %q (%s) is not compatible with target %s", entry.ID, entry.Role, tgt))
			return
		}
		var resolvedMode uint8
		if entry.Generation == 3 {
			resolvedMode = a.Mode
			if resolvedMode == 0 {
				resolvedMode = entry.DefaultMode
			}
			if _, ok := entry.ModeByOctal(resolvedMode); !ok {
				writeJSONError(w, http.StatusBadRequest,
					fmt.Sprintf("firmware %q does not support octal mode %d", entry.ID, resolvedMode))
				return
			}
		} else if a.Mode != 0 {
			writeJSONError(w, http.StatusBadRequest,
				fmt.Sprintf("firmware %q (generation %d) does not support UPDI mode selection", entry.ID, entry.Generation))
			return
		}

		items = append(items, ResolvedProgramItem{
			Target:     tgt,
			Entry:      entry,
			Mode:       resolvedMode,
			BaseOffset: baseOff,
			Image:      img,
		})
	}

	canonPort := canonicalPortPath(portPath)
	mu := s.portMutex(canonPort)
	mu.Lock()
	start := time.Now()
	results, err := s.driver.ProgramTargets(canonPort, s.cfg.Baud, s.cat, items)
	totalMs := time.Since(start).Milliseconds()
	mu.Unlock()

	if err != nil {
		s.logger.Printf("program %s failed after %dms: %v", canonPort, totalMs, err)
		writeJSON(w, http.StatusInternalServerError, map[string]any{
			"error":   err.Error(),
			"port":    canonPort,
			"totalMs": totalMs,
			"results": results,
		})
		return
	}

	for _, res := range results {
		if res.ModeOnly {
			s.logger.Printf("mode-switched %s [%s] -> %s mode %d (%s [%s]) via UPDI@0x3800 in %dms",
				canonPort, res.Target, res.FirmwareID, res.Mode, res.ModeLabel, res.LEDSpec, res.DurationMs)
		} else if res.Mode != 0 {
			s.logger.Printf("programmed %s [%s] <- %s mode %d (%s [%s], %d B, verified=%v) in %dms",
				canonPort, res.Target, res.FirmwareID, res.Mode, res.ModeLabel, res.LEDSpec, res.Bytes, res.Verified, res.DurationMs)
		} else {
			s.logger.Printf("programmed %s [%s] <- %s (%d B, verified=%v) in %dms",
				canonPort, res.Target, res.FirmwareID, res.Bytes, res.Verified, res.DurationMs)
		}
	}

	writeJSON(w, http.StatusOK, ProgramResponse{
		Port:    canonPort,
		TotalMs: totalMs,
		Results: results,
	})
}

func (s *Server) handleIdentify(w http.ResponseWriter, r *http.Request) {
	if r.Method != http.MethodPost {
		writeJSONError(w, http.StatusMethodNotAllowed, "method not allowed")
		return
	}

	var req IdentifyRequest
	if err := json.NewDecoder(http.MaxBytesReader(w, r.Body, 1<<16)).Decode(&req); err != nil {
		writeJSONError(w, http.StatusBadRequest, fmt.Sprintf("invalid JSON request: %v", err))
		return
	}

	portPath := strings.TrimSpace(req.Port)
	if portPath == "" && s.cfg.PinnedPort != "" {
		portPath = canonicalPortPath(s.cfg.PinnedPort)
	}
	if portPath == "" {
		writeJSONError(w, http.StatusBadRequest, "missing serial port")
		return
	}

	targetSpec := strings.TrimSpace(req.Target)
	if targetSpec == "" || strings.EqualFold(targetSpec, "ALL") {
		targetSpec = "X,Y,Z,T"
	}
	parsed, err := mux.ParseTargets(targetSpec)
	if err != nil {
		writeJSONError(w, http.StatusBadRequest, err.Error())
		return
	}
	var ledTargets []mux.Target
	var names []string
	for _, t := range parsed {
		if t == mux.TargetX || t == mux.TargetY || t == mux.TargetZ || t == mux.TargetT {
			ledTargets = append(ledTargets, t)
			names = append(names, string(t))
		}
	}
	if len(ledTargets) == 0 {
		writeJSONError(w, http.StatusBadRequest, "specify at least one voice channel with LEDs (X, Y, Z, or T)")
		return
	}

	canonPort := canonicalPortPath(portPath)
	mu := s.portMutex(canonPort)
	mu.Lock()
	start := time.Now()
	err = s.driver.IdentifyLEDs(canonPort, s.cfg.Baud, ledTargets)
	elapsed := time.Since(start).Milliseconds()
	mu.Unlock()

	if err != nil {
		writeJSONError(w, http.StatusInternalServerError, err.Error())
		return
	}
	s.logger.Printf("identified %s [%s] via UPDI LED walk in %dms", canonPort, strings.Join(names, ","), elapsed)
	writeJSON(w, http.StatusOK, IdentifyResponse{
		OK:         true,
		Port:       canonPort,
		Targets:    strings.Join(names, ","),
		DurationMs: elapsed,
	})
}

// ---------------------------------------------------------------------------
// Real Hardware Implementation (CH340K SerialUPDI + 74HC595 + 74HC4051)
// ---------------------------------------------------------------------------

// SerialUPDIDriver communicates with physical jerboa-1616-four boards over USB.
type SerialUPDIDriver struct{}

// DiscoverPorts returns deduplicated candidate serial ports, resolving symlinks
// to stable OS device paths (e.g. /dev/ttyUSB0, /dev/ttyUSB1) so multiple CH340K
// boards without USB serial numbers never collide on a single /dev/serial/by-id link.
func (d *SerialUPDIDriver) DiscoverPorts(pinnedPort string) []DiscoveredPort {
	if pinnedPort != "" {
		canon := canonicalPortPath(pinnedPort)
		alias := ""
		if canon != pinnedPort {
			alias = pinnedPort
		}
		return []DiscoveredPort{{Port: canon, AliasPort: alias}}
	}

	raw := serial.DiscoverPorts()
	seen := make(map[string]int, len(raw))
	var out []DiscoveredPort
	for _, p := range raw {
		canon := canonicalPortPath(p)
		alias := ""
		if canon != p {
			alias = p
		}
		if idx, exists := seen[canon]; exists {
			if out[idx].AliasPort == "" && alias != "" {
				out[idx].AliasPort = alias
			}
			continue
		}
		seen[canon] = len(out)
		out = append(out, DiscoveredPort{Port: canon, AliasPort: alias})
	}
	sort.Slice(out, func(i, j int) bool {
		return out[i].Port < out[j].Port
	})
	return out
}

// ScanBoard opens a serial port, verifies the CH340K 4.7k 1-wire loopback in
// TargetIdle, inspects all 5 ATtiny1616 MCUs (X, Y, Z, T, D), and fingerprints
// each MCU's active Flash image against cat.
func (d *SerialUPDIDriver) ScanBoard(dp DiscoveredPort, baud uint, cat *Catalog) (BoardStatus, error) {
	start := time.Now()
	bs := BoardStatus{
		Port:      dp.Port,
		AliasPort: dp.AliasPort,
		Baud:      baud,
		ScannedAt: start.UTC().Format(time.RFC3339),
		Targets:   make([]TargetStatus, 0, len(mux.AllTargets)),
	}

	opts := updi.DefaultSerialOptions(dp.Port, baud)
	port, err := serial.Open(opts)
	if err != nil {
		return bs, fmt.Errorf("open %s: %w", dp.Port, err)
	}
	sel := mux.NewSelector(port)
	client := updi.NewClient(port, baud)
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	if err := sel.Deselect(); err != nil {
		return bs, fmt.Errorf("mux idle: %w", err)
	}
	if err := client.CheckLoopback(); err != nil {
		return bs, fmt.Errorf("not a jerboa-1616-four SerialUPDI port (1-wire loopback failed: %w)", err)
	}

	var serialConcat strings.Builder
	validMCUs := 0

	for _, t := range mux.AllTargets {
		ts := TargetStatus{
			Target:   string(t),
			Role:     targetSlotRole(t),
			Label:    targetSlotLabel(t),
			Position: targetSlotPosition(t),
		}

		if err := sel.Select(t); err != nil {
			ts.Error = fmt.Sprintf("mux select: %v", err)
			bs.Targets = append(bs.Targets, ts)
			continue
		}

		if err := inspectAndFingerprintTarget(client, cat, &ts); err != nil {
			ts.Error = err.Error()
			ts.DetectedShortTitle = "UPDI Error"
		} else {
			validMCUs++
			if t == mux.TargetD && ts.SerialHex != "" {
				bs.DSerialHex = ts.SerialHex
			}
			serialConcat.WriteString(string(t))
			serialConcat.WriteString(":")
			serialConcat.WriteString(ts.SerialHex)
			serialConcat.WriteString(";")
		}
		bs.Targets = append(bs.Targets, ts)
	}

	if validMCUs == 0 {
		return bs, errors.New("loopback OK, but 0/5 ATtiny1616 targets responded")
	}

	sum := sha256.Sum256([]byte(serialConcat.String()))
	bs.BoardID = "J1616-" + strings.ToUpper(hex.EncodeToString(sum[:3]))
	bs.ScanMs = time.Since(start).Milliseconds()
	return bs, nil
}

func inspectAndFingerprintTarget(client *updi.Client, cat *Catalog, ts *TargetStatus) error {
	if _, err := client.InitSession(); err != nil {
		return err
	}
	if err := client.EnterNVMProg(); err != nil {
		return err
	}
	defer func() {
		_ = client.LeaveNVMProg()
	}()

	// Read DeviceID (3 B) + unique 80-bit SerialNum (10 B) from SIGROW 0x1100..0x110C.
	sigrow, err := client.ReadBytes(updi.AddrSIGROW, 13)
	if err != nil {
		return fmt.Errorf("read SIGROW: %w", err)
	}
	var devID [3]uint8
	copy(devID[:], sigrow[0:3])
	ts.DeviceName = updi.DecodeDeviceName(devID)
	if devID != updi.ATtiny1616Signature {
		return fmt.Errorf("unexpected MCU signature %02X %02X %02X (%s)", devID[0], devID[1], devID[2], ts.DeviceName)
	}
	ts.SerialHex = strings.ToUpper(hex.EncodeToString(sigrow[3:13]))

	if revID, err := client.LDS8(updi.AddrSYSCFGRevID); err == nil {
		if revID < 26 {
			ts.SiliconRev = fmt.Sprintf("%c", 'A'+revID)
		} else {
			ts.SiliconRev = fmt.Sprintf("0x%02X", revID)
		}
	}
	if fuseBytes, err := client.ReadBytes(updi.AddrFUSES, 11); err == nil {
		f := updi.ATtiny1616Fuses{
			OSCCFG:  fuseBytes[2],
			SYSCFG0: fuseBytes[5],
			LOCKBIT: fuseBytes[10],
		}
		ts.OscFreq = f.OscFreqDesc()
		ts.Unlocked = f.Unlocked()
	}

	head, err := client.ReadBytes(updi.AddrFLASH, FlashSampleHeadBytes)
	if err != nil {
		return fmt.Errorf("read flash sample: %w", err)
	}
	fwID, blank := cat.MatchFlashSample(head, func(tailOff uint16, length int) ([]byte, error) {
		return client.ReadBytes(updi.AddrFLASH+tailOff, length)
	})
	ts.FlashBlank = blank
	ts.DetectedFirmwareID = fwID
	if blank {
		ts.DetectedTitle = "Blank (Unprogrammed)"
	} else if fwID != "" {
		if entry, ok := cat.Lookup(fwID); ok {
			ts.DetectedTitle = entry.Title
			if entry.Generation == 3 {
				activeMode := entry.DefaultMode
				if mb, mbErr := client.ReadMailbox(); mbErr == nil && mb.ValidForTag(entry.ModuleTag) {
					if _, ok := entry.ModeByOctal(mb.ReqMode); ok {
						activeMode = mb.ReqMode
					} else if _, ok := entry.ModeByOctal(mb.CurMode); ok {
						activeMode = mb.CurMode
					}
				}
				ts.DetectedMode = activeMode
			}
		} else {
			ts.DetectedTitle = fwID
		}
	} else {
		ts.DetectedTitle = "Custom / Unknown Firmware"
	}
	ts.DetectedShortTitle = shortTitleForTarget(cat, *ts)
	populateThirdGenModeFields(cat, ts)
	return nil
}

// ProgramTargets flashes and verifies (or fast-switches Third-Gen mode via UPDI
// mailbox @ 0x3800 when the target already holds that Third-Gen binary) only
// the specified targets on portPath, leaving all other MCUs undisturbed.
func (d *SerialUPDIDriver) ProgramTargets(portPath string, baud uint, cat *Catalog, items []ResolvedProgramItem) ([]ProgramTargetResult, error) {
	opts := updi.DefaultSerialOptions(portPath, baud)
	port, err := serial.Open(opts)
	if err != nil {
		return nil, fmt.Errorf("open %s: %w", portPath, err)
	}
	sel := mux.NewSelector(port)
	client := updi.NewClient(port, baud)
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	results := make([]ProgramTargetResult, 0, len(items))
	for _, item := range items {
		tStart := time.Now()
		res := ProgramTargetResult{
			Target:             string(item.Target),
			FirmwareID:         item.Entry.ID,
			FirmwareShortTitle: item.Entry.ShortTitle,
			FirmwareTitle:      item.Entry.Title,
			Mode:               item.Mode,
			Bytes:              len(item.Image),
		}
		if item.Mode != 0 {
			if ms, ok := item.Entry.ModeByOctal(item.Mode); ok {
				res.ModeLabel = ms.Label
				res.LEDSpec = ms.LEDSpec
			}
		}

		err := programSingleTarget(sel, client, cat, item, &res)
		res.DurationMs = time.Since(tStart).Milliseconds()
		if err != nil {
			res.Error = err.Error()
			results = append(results, res)
			return results, fmt.Errorf("[%s] %w", item.Target, err)
		}
		results = append(results, res)
	}
	return results, nil
}

func programSingleTarget(sel *mux.Selector, client *updi.Client, cat *Catalog, item ResolvedProgramItem, res *ProgramTargetResult) error {
	if err := sel.Select(item.Target); err != nil {
		return fmt.Errorf("mux select: %w", err)
	}

	// Fast path 1: Zero-reset live UPDI poke @ 0x3800 if the target is already
	// running this exact Third-Generation module!
	if item.Entry.Generation == 3 && item.Mode != 0 {
		if _, err := client.InitSession(); err == nil {
			if st, stErr := client.LDCS(updi.ASI_SYS_STATUS); stErr == nil && (st&updi.SYS_STATUS_LOCKSTATUS) == 0 {
				if mb, rErr := client.ReadMailbox(); rErr == nil && mb.ValidForTag(item.Entry.ModuleTag) {
					// Also spot-check 32 bytes of .text in mapped Flash (0x8040..0x805F) to guarantee binary identity.
					const spotOff = 64
					const spotLen = 32
					if len(item.Entry.paddedImg) >= spotOff+spotLen {
						if spot, sErr := client.ReadBytes(updi.AddrFLASH+spotOff, spotLen); sErr == nil &&
							strings.EqualFold(hex.EncodeToString(spot), hex.EncodeToString(item.Entry.paddedImg[spotOff:spotOff+spotLen])) {
							if wErr := client.STS8(updi.AddrUPDIReqMode, item.Mode); wErr == nil {
								time.Sleep(2 * time.Millisecond)
								if mb2, rErr2 := client.ReadMailbox(); rErr2 == nil && mb2.ReqMode == 0 && mb2.CurMode == item.Mode {
									_ = client.STCS(updi.CS_CTRLB, (1<<updi.CTRLB_UPDIDIS_BIT)|(1<<updi.CTRLB_CCDETDIS_BIT))
									res.ModeOnly = true
									res.Bytes = 0
									res.Verified = true
									return nil
								}
							}
						}
					}
				}
			}
		}
	}

	if _, err := client.InitSession(); err != nil {
		return fmt.Errorf("init UPDI: %w", err)
	}
	if err := client.EnterNVMProg(); err != nil {
		return fmt.Errorf("enter NVMProg: %w", err)
	}

	sigrow, err := client.ReadBytes(updi.AddrSIGROW, 13)
	if err != nil {
		_ = client.LeaveNVMProg()
		return fmt.Errorf("read SIGROW: %w", err)
	}
	var sigArr [3]uint8
	copy(sigArr[:], sigrow[0:3])
	if sigArr != updi.ATtiny1616Signature {
		_ = client.LeaveNVMProg()
		return fmt.Errorf("unexpected MCU signature %02X %02X %02X", sigrow[0], sigrow[1], sigrow[2])
	}
	res.SerialHex = strings.ToUpper(hex.EncodeToString(sigrow[3:13]))

	// Fast path 2: Already inside NVMProg — if Flash already matches this Third-Gen
	// binary, skip WriteFlash completely and just seed 0x3800..0x3803!
	if item.Entry.Generation == 3 && item.Mode != 0 && cat != nil {
		if head, hErr := client.ReadBytes(updi.AddrFLASH, FlashSampleHeadBytes); hErr == nil {
			curID, blank := cat.MatchFlashSample(head, func(tailOff uint16, length int) ([]byte, error) {
				return client.ReadBytes(updi.AddrFLASH+tailOff, length)
			})
			if !blank && curID == item.Entry.ID {
				seedErr := client.SeedMailboxInNVMProg(item.Mode, item.Entry.ModuleTag)
				leaveErr := client.LeaveNVMProg()
				if seedErr != nil {
					return fmt.Errorf("seed UPDI mode mailbox: %w", seedErr)
				}
				if leaveErr != nil {
					return fmt.Errorf("leave NVMProg: %w", leaveErr)
				}
				res.ModeOnly = true
				res.Bytes = 0
				res.Verified = true
				return nil
			}
		}
	}

	writeErr := client.WriteFlash(item.BaseOffset, item.Image, true)
	var seedErr error
	if writeErr == nil && item.Entry.Generation == 3 && item.Mode != 0 {
		seedErr = client.SeedMailboxInNVMProg(item.Mode, item.Entry.ModuleTag)
	}
	leaveErr := client.LeaveNVMProg()
	if writeErr != nil {
		return fmt.Errorf("write/verify flash: %w", writeErr)
	}
	if seedErr != nil {
		return fmt.Errorf("seed UPDI mode mailbox: %w", seedErr)
	}
	if leaveErr != nil {
		return fmt.Errorf("leave NVMProg: %w", leaveErr)
	}
	res.Verified = true
	return nil
}

// IdentifyLEDs non-destructively walks R -> Y -> G -> L -> M LEDs across targets
// over UPDI volatile PORT registers without touching Flash.
func (d *SerialUPDIDriver) IdentifyLEDs(portPath string, baud uint, targets []mux.Target) error {
	opts := updi.DefaultSerialOptions(portPath, baud)
	port, err := serial.Open(opts)
	if err != nil {
		return fmt.Errorf("open %s: %w", portPath, err)
	}
	sel := mux.NewSelector(port)
	client := updi.NewClient(port, baud)
	defer func() {
		_ = sel.Deselect()
		_ = port.Close()
	}()

	const dwell = 85 * time.Millisecond
	steps := []struct {
		on                  bool
		r, y, g, wl, wm     bool
	}{
		{true, true, false, false, false, false},
		{true, false, true, false, false, false},
		{true, false, false, true, false, false},
		{true, false, false, false, true, false},
		{true, false, false, false, false, true},
		{false, false, false, false, false, false},
	}

	for _, t := range targets {
		if t == mux.TargetIdle || t == mux.TargetD {
			continue
		}
		if err := sel.Select(t); err != nil {
			return err
		}
		if _, err := client.InitSession(); err != nil {
			return err
		}
		if err := client.EnterNVMProg(); err != nil {
			return err
		}
		for _, st := range steps {
			if err := client.SetChannelLEDs(st.r, st.y, st.g, st.wl, st.wm); err != nil {
				_ = client.LeaveNVMProg()
				return err
			}
			if st.on {
				time.Sleep(dwell)
			}
		}
		if err := client.LeaveNVMProg(); err != nil {
			return err
		}
	}
	return nil
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

func canonicalPortPath(p string) string {
	p = strings.TrimSpace(p)
	if p == "" {
		return ""
	}
	if realPath, err := filepath.EvalSymlinks(p); err == nil && realPath != "" {
		return realPath
	}
	return p
}

func targetSlotRole(t mux.Target) TargetRole {
	if t == mux.TargetD {
		return RoleDisplay
	}
	return RoleVoice
}

func targetSlotLabel(t mux.Target) string {
	switch t {
	case mux.TargetX:
		return "Module X"
	case mux.TargetY:
		return "Module Y"
	case mux.TargetZ:
		return "Module Z"
	case mux.TargetT:
		return "Module T"
	case mux.TargetD:
		return "Display / Scope MCU D"
	default:
		return string(t)
	}
}

func targetSlotPosition(t mux.Target) string {
	switch t {
	case mux.TargetX:
		return "Top-Left Voice (U101)"
	case mux.TargetY:
		return "Top-Right Voice (U201)"
	case mux.TargetZ:
		return "Bottom-Left Voice (U301)"
	case mux.TargetT:
		return "Bottom-Right Voice (U401)"
	case mux.TargetD:
		return "Common Region OLED & SCOPE IN (U5)"
	default:
		return ""
	}
}

func extractBoardDSerial(b BoardStatus) string {
	for _, ts := range b.Targets {
		if ts.Target == string(mux.TargetD) && ts.SerialHex != "" {
			return strings.ToUpper(strings.TrimSpace(ts.SerialHex))
		}
	}
	return ""
}

func shortTitleForTarget(cat *Catalog, ts TargetStatus) string {
	if ts.Error != "" {
		return "UPDI Error"
	}
	if ts.FlashBlank {
		return "Blank"
	}
	if ts.DetectedFirmwareID != "" {
		if cat != nil {
			if entry, ok := cat.Lookup(ts.DetectedFirmwareID); ok && entry.ShortTitle != "" {
				return entry.ShortTitle
			}
		}
		return ts.DetectedFirmwareID
	}
	return "Custom"
}

func populateThirdGenModeFields(cat *Catalog, ts *TargetStatus) {
	if cat == nil || ts == nil || ts.DetectedFirmwareID == "" {
		return
	}
	entry, ok := cat.Lookup(ts.DetectedFirmwareID)
	if !ok || entry.Generation != 3 {
		return
	}
	if ts.DetectedMode == 0 {
		ts.DetectedMode = entry.DefaultMode
	}
	if ms, ok := entry.ModeByOctal(ts.DetectedMode); ok {
		if ts.DetectedModeLabel == "" {
			ts.DetectedModeLabel = ms.Label
		}
		if ts.DetectedLEDSpec == "" {
			ts.DetectedLEDSpec = ms.LEDSpec
		}
	}
}

func writeJSON(w http.ResponseWriter, status int, payload any) {
	w.Header().Set("Content-Type", "application/json; charset=utf-8")
	w.Header().Set("Cache-Control", "no-store")
	w.WriteHeader(status)
	enc := json.NewEncoder(w)
	enc.SetIndent("", "  ")
	_ = enc.Encode(payload)
}

func writeJSONError(w http.ResponseWriter, status int, msg string) {
	writeJSON(w, status, map[string]any{
		"error": msg,
	})
}
