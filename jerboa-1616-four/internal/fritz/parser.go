package fritz

import (
	"fmt"
	"image/color"
	"strconv"
	"strings"
	"unicode"

	"github.com/strickyak/jerboa2-attiny1616-mod-synth/jerboa-1616-four/internal/pubweb"
)

// RegionModule describes the firmware/mode assigned to one MCU region (X, Y, Z, T, or D).
type RegionModule struct {
	Region     string // "X", "Y", "Z", "T", or "D"
	RawSpec    string // Original string from user spec
	ModuleName string // Canonical short module name, e.g. "COMBO", "POISSON", "Display (5-Mode)"
	ModeLabel  string // Active Third-Gen mode label if applicable, e.g. "LFO:T+T*+S"
	OctalLEDs  uint8  // 3-bit octal LED mask: bit 2 (4) = Red, bit 1 (2) = Yellow, bit 0 (1) = Green
	LEDSpec    string // e.g. "ryg", "y", "g", or ""
}

// DisplayBadge returns the concise label rendered on the region's PCB badge.
func (rm RegionModule) DisplayBadge() string {
	if rm.ModeLabel != "" && rm.ModuleName != "" {
		return rm.ModuleName + " · " + rm.ModeLabel
	}
	if rm.ModuleName != "" {
		return rm.ModuleName
	}
	return rm.RawSpec
}

// EndpointRef identifies one logical terminal (and optional explicit 1-based post index) in a net.
type EndpointRef struct {
	TerminalID string // Canonical Terminal.ID from BoardLayout
	PinChoice  int    // 0 = auto-select physical post; 1..N = explicit 1-based post index within Terminal.Posts
}

// NetSpec represents one electrical patch net connecting 2 or more terminals.
type NetSpec struct {
	Index         int
	Endpoints     []EndpointRef
	ExplicitColor *color.NRGBA // Optional @color override
}

// PatchSpec is a parsed, validated Jerboa Fritzing patch diagram specification.
type PatchSpec struct {
	Title   string
	Modules map[string]RegionModule // Keyed by "X", "Y", "Z", "T", "D"
	Nets    []NetSpec
}

func normKey(s string) string {
	var b strings.Builder
	for _, r := range strings.ToLower(strings.TrimSpace(s)) {
		if unicode.IsSpace(r) {
			continue
		}
		b.WriteRune(r)
	}
	return b.String()
}

// ParsePatch parses a Jerboa Fritzing DSL specification against board.
func ParsePatch(input string, board *BoardLayout) (*PatchSpec, error) {
	if board == nil {
		board = DefaultBoard()
	}
	spec := &PatchSpec{
		Modules: make(map[string]RegionModule),
	}

	cleaned := stripCommentsAndOuterBraces(input)
	stmts := splitStatements(cleaned)

	catalog := pubweb.AllFirmwareSpecs()

	for _, rawStmt := range stmts {
		stmt := strings.TrimSpace(rawStmt)
		if stmt == "" {
			continue
		}

		eqIdx := indexOutsideQuotes(stmt, '=')
		if eqIdx < 0 {
			return nil, fmt.Errorf("expected '=' in statement %q", stmt)
		}

		lhs := strings.TrimSpace(stmt[:eqIdx])
		rhs := strings.TrimSpace(stmt[eqIdx+1:])
		lhsUpper := strings.ToUpper(lhs)

		if strings.EqualFold(lhs, "title") {
			val, err := unquoteFlexible(rhs)
			if err != nil {
				return nil, fmt.Errorf("title: %w", err)
			}
			spec.Title = val
			continue
		}

		if isRegionName(lhsUpper) {
			val, err := unquoteFlexible(rhs)
			if err != nil {
				return nil, fmt.Errorf("region %s: %w", lhsUpper, err)
			}
			spec.Modules[lhsUpper] = resolveRegionModule(lhsUpper, val, catalog)
			continue
		}

		// Otherwise, parse a chained net: Endpoint = Endpoint [= Endpoint ...] [@color]
		netStmt, explicitCol, err := extractTrailingColor(stmt)
		if err != nil {
			return nil, err
		}
		parts := splitOutsideQuotes(netStmt, '=')
		if len(parts) < 2 {
			return nil, fmt.Errorf("net %q must connect at least 2 terminals", stmt)
		}

		var endpoints []EndpointRef
		seenInNet := make(map[string]bool)
		for _, p := range parts {
			ep, err := parseEndpoint(p, board)
			if err != nil {
				return nil, fmt.Errorf("in net %q: %w", stmt, err)
			}
			dedupKey := fmt.Sprintf("%s#%d", ep.TerminalID, ep.PinChoice)
			if seenInNet[dedupKey] && ep.PinChoice != 0 {
				return nil, fmt.Errorf("in net %q: duplicate explicit post %s[%d]", stmt, ep.TerminalID, ep.PinChoice)
			}
			if ep.PinChoice == 0 && seenInNet[ep.TerminalID+"#0"] {
				// Ignore accidental duplicate mention of exact same auto-terminal in one chain
				continue
			}
			seenInNet[dedupKey] = true
			endpoints = append(endpoints, ep)
		}

		if len(endpoints) >= 2 {
			spec.Nets = append(spec.Nets, NetSpec{
				Index:         len(spec.Nets),
				Endpoints:     endpoints,
				ExplicitColor: explicitCol,
			})
		}
	}

	return spec, nil
}

func isRegionName(s string) bool {
	switch s {
	case "X", "Y", "Z", "T", "D":
		return true
	default:
		return false
	}
}

func parseEndpoint(raw string, board *BoardLayout) (EndpointRef, error) {
	s := strings.TrimSpace(raw)
	if s == "" {
		return EndpointRef{}, fmt.Errorf("empty endpoint")
	}

	pinChoice := 0
	if lb := strings.LastIndexByte(s, '['); lb > 0 && strings.HasSuffix(s, "]") {
		idxStr := strings.TrimSpace(s[lb+1 : len(s)-1])
		n, err := strconv.Atoi(idxStr)
		if err != nil || n < 1 {
			return EndpointRef{}, fmt.Errorf("invalid post index [%s] in %q", idxStr, raw)
		}
		pinChoice = n
		s = strings.TrimSpace(s[:lb])
	}

	key := normKey(s)
	canonID, ok := board.Aliases[key]
	if !ok {
		// Also try replacing underscores with hyphens inside parentheses: e.g. A(scope_in) -> a(scope-in)
		alt := strings.ReplaceAll(key, "_", "-")
		canonID, ok = board.Aliases[alt]
	}
	if !ok {
		return EndpointRef{}, fmt.Errorf("unknown patch pin %q (examples: F(X), A(Y), C(Z), +5V, 0V, A(scope-in), L(audio-in), L(tie1))", raw)
	}

	term := board.Terminals[canonID]
	if pinChoice > len(term.Posts) {
		return EndpointRef{}, fmt.Errorf("terminal %s has only %d physical posts (requested [%d])",
			canonID, len(term.Posts), pinChoice)
	}

	return EndpointRef{
		TerminalID: canonID,
		PinChoice:  pinChoice,
	}, nil
}

func resolveRegionModule(region, val string, catalog []pubweb.FirmwareEntry) RegionModule {
	val = strings.TrimSpace(val)
	rm := RegionModule{
		Region:  region,
		RawSpec: val,
	}
	if val == "" {
		return rm
	}

	// Check for optional trailing [ryg] LED tag override in custom strings.
	var explicitLED string
	cleanVal := val
	if lb := strings.LastIndexByte(val, '['); lb > 0 && strings.HasSuffix(val, "]") {
		tag := strings.ToLower(strings.TrimSpace(val[lb+1 : len(val)-1]))
		if mask := parseLEDSpecMask(tag); mask > 0 {
			explicitLED = tag
			rm.OctalLEDs = mask
			rm.LEDSpec = tag
			cleanVal = strings.TrimSpace(val[:lb])
		}
	}

	// Normalize separators like "COMBO · LFO:T+T*+S", "COMBO / LFO:T+T*+S", "COMBO LFO:T+T*+S"
	normClean := strings.ReplaceAll(cleanVal, "·", " ")
	fields := strings.Fields(normClean)

	// 1. Exact "<ModuleShortTitle> <ModeLabel>" or "<ID> <ModeLabel>" match on Third-Gen entries:
	if len(fields) >= 2 {
		modToken := fields[0]
		modeToken := strings.Join(fields[1:], " ")
		for _, e := range catalog {
			if strings.EqualFold(e.ShortTitle, modToken) ||
				strings.EqualFold(e.ID, modToken) ||
				strings.EqualFold(strings.TrimPrefix(strings.TrimSuffix(e.ID, ".hex"), "third/"), modToken) {
				for _, m := range e.Modes {
					if strings.EqualFold(m.Label, modeToken) {
						rm.ModuleName = e.ShortTitle
						rm.ModeLabel = m.Label
						if explicitLED == "" {
							rm.OctalLEDs = m.Octal
							rm.LEDSpec = m.LEDSpec
						}
						return rm
					}
				}
			}
		}
	}

	// 2. Direct match on firmware ID or ShortTitle (e.g. "COMBO", "display.hex", "Display (5-Mode)", "IDLE"):
	for _, e := range catalog {
		baseID := strings.TrimSuffix(e.ID, ".hex")
		baseName := baseID
		if slash := strings.LastIndexByte(baseName, '/'); slash >= 0 {
			baseName = baseName[slash+1:]
		}
		if strings.EqualFold(e.ID, cleanVal) ||
			strings.EqualFold(e.ShortTitle, cleanVal) ||
			strings.EqualFold(baseID, cleanVal) ||
			strings.EqualFold(baseName, cleanVal) {
			rm.ModuleName = e.ShortTitle
			if e.Generation == 3 && len(e.Modes) > 0 {
				for _, m := range e.Modes {
					if m.Octal == e.DefaultMode {
						rm.ModeLabel = m.Label
						if explicitLED == "" {
							rm.OctalLEDs = m.Octal
							rm.LEDSpec = m.LEDSpec
						}
						break
					}
				}
			} else if e.SingleMode && e.ID != "single/idle.hex" && explicitLED == "" {
				// Second-generation single/*.hex modules light steady Green LED by default!
				rm.OctalLEDs = 1
				rm.LEDSpec = "g"
			}
			return rm
		}
	}

	// 3. Unique Third-Gen ModeLabel alone (e.g. "LFO:T+T*+S", "SIN+E*+VCA", "WIND5", "RND_HOLD", "BPF"):
	var matches []struct {
		entry pubweb.FirmwareEntry
		mode  pubweb.ModeSpec
	}
	for _, e := range catalog {
		for _, m := range e.Modes {
			if strings.EqualFold(m.Label, cleanVal) {
				matches = append(matches, struct {
					entry pubweb.FirmwareEntry
					mode  pubweb.ModeSpec
				}{e, m})
			}
		}
	}
	if len(matches) == 1 {
		rm.ModuleName = matches[0].entry.ShortTitle
		rm.ModeLabel = matches[0].mode.Label
		if explicitLED == "" {
			rm.OctalLEDs = matches[0].mode.Octal
			rm.LEDSpec = matches[0].mode.LEDSpec
		}
		return rm
	}

	// 4. Fallback: preserve user's custom label verbatim.
	rm.ModuleName = cleanVal
	return rm
}

func parseLEDSpecMask(spec string) uint8 {
	if spec == "" {
		return 0
	}
	var mask uint8
	for _, r := range spec {
		switch r {
		case 'r':
			mask |= 4
		case 'y':
			mask |= 2
		case 'g':
			mask |= 1
		default:
			return 0
		}
	}
	return mask
}

func extractTrailingColor(stmt string) (string, *color.NRGBA, error) {
	atIdx := -1
	inQuote := rune(0)
	for i, r := range stmt {
		if inQuote != 0 {
			if r == inQuote {
				inQuote = 0
			}
			continue
		}
		if r == '"' || r == '\'' {
			inQuote = r
			continue
		}
		if r == '@' {
			atIdx = i
		}
	}
	if atIdx < 0 {
		return stmt, nil, nil
	}
	colSpec := strings.TrimSpace(stmt[atIdx+1:])
	rest := strings.TrimSpace(stmt[:atIdx])
	c, err := ParseWireColor(colSpec)
	if err != nil {
		return "", nil, err
	}
	return rest, &c, nil
}

// ParseWireColor parses a named Fritzing wire color or #RRGGBB hex string.
func ParseWireColor(spec string) (color.NRGBA, error) {
	s := strings.ToLower(strings.TrimSpace(spec))
	named := map[string]color.NRGBA{
		"red":     {255, 59, 48, 255},
		"yellow":  {255, 214, 10, 255},
		"gold":    {255, 196, 0, 255},
		"cyan":    {0, 229, 255, 255},
		"orange":  {255, 123, 0, 255},
		"green":   {50, 215, 75, 255},
		"lime":    {140, 240, 40, 255},
		"magenta": {255, 45, 149, 255},
		"pink":    {255, 100, 180, 255},
		"blue":    {47, 129, 247, 255},
		"purple":  {191, 90, 242, 255},
		"violet":  {191, 90, 242, 255},
		"mint":    {100, 230, 195, 255},
		"white":   {242, 246, 252, 255},
	}
	if c, ok := named[s]; ok {
		return c, nil
	}
	if strings.HasPrefix(s, "#") && len(s) == 7 {
		v, err := strconv.ParseUint(s[1:], 16, 32)
		if err == nil {
			return color.NRGBA{
				R: uint8((v >> 16) & 0xFF),
				G: uint8((v >> 8) & 0xFF),
				B: uint8(v & 0xFF),
				A: 255,
			}, nil
		}
	}
	return color.NRGBA{}, fmt.Errorf("unknown wire color %q (use @red, @yellow, @cyan, @orange, @green, @magenta, @blue, @purple, @white, or @#rrggbb)", spec)
}

func stripCommentsAndOuterBraces(input string) string {
	var b strings.Builder
	lines := strings.Split(input, "\n")
	for _, line := range lines {
		inQuote := rune(0)
		escaped := false
		for i := 0; i < len(line); i++ {
			ch := rune(line[i])
			if escaped {
				b.WriteByte(line[i])
				escaped = false
				continue
			}
			if inQuote != 0 {
				if ch == '\\' {
					escaped = true
				} else if ch == inQuote {
					inQuote = 0
				}
				b.WriteByte(line[i])
				continue
			}
			if ch == '"' || ch == '\'' {
				inQuote = ch
				b.WriteByte(line[i])
				continue
			}
			if ch == '#' {
				break
			}
			if ch == '/' && i+1 < len(line) && line[i+1] == '/' {
				break
			}
			b.WriteByte(line[i])
		}
		b.WriteByte('\n')
	}

	s := strings.TrimSpace(b.String())
	if strings.HasPrefix(s, "{") && strings.HasSuffix(s, "}") {
		s = strings.TrimSpace(s[1 : len(s)-1])
	}
	return s
}

func splitStatements(s string) []string {
	var out []string
	var cur strings.Builder
	inQuote := rune(0)
	escaped := false

	for i := 0; i < len(s); i++ {
		ch := rune(s[i])
		if escaped {
			cur.WriteByte(s[i])
			escaped = false
			continue
		}
		if inQuote != 0 {
			if ch == '\\' {
				escaped = true
			} else if ch == inQuote {
				inQuote = 0
			}
			cur.WriteByte(s[i])
			continue
		}
		if ch == '"' || ch == '\'' {
			inQuote = ch
			cur.WriteByte(s[i])
			continue
		}
		if ch == ';' || ch == '\n' {
			out = append(out, cur.String())
			cur.Reset()
			continue
		}
		cur.WriteByte(s[i])
	}
	if cur.Len() > 0 {
		out = append(out, cur.String())
	}
	return out
}

func indexOutsideQuotes(s string, target byte) int {
	inQuote := rune(0)
	escaped := false
	for i := 0; i < len(s); i++ {
		ch := rune(s[i])
		if escaped {
			escaped = false
			continue
		}
		if inQuote != 0 {
			if ch == '\\' {
				escaped = true
			} else if ch == inQuote {
				inQuote = 0
			}
			continue
		}
		if ch == '"' || ch == '\'' {
			inQuote = ch
			continue
		}
		if s[i] == target {
			return i
		}
	}
	return -1
}

func splitOutsideQuotes(s string, sep byte) []string {
	var out []string
	var cur strings.Builder
	inQuote := rune(0)
	escaped := false
	for i := 0; i < len(s); i++ {
		ch := rune(s[i])
		if escaped {
			cur.WriteByte(s[i])
			escaped = false
			continue
		}
		if inQuote != 0 {
			if ch == '\\' {
				escaped = true
			} else if ch == inQuote {
				inQuote = 0
			}
			cur.WriteByte(s[i])
			continue
		}
		if ch == '"' || ch == '\'' {
			inQuote = ch
			cur.WriteByte(s[i])
			continue
		}
		if s[i] == sep {
			out = append(out, cur.String())
			cur.Reset()
			continue
		}
		cur.WriteByte(s[i])
	}
	out = append(out, cur.String())
	return out
}

func unquoteFlexible(s string) (string, error) {
	s = strings.TrimSpace(s)
	if len(s) >= 2 {
		if (s[0] == '"' && s[len(s)-1] == '"') || (s[0] == '\'' && s[len(s)-1] == '\'') {
			if s[0] == '"' {
				if u, err := strconv.Unquote(s); err == nil {
					return strings.TrimSpace(u), nil
				}
			}
			return strings.TrimSpace(s[1 : len(s)-1]), nil
		}
	}
	return s, nil
}
