package fritz

import (
	"fmt"
	"image/color"
	"math"
	"sort"
)

// WireSegment represents one physical female-to-female DuPont jumper wire
// connecting two distinct 0.1" male posts on the board.
type WireSegment struct {
	NetIndex int
	FromTerm string
	ToTerm   string
	FromPost Post
	ToPost   Post
	Color    color.NRGBA
	// Cubic Bezier control points in image pixels:
	P0, C1, C2, P3 [2]float64
}

// RoutedPatch contains all resolved physical wires, active posts, and active headers
// ready for image rendering.
type RoutedPatch struct {
	Spec          *PatchSpec
	Board         *BoardLayout
	Wires         []WireSegment
	ActiveHeaders map[string]bool // HeaderRef -> true if >= 1 post is patched
	ActivePosts   map[int]color.NRGBA // GlobalIdx -> wire color
	ActiveTerms   map[string]color.NRGBA // Terminal.ID -> wire color
}

var defaultSignalPalette = []color.NRGBA{
	{255, 214, 10, 255},  // Gold Yellow
	{0, 229, 255, 255},   // Electric Cyan
	{255, 123, 0, 255},   // Tangerine Orange
	{50, 215, 75, 255},   // Lime Green
	{255, 45, 149, 255},  // Hot Magenta
	{191, 90, 242, 255},  // Vivid Violet
	{100, 230, 195, 255}, // Spring Mint
}

var (
	colorPower5V  = color.NRGBA{255, 59, 48, 255}  // Bright Red
	colorGround0V = color.NRGBA{47, 129, 247, 255} // Bright Royal Blue
)

// RoutePatch assigns every net in spec to physical, non-overlapping male header
// posts and computes smooth Fritzing cubic Bezier wire paths.
func RoutePatch(spec *PatchSpec, board *BoardLayout) (*RoutedPatch, error) {
	if board == nil {
		board = DefaultBoard()
	}
	rp := &RoutedPatch{
		Spec:          spec,
		Board:         board,
		ActiveHeaders: make(map[string]bool),
		ActivePosts:   make(map[int]color.NRGBA),
		ActiveTerms:   make(map[string]color.NRGBA),
	}

	usedPost := make(map[int]bool)

	// Pre-reserve any explicitly requested [pin] posts first so auto-allocation
	// never steals an explicitly pinned post from a later net.
	type explicitKey struct {
		netIdx int
		epIdx  int
	}
	explicitPosts := make(map[explicitKey]Post)
	for ni, net := range spec.Nets {
		for ei, ep := range net.Endpoints {
			if ep.PinChoice > 0 {
				term := board.Terminals[ep.TerminalID]
				p := term.Posts[ep.PinChoice-1]
				if usedPost[p.GlobalIdx] {
					return nil, fmt.Errorf("physical post %s[%d] (%s pin %d) is used more than once",
						ep.TerminalID, ep.PinChoice, p.HeaderRef, p.PinNum)
				}
				usedPost[p.GlobalIdx] = true
				explicitPosts[explicitKey{ni, ei}] = p
			}
		}
	}

	sigColorIdx := 0

	for ni, net := range spec.Nets {
		wireCol := chooseNetColor(net, board, &sigColorIdx)

		// Build working list of nodes for this net.
		type netNode struct {
			ep         EndpointRef
			origEpIdx  int
			term       *Terminal
			pinnedPost *Post
			capAvail   int
			cx, cy     float64
		}

		nodes := make([]netNode, 0, len(net.Endpoints)+1)
		totalCap := 0
		for ei, ep := range net.Endpoints {
			term := board.Terminals[ep.TerminalID]
			var pinned *Post
			capAvail := 0
			if ep.PinChoice > 0 {
				p := explicitPosts[explicitKey{ni, ei}]
				pinned = &p
				capAvail = 1
			} else {
				for _, p := range term.Posts {
					if !usedPost[p.GlobalIdx] {
						capAvail++
					}
				}
			}
			if capAvail == 0 {
				return nil, fmt.Errorf("net %d: terminal %s has no free physical posts remaining (all %d posts already patched)",
					ni+1, term.ID, len(term.Posts))
			}
			cx, cy := terminalCentroidPx(term, pinned)
			nodes = append(nodes, netNode{
				ep:         ep,
				origEpIdx:  ei,
				term:       term,
				pinnedPost: pinned,
				capAvail:   capAvail,
				cx:         cx,
				cy:         cy,
			})
			totalCap += capAvail
		}

		// A spanning tree of k nodes requires sum(degrees) = 2*(k-1).
		// If total free posts < 2*(k-1), automatically insert an unused 4-pin TIE strip!
		for len(nodes) >= 3 && totalCap < 2*(len(nodes)-1) {
			tieTerm := findFreeTieStrip(board, usedPost, rp.ActiveTerms)
			if tieTerm == nil {
				return nil, fmt.Errorf("net %d requires more physical posts than available and all TIE strips are occupied", ni+1)
			}
			freeTie := 0
			for _, p := range tieTerm.Posts {
				if !usedPost[p.GlobalIdx] {
					freeTie++
				}
			}
			cx, cy := terminalCentroidPx(tieTerm, nil)
			nodes = append(nodes, netNode{
				ep:        EndpointRef{TerminalID: tieTerm.ID},
				origEpIdx: -1,
				term:      tieTerm,
				capAvail:  freeTie,
				cx:        cx,
				cy:        cy,
			})
			totalCap += freeTie
		}

		// Build degree-constrained Minimum Spanning Tree across `nodes`.
		type candidateEdge struct {
			u, v int
			dist float64
		}
		var cand []candidateEdge
		for i := 0; i < len(nodes); i++ {
			for j := i + 1; j < len(nodes); j++ {
				d := math.Hypot(nodes[i].cx-nodes[j].cx, nodes[i].cy-nodes[j].cy)
				// Slight preference toward multi-post hubs (SCOPE IN / TIE / +5V / 0V)
				// so pass-through taps look natural.
				if len(nodes[i].term.Posts) >= 4 || len(nodes[j].term.Posts) >= 4 {
					d *= 0.96
				}
				cand = append(cand, candidateEdge{u: i, v: j, dist: d})
			}
		}
		sort.Slice(cand, func(i, j int) bool {
			return cand[i].dist < cand[j].dist
		})

		parent := make([]int, len(nodes))
		compRemCap := make([]int, len(nodes))
		for i := range parent {
			parent[i] = i
			compRemCap[i] = nodes[i].capAvail
		}
		numComps := len(nodes)
		var findRoot func(int) int
		findRoot = func(x int) int {
			for parent[x] != x {
				parent[x] = parent[parent[x]]
				x = parent[x]
			}
			return x
		}

		deg := make([]int, len(nodes))
		var treeEdges [][2]int
		for _, e := range cand {
			if deg[e.u] >= nodes[e.u].capAvail || deg[e.v] >= nodes[e.v].capAvail {
				continue
			}
			ru, rv := findRoot(e.u), findRoot(e.v)
			if ru == rv {
				continue
			}
			// Never isolate a merged component with 0 remaining capacity while other components remain!
			if numComps > 2 && compRemCap[ru]+compRemCap[rv] < 3 {
				continue
			}
			parent[ru] = rv
			compRemCap[rv] = compRemCap[ru] + compRemCap[rv] - 2
			numComps--
			deg[e.u]++
			deg[e.v]++
			treeEdges = append(treeEdges, [2]int{e.u, e.v})
			if len(treeEdges) == len(nodes)-1 {
				break
			}
		}
		if len(treeEdges) != len(nodes)-1 {
			return nil, fmt.Errorf("net %d: unable to build valid physical pin spanning tree", ni+1)
		}

		// Assign concrete physical posts for each jumper wire edge in treeEdges.
		pinnedUsed := make([]bool, len(nodes))
		for _, te := range treeEdges {
			uIdx, vIdx := te[0], te[1]
			nu, nv := nodes[uIdx], nodes[vIdx]

			uCands := availableNodePosts(nu.term, nu.pinnedPost, pinnedUsed[uIdx], usedPost)
			vCands := availableNodePosts(nv.term, nv.pinnedPost, pinnedUsed[vIdx], usedPost)
			if len(uCands) == 0 || len(vCands) == 0 {
				return nil, fmt.Errorf("net %d: exhausted physical posts between %s and %s",
					ni+1, nu.term.ID, nv.term.ID)
			}

			bestU, bestV := uCands[0], vCands[0]
			bestScore := math.MaxFloat64
			for _, pu := range uCands {
				for _, pv := range vCands {
					if pu.GlobalIdx == pv.GlobalIdx {
						continue
					}
					d := math.Hypot(pu.XPx-pv.XPx, pu.YPx-pv.YPx)
					if d < bestScore {
						bestScore = d
						bestU = pu
						bestV = pv
					}
				}
			}

			usedPost[bestU.GlobalIdx] = true
			usedPost[bestV.GlobalIdx] = true
			if nu.pinnedPost != nil {
				pinnedUsed[uIdx] = true
			}
			if nv.pinnedPost != nil {
				pinnedUsed[vIdx] = true
			}

			rp.ActiveHeaders[bestU.HeaderRef] = true
			rp.ActiveHeaders[bestV.HeaderRef] = true
			rp.ActivePosts[bestU.GlobalIdx] = wireCol
			rp.ActivePosts[bestV.GlobalIdx] = wireCol
			rp.ActiveTerms[nu.term.ID] = wireCol
			rp.ActiveTerms[nv.term.ID] = wireCol

			p0, c1, c2, p3 := computeWireBezier(bestU, bestV, len(rp.Wires))
			rp.Wires = append(rp.Wires, WireSegment{
				NetIndex: ni,
				FromTerm: nu.term.ID,
				ToTerm:   nv.term.ID,
				FromPost: bestU,
				ToPost:   bestV,
				Color:    wireCol,
				P0:       p0,
				C1:       c1,
				C2:       c2,
				P3:       p3,
			})
		}
	}

	return rp, nil
}

func chooseNetColor(net NetSpec, board *BoardLayout, sigColorIdx *int) color.NRGBA {
	if net.ExplicitColor != nil {
		return *net.ExplicitColor
	}
	has5V := false
	has0V := false
	for _, ep := range net.Endpoints {
		t := board.Terminals[ep.TerminalID]
		if t.Kind == KindPower5V {
			has5V = true
		} else if t.Kind == KindGround0V {
			has0V = true
		}
	}
	if has5V {
		return colorPower5V
	}
	if has0V {
		return colorGround0V
	}
	c := defaultSignalPalette[*sigColorIdx%len(defaultSignalPalette)]
	*sigColorIdx++
	return c
}

func terminalCentroidPx(t *Terminal, pinned *Post) (float64, float64) {
	if pinned != nil {
		return pinned.XPx, pinned.YPx
	}
	var sx, sy float64
	for _, p := range t.Posts {
		sx += p.XPx
		sy += p.YPx
	}
	n := float64(len(t.Posts))
	return sx / n, sy / n
}

func availableNodePosts(t *Terminal, pinned *Post, pinnedUsed bool, usedPost map[int]bool) []Post {
	if pinned != nil {
		if pinnedUsed {
			return nil
		}
		return []Post{*pinned}
	}
	var out []Post
	for _, p := range t.Posts {
		if !usedPost[p.GlobalIdx] {
			out = append(out, p)
		}
	}
	return out
}

func findFreeTieStrip(board *BoardLayout, usedPost map[int]bool, activeTerms map[string]color.NRGBA) *Terminal {
	for _, id := range board.TieOrder {
		if _, busy := activeTerms[id]; busy {
			continue
		}
		t := board.Terminals[id]
		allFree := true
		for _, p := range t.Posts {
			if usedPost[p.GlobalIdx] {
				allFree = false
				break
			}
		}
		if allFree {
			return t
		}
	}
	return nil
}

// computeWireBezier computes a natural Fritzing jumper wire cubic Bezier curve
// between two physical header posts, adding a gentle perpendicular drape so
// wires never look like stiff ruler lines and never obscure adjacent pins in
// the same column or row.
func computeWireBezier(from, to Post, wireOrdinal int) ([2]float64, [2]float64, [2]float64, [2]float64) {
	p0 := [2]float64{from.XPx, from.YPx}
	p3 := [2]float64{to.XPx, to.YPx}

	dx := p3[0] - p0[0]
	dy := p3[1] - p0[1]
	dist := math.Hypot(dx, dy)
	if dist < 1e-3 {
		return p0, p0, p3, p3
	}

	ux, uy := dx/dist, dy/dist
	// Unit normal perpendicular to chord
	nx, ny := -uy, ux

	// Choose bow magnitude proportional to wire length (clamped for short & long jumpers).
	bow := dist * 0.16
	if bow < 22.0 {
		bow = 22.0
	}
	if bow > 82.0 {
		bow = 82.0
	}
	// Very short intra-header jumpers (e.g. bridging L to R on AUDIO IN) get a crisp compact arc.
	if dist < 60.0 {
		bow = math.Max(18.0, dist*0.42)
	}

	// Orient normal to bow gently downward/outward like physical gravity drape,
	// with slight variation across wires so parallel jumpers fan cleanly.
	mx, my := 0.5*(p0[0]+p3[0]), 0.5*(p0[1]+p3[1])
	boardMidX, boardMidY := MMToPx(PCBWidthMM*0.5, PCBHeightMM*0.55)

	// Prefer positive ny (downward gravity sag) for horizontal-ish wires,
	// or outward away from board center for vertical-ish wires.
	if math.Abs(dx) >= math.Abs(dy)*0.7 {
		if ny < 0 {
			nx, ny = -nx, -ny
		}
	} else {
		outX := mx - boardMidX
		outY := my - boardMidY
		if nx*outX+ny*outY < 0 {
			nx, ny = -nx, -ny
		}
	}

	// Subtle stagger across wire index (+/-12%) so nearly co-linear jumpers stay distinct.
	stagger := 1.0 + 0.11*float64((wireOrdinal%3)-1)
	bow *= stagger

	c1 := [2]float64{
		p0[0] + dx*0.28 + nx*bow,
		p0[1] + dy*0.28 + ny*bow,
	}
	c2 := [2]float64{
		p0[0] + dx*0.72 + nx*bow,
		p0[1] + dy*0.72 + ny*bow,
	}
	return p0, c1, c2, p3
}
