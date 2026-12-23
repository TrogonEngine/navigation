//god3:sim

package nav

import (
	"math"
	"slices"
	"sync"
)

// Query asks for a path on behalf of one kind of agent.
type Query struct {
	Start, Goal Cell
	Profile     Profile
	// Closest settles for the reachable cell closest to Goal, by Manhattan
	// distance and then nearness to Start. Otherwise a path that falls short
	// has no Cells, and no search runs when the regions rule the goal out.
	Closest bool
	// Limit bounds the expansions in total. Zero means MaxExpansions.
	Limit int
}

// Reason says why a path is Partial.
type Reason uint8

const (
	Complete     Reason = iota
	Pending             // a Search with steps left to run
	Exhausted           // reached the expansion limit first
	StartBlocked        // Start is blocked or outside the grid
	GoalBlocked         // Goal is blocked or outside the grid
	Forbidden           // only an area closed to the profile leads to Goal
	Unreachable         // no open cells or usable links lead to Goal
	Unloaded            // the room beyond a Seam has no grid yet
)

func (r Reason) String() string {
	names := [...]string{"complete", "pending", "exhausted", "start blocked", "goal blocked", "forbidden", "unreachable", "unloaded"}
	if int(r) < len(names) {
		return names[r]
	}
	return "invalid reason"
}

// Failure explains a Partial path. Cell is the offending cell: a blocked
// Start or Goal, the first cell of the Forbidden area in the way, the Goal
// when Unreachable, or the near end of a Seam that cannot be crossed.
// Region is where an Unreachable goal lies, as in Grid.Region; HasRegion
// is false where that is unknown.
type Failure struct {
	Reason    Reason
	Cell      Cell
	Area      string // when Forbidden
	Region    Cell
	HasRegion bool
}

type node struct {
	estimate, cost int64
	cell           int32
}
type queue []node

// Cells compare by index, which is row-major order.
func (a node) less(b node) bool {
	if a.estimate != b.estimate {
		return a.estimate < b.estimate
	}
	if a.cost != b.cost {
		return a.cost > b.cost
	}
	return a.cell < b.cell
}

// push and pop follow container/heap step for step without boxing each
// node in an interface.
func (q *queue) push(n node) {
	*q = append(*q, n)
	h := *q
	j := len(h) - 1
	for j > 0 {
		i := (j - 1) / 2
		if !n.less(h[i]) {
			break
		}
		h[j] = h[i]
		j = i
	}
	h[j] = n
}

func (q *queue) pop() node {
	h := *q
	top := h[0]
	n := len(h) - 1
	v := h[n]
	h = h[:n]
	*q = h
	if n == 0 {
		return top
	}
	i := 0
	for {
		j := 2*i + 1
		if j >= n {
			break
		}
		if j+1 < n && h[j+1].less(h[j]) {
			j++
		}
		if !h[j].less(v) {
			break
		}
		h[i] = h[j]
		i = j
	}
	h[i] = v
	return top
}

type visit struct {
	cost   int64
	parent int32
	edge   int32 // index in linkMap.edges, or -1 for a step
	stamp  uint32
	done   bool
}

// Larger maps than denseCells keep their visits in square tiles, handed out
// as a search reaches them, so its memory follows the ground it covers.
const (
	tileBits  = 5
	tileSide  = 1 << tileBits
	tileCells = tileSide * tileSide
	// keptTiles bounds what a pooled search holds on to, at 24 KiB each. It
	// covers MaxExpansions over open ground.
	keptTiles = 128
)

type tile [tileCells]visit

// search is the working set of one query. Room-sized grids index a pooled
// dense table by cell and larger ones a pool of tiles. Visits are stamped
// per search, so neither ever needs clearing.
type search struct {
	g           Grid
	q           Query
	foot, over  bool
	start, goal int32
	end         Cell // the goal, or the reachable cell closest to it
	best        int32
	bestDist    int
	count       int
	fail        Failure
	path        Path // once over

	rates  rates
	usable []bool // per edge
	cuts   []cut
	slope  int64

	stamp   uint32
	dense   []visit
	tiled   bool
	columns int
	tileAt  []int32 // per tile of the map, one more than its index in tiles
	tiles   []*tile
	used    int
	open    queue

	reached []bool // per patch
	via     []uint32
	pending []uint32
	route   []int32 // from the end back to the start
}

// cut is a link that beats walking. Its total includes the least that
// remains to pay beyond it.
type cut struct {
	from, to    Cell
	cost, total int64
}

// Past this many cuts a flatter slope estimates the rest, as checking each
// one would cost more than the expansions it saves.
const maxCuts = 16

var searches = sync.Pool{New: func() any { return new(search) }}

func (s *search) release() {
	s.g, s.q, s.path = Grid{}, Query{}, Path{}
	if len(s.tiles) > keptTiles {
		clear(s.tiles[keptTiles:])
		s.tiles = s.tiles[:keptTiles]
	}
	searches.Put(s)
}

// Query runs a whole search at once.
func (g Grid) Query(q Query) Path {
	s := g.begin(q)
	defer s.release()
	for !s.over {
		s.run(math.MaxInt)
	}
	return s.path
}

func (g Grid) begin(q Query) *search {
	s := searches.Get().(*search)
	s.begin(g, q, false)
	return s
}

// begin sets up a query, and settles it if that takes no search. On foot
// it takes no links and leaves its path in route.
func (s *search) begin(g Grid, q Query, foot bool) {
	if q.Limit <= 0 {
		q.Limit = MaxExpansions
	}
	s.g, s.q, s.foot = g, q, foot
	s.over, s.count, s.path, s.fail, s.cuts = false, 0, Path{}, Failure{}, s.cuts[:0]
	s.open = s.open[:0]
	if !g.Open(q.Start) {
		s.stop(Failure{Reason: StartBlocked, Cell: q.Start})
		return
	}
	if !g.inside(q.Goal) {
		s.stop(Failure{Reason: GoalBlocked, Cell: q.Goal})
		return
	}
	s.start, s.goal, s.end = int32(g.index(q.Start)), int32(g.index(q.Goal)), q.Goal
	s.rates.resolve(&g, q.Profile)
	if s.rates.at(&g, int(s.start)) < 0 {
		s.stop(Failure{Reason: Forbidden, Cell: q.Start, Area: g.Area(q.Start)})
		return
	}
	s.usable = s.usable[:0]
	if g.links != nil {
		for _, e := range g.links.edges {
			l := &g.links.links[e.link]
			s.usable = append(s.usable, !foot && !l.Disabled && q.Profile.takes(l.Kind) &&
				!g.blocked[e.from] && !g.blocked[e.to])
		}
	}
	s.check()
	if s.fail.Reason != Complete {
		if !q.Closest {
			s.stop(s.fail)
			return
		}
		if g.regions != nil {
			s.end = s.closest()
			s.goal = int32(g.index(s.end))
			if s.rates.even && g.links == nil && s.end != q.Start && g.Clear(q.Start, s.end) {
				s.path = Path{Cells: []Cell{q.Start, s.end}, Partial: true, Cost: float64(distance(q.Start, s.end)), Failure: s.fail}
				s.over = true
				return
			}
		}
	}
	s.slope = int64(s.rates.lowest) * 2
	s.findCuts()
	s.prepare()
	s.best, s.bestDist = s.start, distance(q.Start, s.end)
	s.relax(s.start, s.start, q.Start, 0, -1)
}

// prepare readies an empty table of visits.
func (s *search) prepare() {
	g := &s.g
	if s.tiled = len(g.blocked) > denseCells; s.tiled {
		s.columns = (g.width + tileSide - 1) >> tileBits
		n := s.columns * ((g.height + tileSide - 1) >> tileBits)
		s.tileAt = slices.Grow(s.tileAt[:0], n)[:n]
		clear(s.tileAt)
		s.used = 0
	} else if len(s.dense) < len(g.blocked) {
		s.dense = make([]visit, len(g.blocked))
	}
	if s.stamp++; s.stamp == 0 {
		clear(s.dense)
		for _, t := range s.tiles {
			clear(t[:])
		}
		s.stamp = 1
	}
}

// tileVisit returns the entry of a cell on a large grid. As with those in
// dense, it is stale unless its stamp is that of the search.
func (s *search) tileVisit(c Cell) *visit {
	at := &s.tileAt[c.Z>>tileBits*s.columns+c.X>>tileBits]
	if *at == 0 {
		if s.used == len(s.tiles) {
			s.tiles = append(s.tiles, new(tile))
		}
		s.used++
		*at = int32(s.used)
	}
	return &s.tiles[*at-1][c.Z%tileSide*tileSide+c.X%tileSide]
}

// stop ends a search that has nowhere to go.
func (s *search) stop(f Failure) {
	s.path = Path{Partial: true, Failure: f, Expanded: s.count}
	s.over = true
}

// check rules the goal out before searching, as far as regions can tell.
// On a large grid Closest gets no such answer: choosing the closest cell
// would take a look at the whole map, and the search caps its own cost.
func (s *search) check() {
	g := &s.g
	if g.blocked[s.goal] {
		s.fail = Failure{Reason: GoalBlocked, Cell: s.q.Goal}
	} else if s.rates.at(g, int(s.goal)) < 0 {
		s.fail = Failure{Reason: Forbidden, Cell: s.q.Goal, Area: g.Area(s.q.Goal)}
	}
	if g.regions == nil && (s.q.Closest || s.fail.Reason != Complete) {
		return
	}
	m := g.regionMap()
	from, to := g.patchAt(m, s.start), g.patchAt(m, s.goal)
	if from == to || !s.rates.closed && m.root[from] == m.root[to] {
		return
	}
	if g.links == nil && !s.q.Closest && s.fail.Reason == Complete && m.root[from] != m.root[to] {
		s.fail = s.unreachable()
		return
	}
	if cap(s.reached) < len(m.first) {
		s.reached = make([]bool, len(m.first))
		s.via = make([]uint32, len(m.first))
	}
	s.reached, s.via = s.reached[:len(m.first)], s.via[:len(m.first)]
	s.spread(m, from, to, false)
	if s.reached[to] || s.fail.Reason != Complete {
		return
	}
	s.fail = s.unreachable()
	if s.rates.even {
		return
	}
	// Would the goal be in reach if no area were forbidden? Then name the
	// first one in the way.
	s.spread(m, from, to, true)
	if s.reached[to] {
		for p := to; p != from; p = s.via[p] {
			if c := g.cell(m.first[p]); s.rates.at(g, int(m.first[p])) < 0 {
				s.fail = Failure{Reason: Forbidden, Cell: c, Area: g.Area(c)}
			}
		}
	}
	if s.q.Closest { // closest reads it
		s.spread(m, from, to, false)
	}
}

func (s *search) unreachable() Failure {
	f := Failure{Reason: Unreachable, Cell: s.q.Goal}
	f.Region, f.HasRegion = s.g.Region(s.q.Goal)
	return f
}

// spread marks the patches in reach of one, breadth first. It stops at the
// patch it looks for.
func (s *search) spread(m *regionMap, from, to uint32, trespass bool) {
	clear(s.reached)
	s.reached[from] = true
	if m.from == nil {
		return
	}
	s.pending = append(s.pending[:0], from)
	for i := 0; i < len(s.pending); i++ {
		p := s.pending[i]
		for _, e := range m.exits[m.from[p]:m.from[p+1]] {
			if s.reached[e.to] || e.edge >= 0 && !s.usable[e.edge] ||
				!trespass && s.rates.at(&s.g, int(m.first[e.to])) < 0 {
				continue
			}
			s.reached[e.to] = true
			s.via[e.to] = p
			if e.to == to {
				return
			}
			s.pending = append(s.pending, e.to)
		}
	}
}

// Choose a reachable target by Manhattan distance, breaking ties by
// distance to the start and then row-major order.
func (s *search) closest() Cell {
	g, start, end := &s.g, s.q.Start, s.q.Goal
	best, bestDist := start, distance(start, end)
	for z := range g.height {
		dz := abs(z - end.Z)
		if dz > bestDist {
			continue
		}
		for x, p := range g.regions.patch[z*g.width : (z+1)*g.width] {
			if !s.reached[p] {
				continue
			}
			c, d := Cell{x, z}, abs(x-end.X)+dz
			if d < bestDist || d == bestDist && distance(c, start) < distance(best, start) {
				best, bestDist = c, d
			}
		}
	}
	return best
}

// findCuts prepares the estimate. Walking costs at least slope per cell of
// Manhattan distance; only a link that costs less can undercut that. The
// estimate is then the exact distance in a world without obstacles, so a
// step or link never lowers it by more than its own cost.
func (s *search) findCuts() {
	if s.g.links == nil {
		return
	}
	n, flat := 0, s.slope
	for i, e := range s.g.links.edges {
		if !s.usable[i] {
			continue
		}
		from, to := s.g.cell(e.from), s.g.cell(e.to)
		d := int64(distance(from, to))
		if e.cost >= s.slope*d {
			continue
		}
		flat = min(flat, e.cost/d)
		if n++; n <= maxCuts {
			s.cuts = append(s.cuts, cut{from, to, e.cost, e.cost + s.slope*int64(distance(to, s.end))})
		}
	}
	if n > maxCuts {
		s.cuts, s.slope = s.cuts[:0], flat
		return
	}
	// One cut may lead to the next.
	for changed := true; changed; {
		changed = false
		for i := range s.cuts {
			c := &s.cuts[i]
			if total := c.cost + s.estimate(c.to); total < c.total {
				c.total, changed = total, true
			}
		}
	}
}

// estimate is a lower bound on the cost from c to the end.
func (s *search) estimate(c Cell) int64 {
	e := s.slope * int64(distance(c, s.end))
	for i := range s.cuts {
		k := &s.cuts[i]
		e = min(e, s.slope*int64(distance(c, k.from))+k.total)
	}
	return e
}

// get returns the visit of a cell that the search has reached.
func (s *search) get(i int32) visit {
	if s.tiled {
		return *s.tileVisit(s.g.cell(i))
	}
	return s.dense[i]
}

// relax offers a way into cell i, which must be open.
func (s *search) relax(parent, i int32, c Cell, cost int64, edge int32) {
	var v *visit
	if s.tiled {
		v = s.tileVisit(c)
	} else {
		v = &s.dense[i]
	}
	if v.stamp == s.stamp && v.cost <= cost {
		return
	}
	*v = visit{cost: cost, parent: parent, edge: edge, stamp: s.stamp}
	s.open.push(node{cost + s.estimate(c), cost, i})
}

// run expands at most n nodes. Stopping between calls changes nothing
// about the order of expansions.
func (s *search) run(n int) {
	g := &s.g
	n = min(n, s.q.Limit-s.count)
	for n > 0 && !s.over && len(s.open) > 0 {
		at := s.open.pop()
		c := g.cell(at.cell)
		var v *visit
		if s.tiled {
			v = s.tileVisit(c)
		} else {
			v = &s.dense[at.cell]
		}
		if v.done { // by an earlier node
			continue
		}
		v.done = true
		s.count++
		n--
		if d := distance(c, s.end); d < s.bestDist {
			s.best, s.bestDist = at.cell, d
		}
		if at.cell == s.goal {
			s.finish()
			return
		}
		here := int64(s.rates.at(g, int(at.cell)))
		for _, delta := range [...]Cell{{0, -1}, {-1, 0}, {1, 0}, {0, 1}} {
			to := Cell{c.X + delta.X, c.Z + delta.Z}
			if !g.inside(to) {
				continue
			}
			i := g.index(to)
			if g.blocked[i] {
				continue
			}
			rate := int64(s.rates.at(g, i))
			if rate < 0 {
				continue
			}
			s.relax(at.cell, int32(i), to, at.cost+here+rate, -1)
		}
		if g.links == nil {
			continue
		}
		for i := g.links.leaving(at.cell); i < len(g.links.edges) && g.links.edges[i].from == at.cell; i++ {
			e := &g.links.edges[i]
			if s.usable[i] && s.rates.at(g, int(e.to)) >= 0 {
				s.relax(at.cell, e.to, g.cell(e.to), at.cost+e.cost, int32(i))
			}
		}
	}
	if !s.over && (len(s.open) == 0 || s.count >= s.q.Limit) {
		s.finish()
	}
}

// finish turns the visits into a path to the goal or the closest cell.
func (s *search) finish() {
	s.over = true
	g := &s.g
	partial := g.cell(s.best) != s.q.Goal
	if partial && s.fail.Reason == Complete {
		if s.fail = s.unreachable(); s.count >= s.q.Limit {
			s.fail = Failure{Reason: Exhausted, Cell: g.cell(s.best)}
		}
	}
	if partial && !s.q.Closest {
		s.stop(s.fail)
		return
	}
	s.route = append(s.route[:0], s.best)
	for at := s.best; at != s.start; {
		v := s.get(at)
		at = v.parent
		s.route = append(s.route, at)
	}
	end := s.get(s.best)
	s.path = Path{Partial: partial, Expanded: s.count, Cost: float64(end.cost) / stepUnit, Failure: s.fail}
	if !s.foot {
		s.pull()
	}
}

// pull keeps the cells of the route where a straight walk from the last
// one kept would hit a wall or cost more than the route does, and both
// ends of every link.
func (s *search) pull() {
	g := &s.g
	n := len(s.route)
	at := func(i int) int32 { return s.route[n-1-i] }
	last := at(0)
	out := make([]Cell, 1, min(n, 8))
	out[0] = g.cell(last)
	for i := 1; i < n; i++ {
		v := s.get(at(i))
		if v.edge >= 0 {
			if prev := at(i - 1); prev != last {
				out = append(out, g.cell(prev))
			}
			link := int(g.links.edges[v.edge].link)
			s.path.Hops = append(s.path.Hops, Hop{Step: len(out) - 1, Link: link, Kind: g.links.links[link].Kind})
			last = at(i)
			out = append(out, g.cell(last))
			continue
		}
		c := g.cell(at(i))
		ok := false
		if s.rates.even {
			ok = g.clear(out[len(out)-1], c)
		} else {
			from := s.get(last)
			var cost float64
			cost, ok = g.trace(out[len(out)-1].Center(), c.Center(), &s.rates)
			ok = ok && within(cost, float64(float64(v.cost-from.cost)/stepUnit))
		}
		if !ok {
			last = at(i - 1)
			out = append(out, g.cell(last))
		}
	}
	if end := at(n - 1); end != last {
		out = append(out, g.cell(end))
	}
	s.path.Cells = out
}

// Search is a Query that runs a few expansions at a time, such as a fixed
// number per tick. It reads the grid it started from, whatever doors do
// later. The zero Search is not ready; start one with Grid.Search or
// Seam.Search.
type Search struct {
	s    *search // nil when done
	room Room
	path Path
	seam *Seam // the crossing still ahead
	q    Query // in world cells
}

// Search starts a query without expanding any node.
func (g Grid) Search(q Query) *Search {
	return &Search{s: g.begin(q), room: Room{Grid: g}, q: q}
}

// Step expands at most n nodes and reports whether the search is done. Its
// path is then the one Query returns, however the expansions were split.
// Until then the path is Pending.
func (r *Search) Step(n int) (Path, bool) {
	for r.s != nil {
		if !r.s.over {
			before := r.s.count
			r.s.run(n)
			n -= r.s.count - before
		}
		if !r.s.over {
			return Path{Partial: true, Expanded: r.path.Expanded + r.s.count, Failure: Failure{Reason: Pending}}, false
		}
		p := r.room.world(r.s.path)
		r.s.release()
		r.s = nil
		r.join(p)
	}
	return r.path, true
}
