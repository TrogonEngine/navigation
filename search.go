//god3:sim

package nav

import (
	"math"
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

// search is the working set of one query. Room-sized grids index a pooled
// dense table by cell, stamped per search so it never needs clearing.
// Larger maps keep a sparse table so the expansion cap stays meaningful.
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

	stamp  uint32
	dense  []visit
	sparse map[int32]visit
	open   queue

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
	s.g, s.q, s.path, s.sparse = Grid{}, Query{}, Path{}, nil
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
	if len(g.blocked) > denseCells {
		s.sparse = make(map[int32]visit)
	} else {
		s.sparse = nil
		if cap(s.dense) < len(g.blocked) {
			s.dense, s.stamp = make([]visit, len(g.blocked)), 0
		}
		s.dense = s.dense[:cap(s.dense)]
		if s.stamp++; s.stamp == 0 {
			clear(s.dense)
			s.stamp = 1
		}
	}
	s.best, s.bestDist = s.start, distance(q.Start, s.end)
	s.relax(s.start, s.start, q.Start, 0, -1)
}

// stop ends a search that has nowhere to go.
func (s *search) stop(f Failure) {
	s.path = Path{Partial: true, Failure: f, Expanded: s.count}
	s.over = true
}

// check rules the goal out before searching, as far as regions can tell.
func (s *search) check() {
	g := &s.g
	m := g.regions
	if g.blocked[s.goal] {
		s.fail = Failure{Reason: GoalBlocked, Cell: s.q.Goal}
	} else if s.rates.at(g, int(s.goal)) < 0 {
		s.fail = Failure{Reason: Forbidden, Cell: s.q.Goal, Area: g.Area(s.q.Goal)}
	}
	if m == nil {
		return
	}
	from, to := m.patch[s.start], m.patch[s.goal]
	if from == to {
		return
	}
	if cap(s.reached) < len(m.first) {
		s.reached = make([]bool, len(m.first))
		s.via = make([]uint32, len(m.first))
	}
	s.reached, s.via = s.reached[:len(m.first)], s.via[:len(m.first)]
	s.spread(from, false)
	if s.reached[to] || s.fail.Reason != Complete {
		return
	}
	s.fail = s.unreachable()
	if s.rates.even {
		return
	}
	// Would the goal be in reach if no area were forbidden? Then name the
	// first one in the way.
	s.spread(from, true)
	if s.reached[to] {
		for p := to; p != from; p = s.via[p] {
			if c := g.cell(m.first[p]); s.rates.at(g, int(m.first[p])) < 0 {
				s.fail = Failure{Reason: Forbidden, Cell: c, Area: g.Area(c)}
			}
		}
	}
	s.spread(from, false)
}

func (s *search) unreachable() Failure {
	f := Failure{Reason: Unreachable, Cell: s.q.Goal}
	f.Region, f.HasRegion = s.g.Region(s.q.Goal)
	return f
}

// spread marks the patches in reach of one, breadth first.
func (s *search) spread(from uint32, trespass bool) {
	m := s.g.regions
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

func (s *search) get(i int32) (visit, bool) {
	if s.sparse != nil {
		v, ok := s.sparse[i]
		return v, ok
	}
	v := s.dense[i]
	return v, v.stamp == s.stamp
}

// relax offers a way into cell i, which must be open.
func (s *search) relax(parent, i int32, c Cell, cost int64, edge int32) {
	if s.sparse != nil {
		if old, ok := s.sparse[i]; ok && old.cost <= cost {
			return
		}
		s.sparse[i] = visit{cost: cost, parent: parent, edge: edge}
	} else {
		v := &s.dense[i]
		if v.stamp == s.stamp && v.cost <= cost {
			return
		}
		*v = visit{cost: cost, parent: parent, edge: edge, stamp: s.stamp}
	}
	s.open.push(node{cost + s.estimate(c), cost, i})
}

// expand marks cell i as settled, unless an earlier node did.
func (s *search) expand(i int32) bool {
	if s.sparse != nil {
		v := s.sparse[i]
		if v.done {
			return false
		}
		v.done = true
		s.sparse[i] = v
		return true
	}
	v := &s.dense[i]
	first := !v.done
	v.done = true
	return first
}

// run expands at most n nodes. Stopping between calls changes nothing
// about the order of expansions.
func (s *search) run(n int) {
	g := &s.g
	n = min(n, s.q.Limit-s.count)
	for n > 0 && !s.over && len(s.open) > 0 {
		at := s.open.pop()
		if !s.expand(at.cell) {
			continue
		}
		s.count++
		n--
		c := g.cell(at.cell)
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
		v, _ := s.get(at)
		at = v.parent
		s.route = append(s.route, at)
	}
	end, _ := s.get(s.best)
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
		v, _ := s.get(at(i))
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
			from, _ := s.get(last)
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
