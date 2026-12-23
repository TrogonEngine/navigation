//god3:sim

package nav

import (
	"fmt"
	"math"
	"slices"
)

// Point is a place in continuous coordinates, measured in cells. A cell
// spans half a cell to each side of its centre, which has the whole
// coordinates of the cell.
type Point struct{ X, Z float64 }

// Center returns the middle of the cell.
func (c Cell) Center() Point { return Point{float64(c.X), float64(c.Z)} }

// Cell returns the cell that holds p.
func (p Point) Cell() Cell { return Cell{int(math.Floor(p.X + .5)), int(math.Floor(p.Z + .5))} }

// Products are converted before they meet a sum: a fused multiply-add
// would round differently from one machine to the next.
func (p Point) add(q Point) Point             { return Point{p.X + q.X, p.Z + q.Z} }
func (p Point) sub(q Point) Point             { return Point{p.X - q.X, p.Z - q.Z} }
func (p Point) times(k float64) Point         { return Point{float64(p.X * k), float64(p.Z * k)} }
func (p Point) dot(q Point) float64           { return float64(p.X*q.X) + float64(p.Z*q.Z) }
func (p Point) det(q Point) float64           { return float64(p.X*q.Z) - float64(p.Z*q.X) }
func (p Point) len() float64                  { return math.Sqrt(p.dot(p)) }
func (p Point) valid() bool                   { return math.Abs(p.X) <= 1e6 && math.Abs(p.Z) <= 1e6 }
func (p Point) plus(k float64, q Point) Point { return p.add(q.times(k)) }

// within allows for the rounding of a sum over many cells.
func within(cost, budget float64) bool { return cost <= budget+float64(budget*1e-9)+1e-9 }

// corner is how close to a corner, as a fraction of the segment, counts as
// crossing through it.
const corner = 1e-9

// ClearLine reports whether a straight walk between two points stays on
// open cells. Like Clear, a walk through a corner needs both sides open.
func (g Grid) ClearLine(a, b Point) bool {
	if !a.valid() || !b.valid() {
		return false
	}
	return g.Open(a.Cell()) && g.Open(b.Cell()) && g.walk(a, b)
}

// walk is trace between two open cells, for those who need no cost. It takes
// the same turns. It never leaves the box around the two cells, so it needs no
// bounds of its own.
func (g *Grid) walk(a, b Point) bool {
	from, to, d := a.Cell(), b.Cell(), b.sub(a)
	nx, nz := abs(to.X-from.X), abs(to.Z-from.Z)
	sx, sz, row := 1., 1., g.width
	if to.X < from.X {
		sx = -1
	}
	if to.Z < from.Z {
		sz, row = -1, -g.width
	}
	// The next sides of the column and the row, and how far along they are.
	x, z := float64(from.X)+float64(.5*sx), float64(from.Z)+float64(.5*sz)
	tx, tz := math.Inf(1), math.Inf(1)
	if nx > 0 {
		tx = (x - a.X) / d.X
	}
	if nz > 0 {
		tz = (z - a.Z) / d.Z
	}
	at, column := g.index(from), int(sx)
	for nx > 0 || nz > 0 {
		stepX, stepZ := tx <= tz+corner, tz <= tx+corner
		if math.Abs(tx-tz) <= corner && (g.blocked[at+column] || g.blocked[at+row]) {
			return false
		}
		if stepX {
			at += column
			x += sx
			if nx--; nx > 0 {
				tx = (x - a.X) / d.X
			} else {
				tx = math.Inf(1)
			}
		}
		if stepZ {
			at += row
			z += sz
			if nz--; nz > 0 {
				tz = (z - a.Z) / d.Z
			} else {
				tz = math.Inf(1)
			}
		}
		if g.blocked[at] {
			return false
		}
	}
	return true
}

// trace integrates the cost of a straight walk, cell by cell. It fails on
// a cell that is blocked or forbidden. Without rates all ground costs 1.
func (g *Grid) trace(a, b Point, r *rates) (float64, bool) {
	at, end := a.Cell(), b.Cell()
	rate := func(c Cell) int32 {
		if !g.Open(c) {
			return -1
		}
		if r == nil {
			return unit
		}
		return r.at(g, g.index(c))
	}
	here := rate(at)
	if here < 0 {
		return 0, false
	}
	d := b.sub(a)
	sx, sz := 1, 1
	if end.X < at.X {
		sx = -1
	}
	if end.Z < at.Z {
		sz = -1
	}
	var done, cost float64
	for at != end {
		tx, tz := math.Inf(1), math.Inf(1)
		if at.X != end.X {
			tx = (float64(at.X) + float64(.5*float64(sx)) - a.X) / d.X
		}
		if at.Z != end.Z {
			tz = (float64(at.Z) + float64(.5*float64(sz)) - a.Z) / d.Z
		}
		if math.Abs(tx-tz) <= corner && (rate(Cell{at.X + sx, at.Z}) < 0 || rate(Cell{at.X, at.Z + sz}) < 0) {
			return 0, false
		}
		t := min(max(done, min(tx, tz)), 1)
		cost += float64((t - done) * float64(here))
		done = t
		if tx <= tz+corner {
			at.X += sx
		}
		if tz <= tx+corner {
			at.Z += sz
		}
		if here = rate(at); here < 0 {
			return 0, false
		}
	}
	cost += float64((1 - done) * float64(here))
	return cost * d.len() / unit, true
}

// Trail is a Path in continuous coordinates. A Hop leads from Points[Step]
// to the next point.
type Trail struct {
	Points     []Point
	Hops       []Hop
	SingleFile []int // Indices of waiting bays, followed by two mouths and an exit bay.
}

// Smooth pulls a path taut between two points in its first and last cells.
// It keeps the fewest waypoints it can, all centres of cells along the
// path, and of those choices the shortest. Every leg is a ClearLine.
// Where areas differ in cost for the profile, no leg costs more than the
// stretch it replaces. Both ends of a link stay. It fails when a leg of
// the path is no longer walkable, as after a door closed. Very long paths
// are pulled in pieces, which may leave a waypoint to spare in between.
func (g Grid) Smooth(p Path, profile Profile, from, to Point) (Trail, error) {
	if len(p.Cells) == 0 {
		return Trail{}, fmt.Errorf("smooth: empty path")
	}
	last := len(p.Cells) - 1
	if !from.valid() || from.Cell() != p.Cells[0] {
		return Trail{}, fmt.Errorf("smooth: start %v outside the first cell %v", from, p.Cells[0])
	}
	if !to.valid() || to.Cell() != p.Cells[last] {
		return Trail{}, fmt.Errorf("smooth: end %v outside the last cell %v", to, p.Cells[last])
	}
	s := puller{g: &g}
	s.rates.resolve(&g, profile)
	var t Trail
	first := 0
	for i := range len(p.Hops) + 1 {
		a, b, end := p.Cells[first].Center(), to, last
		if i == 0 {
			a = from
		}
		if i < len(p.Hops) {
			if end = p.Hops[i].Step; end < first || end >= last {
				return Trail{}, fmt.Errorf("smooth: hop %d at waypoint %d out of order", i, end)
			}
			h := p.Hops[i]
			if g.links == nil || h.Link < 0 || h.Link >= len(g.links.links) {
				return Trail{}, fmt.Errorf("smooth: hop %d has no link %d", i, h.Link)
			}
			l := g.links.links[h.Link]
			src, dst := p.Cells[end], p.Cells[end+1]
			if l.Disabled || l.Kind != h.Kind || !profile.takes(l.Kind) ||
				!(l.From == src && l.To == dst || l.TwoWay && l.From == dst && l.To == src) {
				return Trail{}, fmt.Errorf("smooth: hop %d from %v to %v is no longer usable", i, src, dst)
			}
			b = p.Cells[end].Center()
		}
		var err error
		if t.Points, err = s.pull(t.Points, p.Cells[first:end+1], a, b); err != nil {
			return Trail{}, err
		}
		if i < len(p.Hops) {
			h := p.Hops[i]
			h.Step = len(t.Points) - 1
			t.Hops = append(t.Hops, h)
			first = end + 1
		}
	}
	return t, nil
}

// Smooth pulls each room's part of a path taut and keeps the waypoints on
// both sides of the seam.
func (s Seam) Smooth(p Path, profile Profile, from, to Point) (Trail, error) {
	cut := len(p.Cells)
	for i := 1; i < len(p.Cells); i++ {
		if p.Cells[i-1] == s.exit && p.Cells[i] == s.entry {
			cut = i
			break
		}
	}
	near, far := Path{Cells: p.Cells[:cut]}, Path{Cells: p.Cells[cut:]}
	var bridge []Hop
	for _, h := range p.Hops {
		switch {
		case h.Step < cut-1:
			near.Hops = append(near.Hops, h)
		case h.Step == cut-1:
			bridge = append(bridge, h)
		default:
			h.Step -= cut
			far.Hops = append(far.Hops, h)
		}
	}
	if len(far.Cells) == 0 {
		if len(bridge)+len(far.Hops) != 0 {
			return Trail{}, fmt.Errorf("smooth: hop past the end of the path")
		}
		return s.from.smooth(near, profile, from, to)
	}
	if l := s.link; l != nil {
		if len(bridge) != 1 || bridge[0].Link != -1 || bridge[0].Kind != l.Kind || l.Disabled || !profile.takes(l.Kind) {
			return Trail{}, fmt.Errorf("smooth: bridge %q is no longer usable", l.Kind)
		}
	} else if len(bridge) != 0 {
		return Trail{}, fmt.Errorf("smooth: unexpected hop across a doorway")
	}
	a, err := s.from.smooth(near, profile, from, s.exit.Center())
	if err != nil {
		return Trail{}, err
	}
	b, err := s.to.smooth(far, profile, s.entry.Center(), to)
	if err != nil {
		return Trail{}, err
	}
	n := len(a.Points)
	for _, h := range bridge {
		h.Step = n - 1
		a.Hops = append(a.Hops, h)
	}
	for _, h := range b.Hops {
		h.Step += n
		a.Hops = append(a.Hops, h)
	}
	a.Points = append(a.Points, b.Points...)
	return a, nil
}

func (r Room) smooth(p Path, profile Profile, from, to Point) (Trail, error) {
	o := r.Origin.Center()
	local := make([]Cell, len(p.Cells))
	for i, c := range p.Cells {
		local[i] = r.local(c)
	}
	p.Cells = local
	t, err := r.Grid.Smooth(p, profile, from.sub(o), to.sub(o))
	for i := range t.Points {
		t.Points[i] = t.Points[i].add(o)
	}
	return t, err
}

// bead is a place the string may keep as a waypoint. Paid is the cost of
// the path up to there.
type bead struct {
	at   Point
	paid float64
	cost float64 // of the best string that ends here
	prev int
	done bool
}

// Long paths are pulled in pieces, to bound the pairs of beads to test.
const (
	maxBeads = 256
	legBeads = 16
)

type puller struct {
	g     *Grid
	rates rates
	beads []bead
}

// pull appends the waypoints from a to b along cells, which hold them in
// the first and last cell.
func (s *puller) pull(out []Point, cells []Cell, a, b Point) ([]Point, error) {
	corners := []Point{a}
	for _, c := range cells {
		if p := c.Center(); p != corners[len(corners)-1] {
			corners = append(corners, p)
		}
	}
	if b != corners[len(corners)-1] {
		corners = append(corners, b)
	}
	out = append(out, a)
	s.beads = append(s.beads[:0], bead{at: a})
	if len(corners) == 1 {
		if !s.g.Open(a.Cell()) || s.rates.at(s.g, s.g.index(a.Cell())) < 0 {
			return nil, fmt.Errorf("smooth: %v is blocked", a.Cell())
		}
		return out, nil
	}
	paid := 0.
	for i := 1; i < len(corners); i++ {
		u, v := corners[i-1], corners[i]
		cost, ok := s.g.trace(u, v, &s.rates)
		if !ok {
			return nil, fmt.Errorf("smooth: %v to %v is no longer clear", u, v)
		}
		s.thread(u, v, paid)
		paid += cost
		s.beads = append(s.beads, bead{at: v, paid: paid})
		if len(s.beads) >= maxBeads {
			out = s.tighten(out)
			s.beads = append(s.beads[:0], bead{at: v, paid: paid})
		}
	}
	if len(s.beads) > 1 {
		out = s.tighten(out)
	}
	return out, nil
}

// thread adds beads at the centres of the cells between u and v.
func (s *puller) thread(u, v Point, paid float64) {
	d := v.sub(u)
	n := int(max(math.Abs(d.X), math.Abs(d.Z)))
	if n < 2 {
		return
	}
	stride := 1 + n/legBeads
	for i := stride; i < n; i += stride {
		on := u.plus(float64(i)/float64(n), d)
		c := on.Cell()
		if c == u.Cell() || c == v.Cell() || s.rates.at(s.g, s.g.index(c)) < 0 {
			continue
		}
		cost, ok := s.g.trace(u, on, &s.rates)
		if ok {
			s.beads = append(s.beads, bead{at: c.Center(), paid: paid + cost})
		}
	}
}

// tighten appends the string with the fewest beads between the first and
// the last, and among those the cheapest. It works outward in rings of
// beads that take the same number of legs to reach.
// Every ring reaches a bead, as each corner reaches the next: that leg sums to
// exactly what pull paid for it, however much the path cost before.
func (s *puller) tighten(out []Point) []Point {
	beads := s.beads
	last := len(beads) - 1
	ring, next := []int{0}, []int(nil)
	beads[0].done = true
	for !beads[last].done {
		next = next[:0]
		for j := 1; j <= last; j++ {
			b := &beads[j]
			if b.done {
				continue
			}
			found := false
			for _, i := range ring {
				a := &beads[i]
				if i >= j {
					break
				}
				// Most pairs fail here, so look before adding up the cost.
				if !s.g.ClearLine(a.at, b.at) {
					continue
				}
				cost, ok := s.g.trace(a.at, b.at, &s.rates)
				if !ok || !s.rates.even && !within(a.paid+cost, b.paid) {
					continue
				}
				if total := a.cost + cost; !found || total < b.cost {
					b.cost, b.prev, found = total, i, true
				}
			}
			if found {
				next = append(next, j)
			}
		}
		for _, j := range next {
			beads[j].done = true
		}
		ring, next = next, ring
	}
	n := len(out)
	for j := last; j != 0; j = beads[j].prev {
		out = append(out, beads[j].at)
	}
	slices.Reverse(out[n:])
	return out
}
