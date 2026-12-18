//god3:sim

package nav

import (
	"fmt"
	"math"
)

// Room locates an immutable grid on the shared cell lattice. A zero Grid
// retains the destination door location while the sub-scene is unloaded.
type Room struct {
	Origin Cell
	Grid   Grid
}

func (r Room) local(c Cell) Cell { return Cell{c.X - r.Origin.X, c.Z - r.Origin.Z} }
func (r Room) world(p Path) Path {
	shift := func(c *Cell) { c.X += r.Origin.X; c.Z += r.Origin.Z }
	for i := range p.Cells {
		shift(&p.Cells[i])
	}
	if p.Failure.Reason != Complete {
		shift(&p.Failure.Cell)
	}
	if p.Failure.HasRegion {
		shift(&p.Failure.Region)
	}
	return p
}

func (r Room) begin(q Query) *search {
	q.Start, q.Goal = r.local(q.Start), r.local(q.Goal)
	return r.Grid.begin(q)
}

// Every cell of a loaded room must be representable in world coordinates.
func (r Room) contains(c Cell) bool {
	return r.Grid.inside(r.local(c)) &&
		r.Origin.X <= math.MaxInt-(r.Grid.width-1) &&
		r.Origin.Z <= math.MaxInt-(r.Grid.height-1)
}

// Seam keeps the two door cells as explicit waypoints. Smoothing across
// the join could otherwise cut through a wall beside the doorway.
type Seam struct {
	from, to    Room
	exit, entry Cell
	link        *Link // nil for a doorway
}

// Stitch connects adjacent door cells in world coordinates. Find checks
// whether they are open. Stitch again after loading a room or changing a door.
func Stitch(from, to Room, exit, entry Cell) (Seam, error) {
	// Subtracting arbitrary world coordinates can wrap from MaxInt to MinInt.
	next := func(a, b int) bool { return a < b && a+1 == b || b < a && b+1 == a }
	adjacent := exit.X == entry.X && next(exit.Z, entry.Z) || exit.Z == entry.Z && next(exit.X, entry.X)
	if !adjacent {
		return Seam{}, fmt.Errorf("invalid navigation seam %v to %v", exit, entry)
	}
	return join(from, to, exit, entry, nil)
}

// Bridge connects two rooms by a link in world coordinates, which leaves
// from one room and lands in the other.
func Bridge(from, to Room, l Link) (Seam, error) {
	if err := l.check(); err != nil {
		return Seam{}, fmt.Errorf("bridge %q: %w", l.Kind, err)
	}
	return join(from, to, l.From, l.To, &l)
}

func join(from, to Room, exit, entry Cell, l *Link) (Seam, error) {
	if from.Grid.width == 0 || !from.contains(exit) || (to.Grid.width != 0 && !to.contains(entry)) {
		return Seam{}, fmt.Errorf("invalid navigation seam %v to %v", exit, entry)
	}
	return Seam{from, to, exit, entry, l}, nil
}

// Reverse returns the way back. It fails on a one-way link, and while the
// room beyond is unloaded.
func (s Seam) Reverse() (Seam, error) {
	l := s.link
	if l != nil {
		if !l.TwoWay {
			return Seam{}, fmt.Errorf("bridge %q from %v to %v is one-way", l.Kind, l.From, l.To)
		}
		back := *l
		back.From, back.To = l.To, l.From
		l = &back
	}
	return join(s.to, s.from, s.entry, s.exit, l)
}

// Find returns world cells with one expansion budget for both rooms.
func (s Seam) Find(start, end Cell) Path {
	return s.Query(Query{Start: start, Goal: end, Closest: true})
}

// Query is Find on behalf of a profile. Both rooms share the Limit.
func (s Seam) Query(q Query) Path {
	p, _ := s.Search(q).Step(math.MaxInt)
	return p
}

// Search starts a query without expanding any node.
func (s Seam) Search(q Query) *Search {
	if q.Limit <= 0 {
		q.Limit = MaxExpansions
	}
	first := q
	first.Goal = s.exit
	return &Search{s: s.from.begin(first), room: s.from, seam: &s, q: q}
}

// join appends the path through one room and goes on to the next.
func (r *Search) join(p Path) {
	seam := r.seam
	if seam == nil {
		r.path.Cells = append(r.path.Cells, p.Cells...)
		for _, h := range p.Hops {
			h.Step += len(r.path.Cells) - len(p.Cells)
			r.path.Hops = append(r.path.Hops, h)
		}
		r.path.Expanded += p.Expanded
		r.path.Cost += p.Cost
		r.path.Partial, r.path.Failure = p.Partial, p.Failure
		r.drop()
		return
	}
	r.path, r.seam = p, nil
	fail := func(why Reason, c Cell) {
		r.path.Partial, r.path.Failure = true, Failure{Reason: why, Cell: c}
	}
	a, b := seam.from.Grid, seam.to.Grid
	exit, entry := seam.from.local(seam.exit), seam.to.local(seam.entry)
	switch l := seam.link; {
	case p.Failure.Reason == GoalBlocked:
		fail(Unreachable, seam.exit)
	case p.Partial:
	case b.width == 0:
		fail(Unloaded, seam.exit)
	case l != nil && (l.Disabled || !r.q.Profile.takes(l.Kind)) || !b.Open(entry):
		fail(Unreachable, seam.exit)
	case p.Expanded >= r.q.Limit:
		fail(Exhausted, seam.exit)
	default:
		var near, far rates
		near.resolve(&a, r.q.Profile)
		far.resolve(&b, r.q.Profile)
		if far.at(&b, b.index(entry)) < 0 {
			r.path.Partial, r.path.Failure = true, Failure{Reason: Forbidden, Cell: seam.entry, Area: b.Area(entry)}
			break
		}
		cost := int64(near.at(&a, a.index(exit))) + int64(far.at(&b, b.index(entry)))
		if l != nil {
			cost = l.fixed()
			r.path.Hops = append(r.path.Hops, Hop{Step: len(p.Cells) - 1, Link: -1, Kind: l.Kind})
		}
		r.path.Cost += float64(float64(cost) / stepUnit)
		next := r.q
		next.Start, next.Limit = seam.entry, r.q.Limit-p.Expanded
		r.room, r.s = seam.to, seam.to.begin(next)
		return
	}
	r.drop()
}

// drop leaves no cells on a path that falls short unless asked for.
func (r *Search) drop() {
	if r.path.Partial && !r.q.Closest {
		r.path.Cells, r.path.Hops = nil, nil
	}
}
