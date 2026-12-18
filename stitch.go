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
}

// Stitch connects adjacent door cells in world coordinates. Find checks
// whether they are open. Stitch again after loading a room or changing a door.
func Stitch(from, to Room, exit, entry Cell) (Seam, error) {
	// Subtracting arbitrary world coordinates can wrap from MaxInt to MinInt.
	next := func(a, b int) bool { return a < b && a+1 == b || b < a && b+1 == a }
	adjacent := exit.X == entry.X && next(exit.Z, entry.Z) || exit.Z == entry.Z && next(exit.X, entry.X)
	if !adjacent || !from.contains(exit) || (to.Grid.width != 0 && !to.contains(entry)) {
		return Seam{}, fmt.Errorf("invalid navigation seam %v to %v", exit, entry)
	}
	return Seam{from, to, exit, entry}, nil
}

func (r Room) find(start, end Cell, limit int) Path {
	p := r.Grid.find(r.local(start), r.local(end), limit)
	for i := range p.Cells {
		p.Cells[i].X += r.Origin.X
		p.Cells[i].Z += r.Origin.Z
	}
	return p
}

// Find returns world cells with one expansion budget for both rooms.
func (s Seam) Find(start, end Cell) Path {
	p := s.from.find(start, s.exit, MaxExpansions)
	if p.Partial || s.to.Grid.width == 0 || p.Expanded >= MaxExpansions {
		p.Partial = true
		return p
	}
	q := s.to.find(s.entry, end, MaxExpansions-p.Expanded)
	p.Cells = append(p.Cells, q.Cells...)
	p.Expanded += q.Expanded
	p.Partial = q.Partial
	return p
}
