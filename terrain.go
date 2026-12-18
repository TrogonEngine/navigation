//god3:sim

package nav

import "fmt"

// Terrain is open ground sampled once per cell, in row-major order.
type Terrain struct {
	Width, Height int
	// Elevation is the height of the ground at the centre of each cell, in
	// centimetres.
	Elevation []int32
	// MaxStep is the largest rise or drop between adjacent cells that an
	// agent walks over, in centimetres.
	MaxStep int32
	// Solid marks cells nobody walks on: deep water, rocks, buildings. Nil
	// marks none.
	Solid []bool
	// Keep marks cells that stay open beside a steep edge, such as a road
	// along a cliff. Only Solid and a steep edge to another kept cell block
	// them. Nil marks none.
	Keep []bool
	// Clearance is how many cells to keep from Solid and from steep edges.
	Clearance int
}

// BakeTerrain makes the grid of t. Between two adjacent cells farther apart
// in height than MaxStep it blocks the higher one, or the one that is not
// kept, so no route crosses the edge.
func BakeTerrain(t Terrain) (Grid, error) {
	n := t.Width * t.Height
	switch {
	case t.Width <= 0 || t.Height <= 0 || t.Width > 4096 || t.Height > 4096 || t.Clearance < 0 || t.Clearance > 4096:
		return Grid{}, fmt.Errorf("invalid grid dimensions")
	case len(t.Elevation) != n:
		return Grid{}, fmt.Errorf("terrain of %d by %d cells has %d elevations", t.Width, t.Height, len(t.Elevation))
	case t.Solid != nil && len(t.Solid) != n, t.Keep != nil && len(t.Keep) != n:
		return Grid{}, fmt.Errorf("terrain marks %d solid and %d kept cells of %d", len(t.Solid), len(t.Keep), n)
	case t.MaxStep < 0:
		return Grid{}, fmt.Errorf("invalid terrain step of %d cm", t.MaxStep)
	}
	g := Grid{width: t.Width, height: t.Height, blocked: make([]bool, n)}
	copy(g.blocked, t.Solid)
	kept := func(i int) bool { return t.Keep != nil && t.Keep[i] }
	edge := func(i, j int) {
		up := int64(t.Elevation[j]) - int64(t.Elevation[i])
		if max(up, -up) <= int64(t.MaxStep) {
			return
		}
		if up < 0 {
			i, j = j, i
		}
		if kept(j) && !kept(i) {
			j = i
		}
		g.blocked[j] = true
	}
	for i := range n {
		if (i+1)%t.Width != 0 {
			edge(i, i+1)
		}
		if i+t.Width < n {
			edge(i, i+t.Width)
		}
	}
	if t.Clearance > 0 {
		g.widen(t.Clearance, kept)
	}
	g.labelRegions()
	return g, nil
}

// widen blocks every cell within r cells of a blocked one, diagonals
// included, except those kept. Rows first, then columns.
func (g *Grid) widen(r int, kept func(int) bool) {
	near := make([]bool, len(g.blocked))
	spread := func(from, to []bool, start, step, count int) {
		last := -r - 1 // the last blocked cell before k
		for k := range count {
			if from[start+k*step] {
				last = k
			}
			if k-last <= r {
				to[start+k*step] = true
			}
		}
		last = count + r
		for k := count - 1; k >= 0; k-- {
			if from[start+k*step] {
				last = k
			}
			if last-k <= r {
				to[start+k*step] = true
			}
		}
	}
	for z := range g.height {
		spread(g.blocked, near, z*g.width, 1, g.width)
	}
	wide := make([]bool, len(g.blocked))
	for x := range g.width {
		spread(near, wide, x, g.width, g.height)
	}
	for i, b := range wide {
		if b && !kept(i) {
			g.blocked[i] = true
		}
	}
}
