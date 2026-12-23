//god3:sim

// Package nav bakes planar collision footprints into immutable grids.
// Searches use deterministic four-neighbour A* and a conservative
// supercover test for smoothing. Each grid covers one walkable elevation.
// Areas price the ground per agent profile, links join cells that are not
// adjacent, and a Crowd steers many agents along the resulting paths. A
// Mesh covers a 3D level instead, with convex polygons baked from solids.
package nav

import (
	"cmp"
	"fmt"
	"slices"
)

// MaxExpansions bounds a search that sets no limit of its own.
const MaxExpansions = 20000

type Cell struct{ X, Z int }
type Rect struct{ Min, Max Cell } // inclusive

// Grid is immutable: every With method returns a changed copy.
type Grid struct {
	width, height int
	blocked       []bool
	tick          uint64
	regions       *regionMap // nil past denseCells
	blocks        *blockMap  // nil up to denseCells
	areas         *areaMap   // nil without areas
	links         *linkMap   // nil without links
}

// Path holds waypoints that a straight walk joins, except where a Hop
// takes a link. A Partial path stops short of the goal and Failure says
// why. Cost is that of the cell route before smoothing: one per step on
// plain ground.
type Path struct {
	Cells    []Cell
	Hops     []Hop
	Partial  bool
	Expanded int
	Cost     float64
	Failure  Failure
}

// Hop marks the step from waypoint Step to Step+1 as a traversal of a
// link, for gameplay to play the action. Link is its index in WithLinks,
// or -1 for the link of a Bridge.
type Hop struct {
	Step, Link int
	Kind       string
}

// Bake expands obstacles by clearance cells for a capsule footprint.
func Bake(width, height, clearance int, solid []Rect) (Grid, error) {
	if width <= 0 || height <= 0 || width > 4096 || height > 4096 || clearance < 0 || clearance > 4096 {
		return Grid{}, fmt.Errorf("invalid grid dimensions")
	}
	g := Grid{width: width, height: height, blocked: make([]bool, width*height)}
	for _, r := range solid {
		if !g.inside(r.Min) || !g.inside(r.Max) || r.Max.X < r.Min.X || r.Max.Z < r.Min.Z {
			return Grid{}, fmt.Errorf("invalid obstacle %v", r)
		}
		for z := max(0, r.Min.Z-clearance); z <= min(height-1, r.Max.Z+clearance); z++ {
			for x := max(0, r.Min.X-clearance); x <= min(width-1, r.Max.X+clearance); x++ {
				g.blocked[z*width+x] = true
			}
		}
	}
	g.labelRegions()
	return g, nil
}

func (g Grid) inside(c Cell) bool { return c.X >= 0 && c.X < g.width && c.Z >= 0 && c.Z < g.height }
func (g Grid) index(c Cell) int   { return c.Z*g.width + c.X }
func (g Grid) cell(i int32) Cell  { return Cell{int(i) % g.width, int(i) / g.width} }

// Open reports whether c lies in the grid and is not blocked.
func (g Grid) Open(c Cell) bool { return g.inside(c) && !g.blocked[g.index(c)] }

// WithDoor is copy-on-write, so a pending search retains its input.
func (g Grid) WithDoor(tick uint64, cells []Cell, open bool) (Grid, error) {
	if tick < g.tick {
		return g, fmt.Errorf("door tick %d before %d", tick, g.tick)
	}
	for _, c := range cells {
		if !g.inside(c) {
			return g, fmt.Errorf("invalid door cell %v", c)
		}
	}
	old := g.blocked
	g.blocked = slices.Clone(old)
	for _, c := range cells {
		g.blocked[g.index(c)] = !open
	}
	g.tick = tick
	if g.blocks != nil {
		g.relabelBlocks(old, cells)
	} else {
		g.labelRegions()
	}
	return g, nil
}
func abs(n int) int {
	if n < 0 {
		return -n
	}
	return n
}
func distance(a, b Cell) int { return abs(a.X-b.X) + abs(a.Z-b.Z) }

// In world coordinates, subtracting opposite ends of the int range
// would make them look one cell apart.
func adjacent(a, b Cell) bool {
	next := func(x, y int) bool { return x < y && x+1 == y || y < x && y+1 == x }
	return a.X == b.X && next(a.Z, b.Z) || a.Z == b.Z && next(a.X, b.X)
}

// Find returns a shortest route by enabled links and open cells, charging
// every area like plain ground. A blocked start or an endpoint outside the
// grid yields a partial path with no cells. Otherwise it tries to get as
// close as possible within MaxExpansions. Use Query for area costs and
// for failures that should not cost a search.
func (g Grid) Find(start, end Cell) Path {
	return g.Query(Query{Start: start, Goal: end, Closest: true})
}

// Clear tests every cell touched between centres, including both sides
// when a segment crosses exactly through a corner.
func (g Grid) Clear(a, b Cell) bool { return g.Open(a) && g.Open(b) && g.clear(a, b) }

// clear is Clear between two open cells. The walk never leaves their
// bounding box, so it needs no bounds of its own.
func (g *Grid) clear(a, b Cell) bool { return g.traceCells(a, b, nil) }

// traceCells optionally records the interior cells crossed after a.
func (g *Grid) traceCells(a, b Cell, cells *[]Cell) bool {
	nx, nz := abs(b.X-a.X), abs(b.Z-a.Z)
	sx, sz := cmp.Compare(b.X, a.X), cmp.Compare(b.Z, a.Z)*g.width
	at := g.index(a)
	// d compares the distances to the next column and the next row.
	for x, z, d := 0, 0, nz-nx; x < nx || z < nz; {
		if d == 0 && (g.blocked[at+sx] || g.blocked[at+sz]) {
			return false
		}
		step := 0
		if d <= 0 {
			at += sx
			x++
			step = 2 * nz
		}
		if d >= 0 {
			at += sz
			z++
			step -= 2 * nx
		}
		d += step
		if g.blocked[at] {
			return false
		}
		if cells != nil {
			*cells = append(*cells, g.cell(int32(at)))
		}
	}
	return true
}
