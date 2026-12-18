//god3:sim

// Package nav bakes planar collision footprints into immutable grids.
// Searches use deterministic four-neighbour A* and a conservative
// supercover test for smoothing. Each grid covers one walkable elevation.
package nav

import (
	"cmp"
	"fmt"
	"slices"
	"sync"
)

const MaxExpansions = 20000

type Cell struct{ X, Z int }
type Rect struct{ Min, Max Cell } // inclusive
type Grid struct {
	width, height int
	blocked       []bool
	region        []uint32
	tick          uint64
}
type Path struct {
	Cells    []Cell
	Partial  bool
	Expanded int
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
func (g Grid) Open(c Cell) bool   { return g.inside(c) && !g.blocked[g.index(c)] }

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
	g.blocked = slices.Clone(g.blocked)
	for _, c := range cells {
		g.blocked[g.index(c)] = !open
	}
	g.tick = tick
	g.labelRegions()
	return g, nil
}
func abs(n int) int {
	if n < 0 {
		return -n
	}
	return n
}
func distance(a, b Cell) int { return abs(a.X-b.X) + abs(a.Z-b.Z) }

type node struct {
	cell           Cell
	cost, estimate int
}
type queue []node

func (q queue) Len() int { return len(q) }
func (q queue) Less(i, j int) bool {
	a, b := q[i], q[j]
	if a.estimate != b.estimate {
		return a.estimate < b.estimate
	}
	if a.cost != b.cost {
		return a.cost > b.cost
	}
	if a.cell.Z != b.cell.Z {
		return a.cell.Z < b.cell.Z
	}
	return a.cell.X < b.cell.X
}
func (q queue) Swap(i, j int) { q[i], q[j] = q[j], q[i] }

// push and pop follow container/heap step for step without boxing each
// node in an interface.
func (q *queue) push(n node) {
	*q = append(*q, n)
	h := *q
	for j := len(h) - 1; j > 0; {
		i := (j - 1) / 2
		if i == j || !h.Less(j, i) {
			break
		}
		h.Swap(i, j)
		j = i
	}
}

func (q *queue) pop() node {
	h := *q
	n := len(h) - 1
	h.Swap(0, n)
	for i := 0; ; {
		j1 := 2*i + 1
		if j1 >= n || j1 < 0 {
			break
		}
		j := j1
		if j2 := j1 + 1; j2 < n && h.Less(j2, j1) {
			j = j2
		}
		if !h.Less(j, i) {
			break
		}
		h.Swap(i, j)
		i = j
	}
	v := h[n]
	*q = h[:n]
	return v
}

type visit struct {
	parent Cell
	cost   int
	done   bool
}

// visits is the search's working set. Room-sized grids index a pooled
// dense table by cell, stamped per search so it never needs clearing.
// Larger maps keep a sparse table so the expansion cap stays meaningful.
type visits struct {
	width  int
	stamp  uint32
	dense  []denseVisit
	sparse map[Cell]visit
	q      queue
}

type denseVisit struct {
	stamp uint32
	visit
}

var visitPool = sync.Pool{New: func() any { return new(visits) }}

func (g Grid) visits() *visits {
	v := visitPool.Get().(*visits)
	v.width = g.width
	v.q = v.q[:0]
	if len(g.blocked) > 256*1024 {
		v.sparse = make(map[Cell]visit)
		return v
	}
	v.sparse = nil
	if cap(v.dense) < len(g.blocked) {
		v.dense = make([]denseVisit, len(g.blocked))
		v.stamp = 0
	}
	v.dense = v.dense[:len(g.blocked)]
	v.stamp++
	if v.stamp == 0 {
		clear(v.dense)
		v.stamp = 1
	}
	return v
}

func (v *visits) release() {
	v.sparse = nil
	visitPool.Put(v)
}

func (v *visits) get(c Cell) (visit, bool) {
	if v.sparse != nil {
		old, ok := v.sparse[c]
		return old, ok
	}
	d := &v.dense[c.Z*v.width+c.X]
	return d.visit, d.stamp == v.stamp
}

func (v *visits) set(c Cell, n visit) {
	if v.sparse != nil {
		v.sparse[c] = n
		return
	}
	v.dense[c.Z*v.width+c.X] = denseVisit{v.stamp, n}
}

// Find returns smoothed waypoints, stopping short if the goal is
// unreachable or the search runs out of expansions. A blocked start
// or an endpoint outside the grid yields a partial path with no cells.
func (g Grid) Find(start, end Cell) Path {
	return g.find(start, end, MaxExpansions)
}

func (g Grid) find(start, end Cell, limit int) Path {
	if !g.Open(start) || !g.inside(end) {
		return Path{Partial: true}
	}
	requested := end
	end = g.reachable(start, end)
	if end != requested && start != end && g.Clear(start, end) {
		return Path{Cells: []Cell{start, end}, Partial: true}
	}
	seen := g.visits()
	defer seen.release()
	seen.set(start, visit{})
	q := &seen.q
	q.push(node{start, 0, distance(start, end)})
	best := start
	count := 0
	for q.Len() > 0 && count < limit {
		n := q.pop()
		at := n.cell
		v, _ := seen.get(at)
		if v.done {
			continue
		}
		v.done = true
		seen.set(at, v)
		count++
		if distance(at, end) < distance(best, end) {
			best = at
		}
		if at == end {
			break
		}
		for _, delta := range [...]Cell{{0, -1}, {-1, 0}, {1, 0}, {0, 1}} {
			c := Cell{at.X + delta.X, at.Z + delta.Z}
			if !g.Open(c) {
				continue
			}
			step := n.cost + 1
			if old, ok := seen.get(c); ok && old.cost <= step {
				continue
			}
			seen.set(c, visit{parent: at, cost: step})
			q.push(node{c, step, step + distance(c, end)})
		}
	}
	cells := []Cell{best}
	for best != start {
		v, _ := seen.get(best)
		best = v.parent
		cells = append(cells, best)
	}
	slices.Reverse(cells)
	partial := cells[len(cells)-1] != requested
	out := cells[:1]
	for i := 1; i < len(cells); i++ {
		if !g.Clear(out[len(out)-1], cells[i]) {
			out = append(out, cells[i-1])
		}
	}
	if len(cells) > 1 {
		out = append(out, cells[len(cells)-1])
	}
	return Path{Cells: out, Expanded: count, Partial: partial}
}

// Clear tests every cell touched between centres, including both sides
// when a segment crosses exactly through a corner.
func (g Grid) Clear(a, b Cell) bool {
	if !g.Open(a) || !g.Open(b) {
		return false
	}
	nx, nz := abs(b.X-a.X), abs(b.Z-a.Z)
	sx, sz := cmp.Compare(b.X, a.X), cmp.Compare(b.Z, a.Z)
	for x, z := 0, 0; x < nx || z < nz; {
		d := (1+2*x)*nz - (1+2*z)*nx
		if d == 0 && (!g.Open(Cell{a.X + sx, a.Z}) || !g.Open(Cell{a.X, a.Z + sz})) {
			return false
		}
		if d <= 0 {
			a.X += sx
			x++
		}
		if d >= 0 {
			a.Z += sz
			z++
		}
		if !g.Open(a) {
			return false
		}
	}
	return true
}
