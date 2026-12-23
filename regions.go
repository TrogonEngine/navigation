//god3:sim

package nav

import (
	"cmp"
	"slices"
	"sync"
)

// denseCells is the largest grid that labels its regions as a whole and
// searches in a table indexed by cell. Larger maps label square blocks and
// search in tiles, instead of allocating map-sized working sets.
const denseCells = 256 * 1024

// regionMap splits the open cells into patches: connected cells of one
// area kind. Its exits join patches side by side or by link. A search then
// learns what a profile can reach without flooding the grid.
type regionMap struct {
	patch []uint32 // per cell, 1 upwards in row-major order; 0 is blocked
	parts *parts   // on large grids, which leave patch nil
	first []int32  // per patch, its first cell
	root  []int32  // per patch, the first cell of its region
	from  []int32  // per patch, its span in exits; nil without areas and links
	exits []exit
}

type exit struct {
	from, to uint32
	edge     int32 // index in linkMap.edges, or -1 for a shared border
}

// run is a stretch of open cells of one kind within a row.
type run struct{ start, end int32 }

// labels is the scratch memory of labelRegions.
type labels struct {
	runs   []run
	parent []int32 // per run, an earlier run of its patch, or itself
	id     []uint32
	touch  [][2]int32 // runs of different kinds side by side
}

var labelling = sync.Pool{New: func() any { return new(labels) }}

// find returns the first run known to be of the same patch as run i.
func (l *labels) find(i int32) int32 {
	for l.parent[i] != i {
		l.parent[i] = l.parent[l.parent[i]]
		i = l.parent[i]
	}
	return i
}

func (l *labels) join(i, j int32) {
	i, j = l.find(i), l.find(j)
	l.parent[max(i, j)] = min(i, j)
}

// Bake the connected component of every walkable cell on room-sized
// grids. A sealed door then needs no exhaustive A* search to discover
// which side is reachable.
//
// It joins whole runs of cells rather than flooding cell by cell, as every
// door that opens or closes labels the grid again.
func (g *Grid) labelRegions() {
	g.regions, g.blocks = nil, nil
	if len(g.blocked) > denseCells {
		g.labelBlocks()
		return
	}
	l := labelling.Get().(*labels)
	defer labelling.Put(l)
	l.scan(g, Cell{}, Cell{g.width, g.height})
	m := &regionMap{patch: make([]uint32, len(g.blocked))}
	m.first = l.number([]int32{-1}, m.patch)
	m.root = m.first
	g.regions = m
	if g.areas != nil || g.links != nil {
		g.joinRegions(m)
	}
}

// scan finds the runs from one corner up to but not including the other,
// and joins those of one patch.
func (l *labels) scan(g *Grid, from, to Cell) {
	l.runs, l.parent, l.touch = l.runs[:0], l.parent[:0], l.touch[:0]
	above := 0 // the first run of the row above that may touch the next one
	for row := from.Z*g.width + from.X; row < to.Z*g.width; row += g.width {
		first := len(l.runs)
		blocked := g.blocked[row : row+to.X-from.X]
		var kinds []uint8
		if g.areas != nil {
			kinds = g.areas.cell[row : row+to.X-from.X]
		}
		for x := 0; x < len(blocked); {
			if blocked[x] {
				x++
				continue
			}
			start := x
			n := int32(len(l.runs))
			if x++; kinds == nil {
				for x < len(blocked) && !blocked[x] {
					x++
				}
			} else {
				if start > 0 && !blocked[start-1] {
					l.touch = append(l.touch, [2]int32{n - 1, n})
				}
				for x < len(blocked) && !blocked[x] && kinds[x] == kinds[start] {
					x++
				}
			}
			r := run{int32(row + start), int32(row + x)}
			l.runs, l.parent = append(l.runs, r), append(l.parent, n)
			up, end := r.start-int32(g.width), r.end-int32(g.width)
			for above < first && l.runs[above].end <= up {
				above++
			}
			for k := above; k < first && l.runs[k].start < end; k++ {
				if g.kind(int(l.runs[k].start)) == g.kind(int(r.start)) {
					l.join(int32(k), n)
				} else {
					l.touch = append(l.touch, [2]int32{int32(k), n})
				}
			}
		}
		above = first
	}
}

// number gives every run the id of its patch, and appends the first cell of
// each patch to first at that id. The first run of a patch starts at its
// first cell, so ids follow row-major order. Cells, unless nil, gets the id
// of every open cell.
func (l *labels) number(first []int32, cells []uint32) []int32 {
	l.id = slices.Grow(l.id[:0], len(l.runs))[:len(l.runs)]
	for i, r := range l.runs {
		root := l.find(int32(i))
		if root == int32(i) {
			l.id[i] = uint32(len(first))
			first = append(first, r.start)
		}
		id := l.id[root]
		l.id[i] = id
		if cells != nil {
			row := cells[r.start:r.end]
			for k := range row {
				row[k] = id
			}
		}
	}
	return first
}

// joinRegions lists the exits of every patch and merges patches that share
// a border into regions. Links stay out of regions, as they may be one-way.
// On a large grid m already holds the exits across borders.
func (g *Grid) joinRegions(m *regionMap) {
	if g.areas != nil && m.parts == nil {
		for i, a := range m.patch {
			if a == 0 {
				continue
			}
			if (i+1)%g.width != 0 && m.patch[i+1] != 0 && m.patch[i+1] != a {
				m.exits = append(m.exits, exit{a, m.patch[i+1], -1}, exit{m.patch[i+1], a, -1})
			}
			if j := i + g.width; j < len(m.patch) && m.patch[j] != 0 && m.patch[j] != a {
				m.exits = append(m.exits, exit{a, m.patch[j], -1}, exit{m.patch[j], a, -1})
			}
		}
	}
	if g.links != nil {
		for i, e := range g.links.edges {
			if a, b := g.patchAt(m, e.from), g.patchAt(m, e.to); a != 0 && b != 0 && a != b {
				m.exits = append(m.exits, exit{a, b, int32(i)})
			}
		}
	}
	slices.SortFunc(m.exits, func(a, b exit) int {
		return cmp.Or(cmp.Compare(a.from, b.from), cmp.Compare(a.to, b.to), cmp.Compare(a.edge, b.edge))
	})
	m.exits = slices.Compact(m.exits)
	m.from = make([]int32, len(m.first)+1)
	for _, e := range m.exits {
		m.from[e.from+1]++
	}
	for i := 1; i < len(m.from); i++ {
		m.from[i] += m.from[i-1]
	}
	// Patches are numbered by their first cell, so the lowest one in a
	// region also holds the first cell of that region.
	m.root = make([]int32, len(m.first)) // one too high until the end
	var pending []uint32
	for id := 1; id < len(m.root); id++ {
		if m.root[id] != 0 {
			continue
		}
		pending = append(pending, uint32(id))
		for len(pending) > 0 {
			p := pending[len(pending)-1]
			pending = pending[:len(pending)-1]
			m.root[p] = m.first[id] + 1
			for _, e := range m.exits[m.from[p]:m.from[p+1]] {
				if e.edge < 0 && m.root[e.to] == 0 {
					m.root[e.to] = m.first[id] + 1
					pending = append(pending, e.to)
				}
			}
		}
	}
	for id := range m.root {
		m.root[id]--
	}
}

// Region names the connected ground around an open cell by its first cell
// in row-major order. Links and profiles play no part. It reports false for
// a blocked cell. Beyond 262,144 cells, the first call after a door opens or
// closes joins the blocks of the map again.
func (g Grid) Region(c Cell) (Cell, bool) {
	if !g.Open(c) {
		return Cell{}, false
	}
	m := g.regionMap()
	return g.cell(m.root[g.patchAt(m, int32(g.index(c)))]), true
}
