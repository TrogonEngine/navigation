//god3:sim

package nav

import (
	"cmp"
	"slices"
)

// denseCells is the largest grid that bakes regions and searches in a
// table indexed by cell. Larger maps retain the sparse search and
// expansion cap instead of allocating more map-sized working sets.
const denseCells = 256 * 1024

// regionMap splits the open cells into patches: connected cells of one
// area kind. Its exits join patches side by side or by link. A search then
// learns what a profile can reach without flooding the grid.
type regionMap struct {
	patch []uint32 // per cell, 1 upwards in row-major order; 0 is blocked
	first []int32  // per patch, its first cell
	root  []int32  // per patch, the first cell of its region
	from  []int32  // per patch, its span in exits; nil without areas and links
	exits []exit
}

type exit struct {
	from, to uint32
	edge     int32 // index in linkMap.edges, or -1 for a shared border
}

// Bake the connected component of every walkable cell on room-sized
// grids. A sealed door then needs no exhaustive A* search to discover
// which side is reachable.
func (g *Grid) labelRegions() {
	g.regions = nil
	if len(g.blocked) > denseCells {
		return
	}
	m := &regionMap{patch: make([]uint32, len(g.blocked)), first: []int32{-1}}
	var pending []int
	for i, solid := range g.blocked {
		if solid || m.patch[i] != 0 {
			continue
		}
		id := uint32(len(m.first))
		m.first = append(m.first, int32(i))
		m.patch[i] = id
		pending = append(pending, i)
		for len(pending) > 0 {
			k := pending[len(pending)-1]
			pending = pending[:len(pending)-1]
			visit := func(j int) {
				if !g.blocked[j] && m.patch[j] == 0 && g.kind(j) == g.kind(k) {
					m.patch[j] = id
					pending = append(pending, j)
				}
			}
			if k%g.width > 0 {
				visit(k - 1)
			}
			if k%g.width < g.width-1 {
				visit(k + 1)
			}
			if k >= g.width {
				visit(k - g.width)
			}
			if k+g.width < len(g.blocked) {
				visit(k + g.width)
			}
		}
	}
	m.root = m.first
	g.regions = m
	if g.areas != nil || g.links != nil {
		g.joinRegions()
	}
}

// joinRegions lists the exits of every patch and merges patches that share
// a border into regions. Links stay out of regions, as they may be one-way.
func (g *Grid) joinRegions() {
	m := g.regions
	if g.areas != nil {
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
			if a, b := m.patch[e.from], m.patch[e.to]; a != 0 && b != 0 && a != b {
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
// a blocked cell, and for every cell of a grid beyond 512×512, where
// regions are not baked.
func (g Grid) Region(c Cell) (Cell, bool) {
	if g.regions == nil || !g.Open(c) {
		return Cell{}, false
	}
	return g.cell(g.regions.root[g.regions.patch[g.index(c)]]), true
}
