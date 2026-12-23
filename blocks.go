//god3:sim

package nav

import (
	"slices"
	"sync"
)

// Grids past denseCells label their regions block by block, so a door only
// labels the blocks it lies in. The patches of all blocks are then few
// enough to join when a query first asks for them.
const (
	blockBits = 6
	blockSide = 1 << blockBits
)

type blockMap struct {
	columns int
	all     []*block // row-major
	once    sync.Once
	joined  *regionMap // set by once
}

// block is immutable once its grid is baked. Its parts are the patches one
// would find if the rest of the map were blocked.
type block struct {
	first []int32   // per part, its first cell
	runs  []partRun // in order; nil when there is only one part
	inner []border  // parts of different kinds
	right []border  // with parts of the next block in the row
	down  []border  // with parts of the next block in the column
}

// partRun is where a run starts within its block, and its part.
type partRun struct{ at, part uint16 }

// border is a pair of parts side by side.
type border struct{ a, b uint16 }

// parts places the parts of every block in one list.
type parts struct {
	base  []int32  // per block, its first part
	patch []uint32 // per part, the patch it belongs to
}

func (g *Grid) labelBlocks() {
	m := &blockMap{columns: (g.width + blockSide - 1) >> blockBits}
	m.all = make([]*block, m.columns*((g.height+blockSide-1)>>blockBits))
	for k := range m.all {
		m.all[k] = g.labelBlock(m, k)
	}
	for k := range m.all {
		g.meetRight(m, k)
		g.meetDown(m, k)
	}
	g.blocks = m
}

// relabelBlocks updates the blocks for cells that may have changed from old.
func (g *Grid) relabelBlocks(old []bool, cells []Cell) {
	var touched []int
	for _, c := range cells {
		if i := g.index(c); old[i] != g.blocked[i] {
			touched = append(touched, c.Z>>blockBits*g.blocks.columns+c.X>>blockBits)
		}
	}
	if touched == nil {
		return
	}
	slices.Sort(touched)
	touched = slices.Compact(touched)
	m := &blockMap{columns: g.blocks.columns, all: slices.Clone(g.blocks.all)}
	for _, k := range touched {
		m.all[k] = g.labelBlock(m, k)
	}
	// The blocks to the left and above keep the borders with this one.
	for _, k := range touched {
		g.meetRight(m, k)
		g.meetDown(m, k)
		if k%m.columns > 0 {
			b := *m.all[k-1]
			m.all[k-1] = &b
			g.meetRight(m, k-1)
		}
		if k >= m.columns {
			b := *m.all[k-m.columns]
			m.all[k-m.columns] = &b
			g.meetDown(m, k-m.columns)
		}
	}
	g.blocks = m
}

func (g *Grid) labelBlock(m *blockMap, k int) *block {
	l := labelling.Get().(*labels)
	defer labelling.Put(l)
	from := Cell{k % m.columns << blockBits, k / m.columns << blockBits}
	l.scan(g, from, Cell{min(from.X+blockSide, g.width), min(from.Z+blockSide, g.height)})
	b := &block{first: slices.Clip(l.number(nil, nil))}
	if len(b.first) < 2 {
		return b
	}
	b.runs = make([]partRun, len(l.runs))
	for i, r := range l.runs {
		b.runs[i] = partRun{g.within(r.start), uint16(l.id[i])}
	}
	for _, t := range l.touch {
		b.inner = append(b.inner, border{uint16(l.id[t[0]]), uint16(l.id[t[1]])})
	}
	b.inner = distinct(b.inner)
	return b
}

// within numbers cell i in its block.
func (g *Grid) within(i int32) uint16 {
	c := g.cell(i)
	return uint16(c.Z%blockSide<<blockBits + c.X%blockSide)
}

// part returns the part of an open cell, numbered as by within.
func (b *block) part(at uint16) uint16 {
	if b.runs == nil {
		return 0
	}
	i, ok := slices.BinarySearchFunc(b.runs, at, func(r partRun, at uint16) int { return int(r.at) - int(at) })
	if !ok {
		i-- // the run started before the cell
	}
	return b.runs[i].part
}

func (g *Grid) meetRight(m *blockMap, k int) {
	if (k+1)%m.columns != 0 {
		x, z := k%m.columns<<blockBits+blockSide-1, k/m.columns<<blockBits
		m.all[k].right = g.meet(m.all[k], m.all[k+1], z*g.width+x, 1, g.width, min(blockSide, g.height-z))
	}
}

func (g *Grid) meetDown(m *blockMap, k int) {
	if k+m.columns < len(m.all) {
		x, z := k%m.columns<<blockBits, k/m.columns<<blockBits+blockSide-1
		m.all[k].down = g.meet(m.all[k], m.all[k+m.columns], z*g.width+x, g.width, 1, min(blockSide, g.width-x))
	}
}

// meet lists the borders between two blocks. It walks n cells of a from i
// by step, each with its neighbour in b at the distance over.
func (g *Grid) meet(a, b *block, i, over, step, n int) []border {
	if len(a.first) == 0 || len(b.first) == 0 {
		return nil
	}
	var found [blockSide]border
	count, last := 0, -1 // last is the previous cell, while both sides are open
	for range n {
		j := i + over
		if g.blocked[i] || g.blocked[j] {
			last = -1
		} else {
			// The same two parts go on until a wall or another kind.
			if last < 0 || g.kind(last) != g.kind(i) || g.kind(last+over) != g.kind(j) {
				found[count] = border{a.part(g.within(int32(i))), b.part(g.within(int32(j)))}
				count++
			}
			last = i
		}
		i += step
	}
	return distinct(slices.Clone(found[:count]))
}

func distinct(b []border) []border {
	slices.SortFunc(b, func(a, b border) int { return (int(a.a)-int(b.a))<<16 + int(a.b) - int(b.b) })
	return slices.Clip(slices.Compact(b))
}

// regionMap returns the regions of the grid, whatever its size.
func (g *Grid) regionMap() *regionMap {
	if g.blocks == nil {
		return g.regions
	}
	// Grids that share blocks also share walls, areas and the ends of links.
	g.blocks.once.Do(func() { g.blocks.joined = g.joinBlocks() })
	return g.blocks.joined
}

// patchAt returns the patch of cell i, or 0 if it is blocked.
func (g *Grid) patchAt(m *regionMap, i int32) uint32 {
	if m.parts == nil {
		return m.patch[i]
	}
	if g.blocked[i] {
		return 0
	}
	c := g.cell(i)
	k := c.Z>>blockBits*g.blocks.columns + c.X>>blockBits
	return m.parts.patch[m.parts.base[k]+int32(g.blocks.all[k].part(g.within(i)))]
}

// joinBlocks merges the parts of all blocks into the patches, exits and
// regions that labelling the grid as a whole would find.
func (g *Grid) joinBlocks() *regionMap {
	all := g.blocks.all
	p := &parts{base: make([]int32, len(all)+1)}
	for k, b := range all {
		p.base[k+1] = p.base[k] + int32(len(b.first))
	}
	n := int(p.base[len(all)])
	first := make([]int32, 0, n)
	for _, b := range all {
		first = append(first, b.first...)
	}
	l := labelling.Get().(*labels)
	defer labelling.Put(l)
	l.parent = slices.Grow(l.parent[:0], n)[:n]
	for i := range l.parent {
		l.parent[i] = int32(i)
	}
	// borders visits every pair of parts that meet across two blocks.
	borders := func(visit func(a, b int32)) {
		for k, b := range all {
			for _, e := range b.right {
				visit(p.base[k]+int32(e.a), p.base[k+1]+int32(e.b))
			}
			for _, e := range b.down {
				visit(p.base[k]+int32(e.a), p.base[k+g.blocks.columns]+int32(e.b))
			}
		}
	}
	borders(func(a, b int32) {
		if g.kind(int(first[a])) == g.kind(int(first[b])) {
			l.join(a, b)
		}
	})
	// Number the patches by their first cell.
	for i := range first {
		root := l.find(int32(i))
		first[root] = min(first[root], first[i])
	}
	var order []int64 // first cell, then the part at the root
	for i := range first {
		if l.parent[i] == int32(i) {
			order = append(order, int64(first[i])<<32|int64(i))
		}
	}
	slices.Sort(order)
	m := &regionMap{parts: p, first: make([]int32, 1, len(order)+1)}
	m.first[0] = -1
	p.patch = make([]uint32, n)
	for _, o := range order {
		p.patch[int32(o)] = uint32(len(m.first))
		m.first = append(m.first, int32(o>>32))
	}
	for i := range p.patch {
		p.patch[i] = p.patch[l.find(int32(i))]
	}
	m.root = m.first
	if g.areas == nil && g.links == nil {
		return m
	}
	if g.areas != nil {
		meet := func(a, b int32) {
			if a, b := p.patch[a], p.patch[b]; a != b {
				m.exits = append(m.exits, exit{a, b, -1}, exit{b, a, -1})
			}
		}
		borders(meet)
		for k, b := range all {
			for _, e := range b.inner {
				meet(p.base[k]+int32(e.a), p.base[k]+int32(e.b))
			}
		}
	}
	g.joinRegions(m)
	return m
}
