//god3:sim

package nav

import (
	"fmt"
	"math"
	"slices"

	"github.com/trogonengine/core/exact"
)

// MeshConfig says how to bake a Mesh: where, how finely, and for what
// agent. Lengths are in metres and MaxSlope in radians.
type MeshConfig struct {
	// Bounds holds the mesh. Geometry beyond it still shapes the edges.
	Bounds Bounds
	// CellSize is the width of a voxel, CellHeight its height. A third of
	// the agent's radius and half the climb are good starts.
	CellSize, CellHeight float64
	// TileSize is the side of a tile in cells, from 8 to 256; 0 is 64.
	// A changed collider re-bakes only the tiles it reaches.
	TileSize int
	// The agent: how wide, how tall, the highest step it climbs and the
	// steepest slope it walks.
	AgentRadius, AgentHeight, MaxClimb, MaxSlope float64
	// MaxEdgeError is how far, in cells, a simplified wall may stray from
	// the voxels; 0 is 1.3.
	MaxEdgeError float64
}

// meshSetup is a MeshConfig in voxels.
type meshSetup struct {
	cfg            MeshConfig
	cs, ch         float64
	cellsX, cellsZ int32 // cells across the bounds
	top            int32 // layers across the bounds
	tile           int32
	tilesX, tilesZ int32
	height, climb  int32 // in layers
	radius, border int32 // in cells
	cos2, maxError float64
}

const (
	maxPolyVerts = 6
	maxCells     = 1 << 20
)

func (c MeshConfig) setup() (meshSetup, error) {
	st := meshSetup{cfg: c, cs: c.CellSize, ch: c.CellHeight, tile: int32(c.TileSize), maxError: c.MaxEdgeError}
	if st.tile == 0 {
		st.tile = 64
	}
	if st.maxError == 0 {
		st.maxError = 1.3
	}
	switch {
	case !c.Bounds.valid():
		return st, fmt.Errorf("invalid mesh bounds %v", c.Bounds)
	case !(c.CellSize > 0 && c.CellSize < 1e6) || !(c.CellHeight > 0 && c.CellHeight < 1e6):
		return st, fmt.Errorf("invalid cell size %v by %v", c.CellSize, c.CellHeight)
	case st.tile < 8 || st.tile > 256:
		return st, fmt.Errorf("tile size %d outside 8 to 256", c.TileSize)
	case !(c.AgentRadius >= 0 && c.AgentRadius < 1e6) || !(c.AgentHeight > 0 && c.AgentHeight < 1e6) || !(c.MaxClimb >= 0 && c.MaxClimb < 1e6):
		return st, fmt.Errorf("invalid agent of radius %v, height %v and climb %v", c.AgentRadius, c.AgentHeight, c.MaxClimb)
	case !(c.MaxSlope >= 0 && c.MaxSlope < math.Pi/2):
		return st, fmt.Errorf("max slope %v outside 0 to π/2", c.MaxSlope)
	case !(st.maxError > 0 && st.maxError < 1e3):
		return st, fmt.Errorf("invalid edge error %v", c.MaxEdgeError)
	}
	size := c.Bounds.Max.sub(c.Bounds.Min)
	x, y, z := math.Ceil(size.X/st.cs), math.Ceil(size.Y/st.ch), math.Ceil(size.Z/st.cs)
	if x > maxCells || y > maxCells || z > maxCells {
		return st, fmt.Errorf("bounds span more than %d voxels", maxCells)
	}
	st.cellsX, st.top, st.cellsZ = int32(x), int32(y), int32(z)
	st.tilesX, st.tilesZ = (st.cellsX+st.tile-1)/st.tile, (st.cellsZ+st.tile-1)/st.tile
	if int(st.tilesX)*int(st.tilesZ) > math.MaxUint16 {
		return st, fmt.Errorf("%d by %d tiles is more than %d", st.tilesX, st.tilesZ, math.MaxUint16)
	}
	st.height = int32(math.Ceil(c.AgentHeight / st.ch))
	st.climb = int32(math.Floor(c.MaxClimb / st.ch))
	st.radius = int32(math.Ceil(c.AgentRadius / st.cs))
	st.border = st.radius + 3
	cos := exact.Cos(c.MaxSlope)
	st.cos2 = float64(cos * cos)
	return st, nil
}

func (st *meshSetup) voxel(p Vec3) Vec3 {
	b := st.cfg.Bounds.Min
	return Vec3{(p.X - b.X) / st.cs, (p.Y - b.Y) / st.ch, (p.Z - b.Z) / st.cs}
}

// world turns a place in voxels back into metres.
func (st *meshSetup) world(v Vec3) Vec3 {
	b := st.cfg.Bounds.Min
	return Vec3{b.X + float64(v.X*st.cs), b.Y + float64(v.Y*st.ch), b.Z + float64(v.Z*st.cs)}
}

// tileCells returns the first cell of a tile and its size in cells.
func (st *meshSetup) tileCells(tx, tz int32) (ox, oz, w, d int32) {
	ox, oz = tx*st.tile, tz*st.tile
	return ox, oz, min(st.tile, st.cellsX-ox), min(st.tile, st.cellsZ-oz)
}

// A heightfield holds the solid spans of each column of a tile and its
// border, a linked list per column from the bottom up.
type hfSpan struct {
	smin, smax int32
	next       int32 // -1 ends the column
	area       uint8 // 0 where nothing stands on top
}

type heightfield struct {
	w, d   int32 // columns, border included
	ox, oz int32 // the global cell of column 0
	top    int32
	heads  []int32
	spans  []hfSpan
	free   int32
}

func newHeightfield(work *bakeWork, ox, oz, w, d, top int32) *heightfield {
	work.heads = resize(work.heads, int(w*d))
	hf := &heightfield{w: w, d: d, ox: ox, oz: oz, top: top, heads: work.heads, spans: work.spans[:0], free: -1}
	for i := range hf.heads {
		hf.heads[i] = -1
	}
	return hf
}

// resize returns s with n elements of any value, in the same memory if it
// has room.
func resize[T any](s []T, n int) []T { return slices.Grow(s[:0], n)[:n] }

// addSpan merges a span into its column. The top of the merged span
// takes the area of whichever was higher; within thr layers of each other
// the walkable or later kind wins.
func (hf *heightfield) addSpan(col int32, smin, smax int32, area uint8, thr int32) {
	prev, cur := int32(-1), hf.heads[col]
	for cur != -1 {
		c := hf.spans[cur]
		if c.smin > smax {
			break
		}
		if c.smax < smin {
			prev, cur = cur, c.next
			continue
		}
		switch {
		case c.smax > smax+thr:
			area = c.area
		case smax > c.smax+thr:
		default:
			area = max(area, c.area)
		}
		smin, smax = min(smin, c.smin), max(smax, c.smax)
		next := c.next
		hf.spans[cur].next, hf.free = hf.free, cur
		if prev == -1 {
			hf.heads[col] = next
		} else {
			hf.spans[prev].next = next
		}
		cur = next
	}
	s := hfSpan{smin: smin, smax: smax, next: cur, area: area}
	i := hf.free
	if i == -1 {
		i = int32(len(hf.spans))
		hf.spans = append(hf.spans, s)
	} else {
		hf.free = hf.spans[i].next
		hf.spans[i] = s
	}
	if prev == -1 {
		hf.heads[col] = i
	} else {
		hf.spans[prev].next = i
	}
}

// clampFloor converts after clamping, as out-of-range conversions differ
// from one processor to the next.
func clampFloor(f float64, lo, hi int32) int32 {
	if !(f > float64(lo)) {
		return lo
	}
	if f >= float64(hi) {
		return hi
	}
	return int32(math.Floor(f))
}

func clampCeil(f float64, lo, hi int32) int32 {
	if !(f > float64(lo)) {
		return lo
	}
	if f >= float64(hi) {
		return hi
	}
	return int32(math.Ceil(f))
}

func axis(v Vec3, a int) float64 {
	if a == 0 {
		return v.X
	}
	return v.Z
}

func setAxis(v *Vec3, a int, f float64) {
	if a == 0 {
		v.X = f
	} else {
		v.Z = f
	}
}

// clip keeps the part of a convex polygon on one side of the plane where
// the axis is at: above it, or below it.
func clip(in []Vec3, out *[12]Vec3, a int, at float64, above bool) []Vec3 {
	if len(in) == 0 {
		return nil
	}
	n := 0
	p := &in[0]
	first := axis(*p, a) - at
	if !above {
		first = -first
	}
	dp := first
	for i := range in {
		q, dq := &in[0], first
		if i+1 < len(in) {
			q = &in[i+1]
			if dq = axis(*q, a) - at; !above {
				dq = -dq
			}
		}
		if dp >= 0 {
			out[n] = *p
			n++
		}
		if dp > 0 && dq < 0 || dp < 0 && dq > 0 {
			r := p.add(q.sub(*p).scale(dp / (dp - dq)))
			setAxis(&r, a, at)
			out[n] = r
			n++
		}
		p, dp = q, dq
	}
	return out[:n]
}

// cover returns the cells from first to n-1 after it that the range from
// lo to hi touches. A range that ends on the side of a cell does not touch
// the cell beyond, unless it is that side.
func cover(lo, hi float64, first, n int32) (int32, int32, bool) {
	f0 := math.Floor(lo)
	f1 := max(f0, math.Ceil(hi)-1)
	if !(f1 >= float64(first) && f0 <= float64(first+n-1)) {
		return 0, 0, false
	}
	return int32(max(f0, float64(first))), int32(min(f1, float64(first+n-1))), true
}

// rasterize calls put for each column of the field that the triangle
// covers, with the layers it spans there. Each column is cut from the
// whole triangle, so a tile sees the same spans as its neighbour does in
// their shared border.
func (hf *heightfield) rasterize(t *vtri, put func(col int32, ylo, yhi float64)) {
	lo := Vec3{min(t.v[0].X, t.v[1].X, t.v[2].X), 0, min(t.v[0].Z, t.v[1].Z, t.v[2].Z)}
	hi := Vec3{max(t.v[0].X, t.v[1].X, t.v[2].X), 0, max(t.v[0].Z, t.v[1].Z, t.v[2].Z)}
	z0, z1, ok := cover(lo.Z, hi.Z, hf.oz, hf.d)
	if !ok {
		return
	}
	var rowBuf, cellBuf, tmp [12]Vec3
	for z := z0; z <= z1; z++ {
		row := clip(t.v[:], &tmp, 1, float64(z), true)
		row = clip(row, &rowBuf, 1, float64(z+1), false)
		if len(row) < 3 {
			continue
		}
		rlo, rhi := row[0].X, row[0].X
		for _, p := range row[1:] {
			rlo, rhi = min(rlo, p.X), max(rhi, p.X)
		}
		x0, x1, ok := cover(rlo, rhi, hf.ox, hf.w)
		if !ok {
			continue
		}
		for x := x0; x <= x1; x++ {
			cell := clip(row, &tmp, 0, float64(x), true)
			cell = clip(cell, &cellBuf, 0, float64(x+1), false)
			if len(cell) < 3 {
				continue
			}
			ylo, yhi := cell[0].Y, cell[0].Y
			for _, p := range cell[1:] {
				ylo, yhi = min(ylo, p.Y), max(yhi, p.Y)
			}
			if yhi < 0 || ylo > float64(hf.top) {
				continue
			}
			put((z-hf.oz)*hf.w+x-hf.ox, ylo, yhi)
		}
	}
}

// raster fills the field of one tile with the solids that reach it.
func (st *meshSetup) raster(work *bakeWork, solids []preparedSolid, ox, oz, w, d int32) *heightfield {
	b := st.border
	hf := newHeightfield(work, ox-b, oz-b, w+2*b, d+2*b, st.top)
	// A column of acc holds something for the current solid only while its
	// stamp is mark, which never repeats within a bake.
	acc, stamp := work.acc, work.stamp
	if len(acc) < len(hf.heads) {
		acc, stamp = make([]convexColumn, len(hf.heads)), make([]uint32, len(hf.heads))
		work.acc, work.stamp, work.mark = acc, stamp, 0
	}
	for si := range solids {
		s := &solids[si]
		if s.max.X < float64(hf.ox) || s.min.X > float64(hf.ox+hf.w) || s.max.Z < float64(hf.oz) || s.min.Z > float64(hf.oz+hf.d) ||
			s.max.Y < 0 || s.min.Y > float64(hf.top) {
			continue
		}
		switch s.mode {
		case rasterSurface, rasterGround:
			for ti := range s.tris {
				t := &s.tris[ti]
				area := s.area
				if !t.walk {
					area = 0
				}
				hf.rasterize(t, func(col int32, ylo, yhi float64) {
					smin := clampFloor(ylo, 0, hf.top)
					if s.mode == rasterGround {
						smin = 0
					}
					hf.addSpan(col, smin, clampCeil(yhi, smin+1, hf.top+1), area, st.climb)
				})
			}
		case rasterConvex:
			// The faces bound a solid: fill each column from the lowest
			// face to the highest, which decides whether it is walkable.
			work.mark++
			mark, cols := work.mark, work.cols[:0]
			for ti := range s.tris {
				t := &s.tris[ti]
				hf.rasterize(t, func(col int32, ylo, yhi float64) {
					// A solid is as thick as it is: no layer is added
					// to make a flat face one layer thick.
					smin, smax := clampFloor(ylo, 0, hf.top), clampCeil(yhi, 0, hf.top+1)
					c := &acc[col]
					if stamp[col] != mark {
						stamp[col] = mark
						*c = convexColumn{smin, smax, t.walk}
						cols = append(cols, col)
						return
					}
					c.smin = min(c.smin, smin)
					if smax > c.smax {
						c.smax, c.walk = smax, t.walk
					} else if smax == c.smax {
						c.walk = c.walk || t.walk
					}
				})
			}
			for _, col := range cols {
				c := acc[col]
				area := s.area
				if !c.walk {
					area = 0
				}
				hf.addSpan(col, c.smin, max(c.smax, c.smin+1), area, st.climb)
			}
			work.cols = cols
		}
	}
	work.spans = hf.spans
	return hf
}

type convexColumn struct {
	smin, smax int32
	walk       bool
}

const openTop = math.MaxInt32 / 2

func (hf *heightfield) ceiling(s hfSpan) int32 {
	if s.next == -1 {
		return openTop
	}
	return hf.spans[s.next].smin
}

// filter clears the walkable tops that an agent cannot use, as Recast
// does: it steps onto low obstacles, keeps off ledges and out of spaces
// too low for it.
func (hf *heightfield) filter(height, climb int32) {
	// Low obstacles: an unwalkable top just above a walkable one.
	for col := range hf.heads {
		prevWalk, prevArea, prevTop := false, uint8(0), int32(0)
		for i := hf.heads[col]; i != -1; i = hf.spans[i].next {
			s := &hf.spans[i]
			walk := s.area != 0
			if !walk && prevWalk && s.smax-prevTop <= climb {
				s.area = prevArea
			}
			prevWalk, prevArea, prevTop = walk, s.area, s.smax
		}
	}
	// Ledges: a drop beyond the climb to any side, or neighbours that
	// differ by more than the climb among themselves.
	for z := range hf.d {
		for x := range hf.w {
			for i := hf.heads[z*hf.w+x]; i != -1; i = hf.spans[i].next {
				s := &hf.spans[i]
				if s.area == 0 {
					continue
				}
				bot, top := s.smax, hf.ceiling(*s)
				lowest := int32(openTop)
				lo, hi := s.smax, s.smax
				for dir := range 4 {
					nx, nz := x+dirX(dir), z+dirZ(dir)
					if nx < 0 || nz < 0 || nx >= hf.w || nz >= hf.d {
						lowest = min(lowest, -climb-bot)
						continue
					}
					head := hf.heads[nz*hf.w+nx]
					nbot, ntop := -climb, int32(openTop)
					if head != -1 {
						ntop = hf.spans[head].smin
					}
					if min(top, ntop)-max(bot, nbot) > height {
						lowest = min(lowest, nbot-bot)
					}
					for j := head; j != -1; j = hf.spans[j].next {
						n := hf.spans[j]
						nbot, ntop = n.smax, hf.ceiling(n)
						if min(top, ntop)-max(bot, nbot) > height {
							lowest = min(lowest, nbot-bot)
							if abs32(nbot-bot) <= climb {
								lo, hi = min(lo, nbot), max(hi, nbot)
							}
						}
					}
				}
				if lowest < -climb || hi-lo > climb {
					s.area = 0
				}
			}
		}
	}
	// Low ceilings.
	for col := range hf.heads {
		for i := hf.heads[col]; i != -1; i = hf.spans[i].next {
			if s := &hf.spans[i]; hf.ceiling(*s)-s.smax < height {
				s.area = 0
			}
		}
	}
}

func abs32(n int32) int32 {
	if n < 0 {
		return -n
	}
	return n
}

// Directions are -X, +Z, +X and -Z, each a quarter turn clockwise from the
// last when seen from above.
func dirX(dir int) int32 { return [4]int32{-1, 0, 1, 0}[dir] }
func dirZ(dir int) int32 { return [4]int32{0, 1, 0, -1}[dir] }

// A compact field holds the open space above each walkable top.
type cspan struct {
	y, h int32    // the floor and the room above it, in layers
	con  [4]int32 // the neighbour's index in its column, or -1
	reg  uint32
	area uint8
}

type compact struct {
	w, d   int32
	first  []int32 // per column, the index of its first span; one more at the end
	spans  []cspan
	border int32
}

func (c *compact) neighbour(x, z int32, s *cspan, dir int) int32 {
	return c.first[(z+dirZ(dir))*c.w+x+dirX(dir)] + s.con[dir]
}

func (hf *heightfield) compact(work *bakeWork, height, climb, border int32) *compact {
	c := &compact{w: hf.w, d: hf.d, first: resize(work.first, len(hf.heads)+1), spans: work.cspans[:0], border: border}
	for col := range hf.heads {
		c.first[col] = int32(len(c.spans))
		for i := hf.heads[col]; i != -1; i = hf.spans[i].next {
			if s := hf.spans[i]; s.area != 0 {
				c.spans = append(c.spans, cspan{y: s.smax, h: hf.ceiling(s) - s.smax, area: s.area, con: [4]int32{-1, -1, -1, -1}})
			}
		}
	}
	c.first[len(hf.heads)] = int32(len(c.spans))
	work.first, work.cspans = c.first, c.spans
	for z := range c.d {
		for x := range c.w {
			col := z*c.w + x
			for i := c.first[col]; i < c.first[col+1]; i++ {
				s := &c.spans[i]
				for dir := range 4 {
					nx, nz := x+dirX(dir), z+dirZ(dir)
					if nx < 0 || nz < 0 || nx >= c.w || nz >= c.d {
						continue
					}
					ncol := nz*c.w + nx
					for k := c.first[ncol]; k < c.first[ncol+1]; k++ {
						n := &c.spans[k]
						bot, top := max(s.y, n.y), min(s.y+s.h, n.y+n.h)
						if top-bot >= height && abs32(n.y-s.y) <= climb {
							s.con[dir] = k - c.first[ncol]
							break
						}
					}
				}
			}
		}
	}
	return c
}

// erode clears every span closer than radius cells to an edge, with the
// chamfer distance of Recast: 2 per step, 3 per diagonal.
func (c *compact) erode(work *bakeWork, radius int32) {
	if radius == 0 {
		return
	}
	dist := resize(work.dist, len(c.spans))
	work.dist = dist
	for z := range c.d {
		for x := range c.w {
			col := z*c.w + x
			for i := c.first[col]; i < c.first[col+1]; i++ {
				s := &c.spans[i]
				dist[i] = 1 << 24
				n := 0
				for dir := range 4 {
					if s.con[dir] != -1 && c.spans[c.neighbour(x, z, s, dir)].area != 0 {
						n++
					}
				}
				if n != 4 || s.area == 0 {
					dist[i] = 0
				}
			}
		}
	}
	relax := func(x, z, i int32, a, b int) {
		s := &c.spans[i]
		if s.con[a] == -1 {
			return
		}
		ai := c.neighbour(x, z, s, a)
		dist[i] = min(dist[i], dist[ai]+2)
		as := &c.spans[ai]
		if as.con[b] != -1 {
			dist[i] = min(dist[i], dist[c.neighbour(x+dirX(a), z+dirZ(a), as, b)]+3)
		}
	}
	for z := range c.d {
		for x := range c.w {
			col := z*c.w + x
			for i := c.first[col]; i < c.first[col+1]; i++ {
				relax(x, z, i, 0, 3)
				relax(x, z, i, 3, 2)
			}
		}
	}
	for z := c.d - 1; z >= 0; z-- {
		for x := c.w - 1; x >= 0; x-- {
			col := z*c.w + x
			for i := c.first[col]; i < c.first[col+1]; i++ {
				relax(x, z, i, 2, 1)
				relax(x, z, i, 1, 0)
			}
		}
	}
	for i := range c.spans {
		if dist[i] < 2*radius {
			c.spans[i].area = 0
		}
	}
}

// Region ids of the border that surrounds a tile carry regBorder.
const (
	regBorder = 1 << 20
	regMask   = 1<<21 - 1
)

// regions splits the walkable spans into monotone regions: each crosses a
// row of cells in one run, so none has a hole.
func (c *compact) regions() error {
	b := c.border
	id := uint32(1)
	paint := func(x0, x1, z0, z1 int32) {
		for z := z0; z < z1; z++ {
			for x := x0; x < x1; x++ {
				col := z*c.w + x
				for i := c.first[col]; i < c.first[col+1]; i++ {
					if c.spans[i].area != 0 {
						c.spans[i].reg = id | regBorder
					}
				}
			}
		}
		id++
	}
	if b > 0 {
		paint(0, min(b, c.w), 0, c.d)
		paint(max(c.w-b, 0), c.w, 0, c.d)
		paint(0, c.w, 0, min(b, c.d))
		paint(0, c.w, max(c.d-b, 0), c.d)
	}
	type sweep struct {
		id, nei uint32
		ns      int32
	}
	const noNei = math.MaxUint32
	var sweeps []sweep
	var prev []int32
	for z := b; z < c.d-b; z++ {
		if cap(prev) < int(id)+1 {
			prev = make([]int32, id+1, 2*id+1)
		}
		prev = prev[:id+1]
		clear(prev)
		rid := uint32(1)
		for x := b; x < c.w-b; x++ {
			col := z*c.w + x
			for i := c.first[col]; i < c.first[col+1]; i++ {
				s := &c.spans[i]
				if s.area == 0 {
					continue
				}
				prevID := uint32(0)
				if s.con[0] != -1 {
					if a := &c.spans[c.neighbour(x, z, s, 0)]; a.reg&regBorder == 0 && a.area == s.area {
						prevID = a.reg
					}
				}
				if prevID == 0 {
					prevID = rid
					rid++
					if int(prevID) >= len(sweeps) {
						sweeps = append(sweeps, make([]sweep, int(prevID)+1-len(sweeps))...)
					}
					sweeps[prevID] = sweep{}
				}
				if s.con[3] != -1 {
					if a := &c.spans[c.neighbour(x, z, s, 3)]; a.reg != 0 && a.reg&regBorder == 0 && a.area == s.area {
						nr := a.reg
						if sw := &sweeps[prevID]; sw.nei == 0 || sw.nei == nr {
							sw.nei = nr
							sw.ns++
							prev[nr]++
						} else {
							sw.nei = noNei
						}
					}
				}
				s.reg = prevID
			}
		}
		for i := uint32(1); i < rid; i++ {
			sw := &sweeps[i]
			if sw.nei != noNei && sw.nei != 0 && prev[sw.nei] == sw.ns {
				sw.id = sw.nei
			} else {
				sw.id = id
				id++
			}
		}
		if id >= regBorder {
			return fmt.Errorf("a tile has more than %d regions", regBorder)
		}
		for x := b; x < c.w-b; x++ {
			col := z*c.w + x
			for i := c.first[col]; i < c.first[col+1]; i++ {
				if s := &c.spans[i]; s.reg > 0 && s.reg < rid && s.reg&regBorder == 0 {
					s.reg = sweeps[s.reg].id
				}
			}
		}
	}
	return nil
}
