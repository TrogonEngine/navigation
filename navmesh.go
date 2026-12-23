//god3:sim

package nav

import (
	"encoding/binary"
	"fmt"
	"math"
	"slices"
	"sync/atomic"
)

// Mesh is a navigation mesh: convex polygons over the ground an agent can
// stand on, baked from solids in tiles. Like Grid it is immutable: Rebake
// returns a changed copy that shares the tiles it kept.
//
// The same solids and configuration bake the same mesh, to the last bit of
// MarshalBinary, on every processor.
type Mesh struct {
	st    *meshSetup
	kinds []string // kinds[0] is plain ground
	tiles []meshTile
	base  []int32 // per tile, the number of polygons in the tiles before it
	line  *lineage
}

// lineage numbers the bakes of a mesh and of every mesh rebaked from it,
// so that no two of them share a revision.
type lineage struct{ last atomic.Uint64 }

// PolyRef names a polygon of a Mesh: its tile, in row-major order, and its
// index in the tile.
type PolyRef uint32

// NoPoly is the PolyRef of no polygon.
const NoPoly PolyRef = math.MaxUint32

func makeRef(tile, poly int32) PolyRef { return PolyRef(uint32(tile)<<16 | uint32(poly)) }
func (r PolyRef) tile() int32          { return int32(r >> 16) }
func (r PolyRef) poly() int32          { return int32(r & 0xffff) }

// A link leads from an edge of a polygon to a neighbour. One that crosses
// to another tile may cover only part of the edge: from lo to hi cells
// along the side of the tile.
type meshLink struct {
	to     PolyRef
	edge   uint8
	part   bool
	lo, hi int32
}

type meshTile struct {
	data  *tileData
	first []int32 // per polygon, its first link; one more at the end
	links []meshLink
	// rev changes whenever the tile or its links do.
	rev uint64
}

// BakeMesh voxelizes the solids within cfg.Bounds and builds the mesh for
// one agent, tile by tile: the voxels an agent can stand on, less those
// within its radius of an edge, a drop or a low ceiling, split into regions
// whose outlines become polygons.
func BakeMesh(cfg MeshConfig, solids []Solid) (Mesh, error) {
	st, err := cfg.setup()
	if err != nil {
		return Mesh{}, err
	}
	m := Mesh{st: &st, kinds: []string{""}, tiles: make([]meshTile, st.tilesX*st.tilesZ), line: &lineage{}}
	prepared, err := m.prepare(solids, nil)
	if err != nil {
		return Mesh{}, err
	}
	var work bakeWork
	for i := range m.tiles {
		if m.tiles[i].data, err = st.bakeTile(&work, prepared, int32(i)%st.tilesX, int32(i)/st.tilesX); err != nil {
			return Mesh{}, err
		}
	}
	m.number()
	for i := range m.tiles {
		m.link(int32(i))
	}
	return m, nil
}

// prepare checks the solids and adds their kinds of ground to the mesh. It
// may leave out what r does not reach; a nil r keeps everything.
func (m *Mesh) prepare(solids []Solid, r *tileReach) ([]preparedSolid, error) {
	out := make([]preparedSolid, 0, len(solids))
	for i := range solids {
		s := &solids[i]
		if err := s.check(); err != nil {
			return nil, fmt.Errorf("solid %d: %w", i, err)
		}
		k := slices.Index(m.kinds, s.Area)
		if k < 0 {
			if k = len(m.kinds); k >= math.MaxUint8 {
				return nil, fmt.Errorf("solid %d (%q): more than %d kinds", i, s.Area, math.MaxUint8-1)
			}
			m.kinds = append(m.kinds, s.Area)
		}
		if p := s.prepare(m.st, uint8(k+1), m.st.cos2, r); len(p.tris) > 0 {
			out = append(out, p)
		}
	}
	return out, nil
}

func (m *Mesh) number() {
	m.base = make([]int32, len(m.tiles)+1)
	for i, t := range m.tiles {
		m.base[i+1] = m.base[i] + int32(len(t.data.polys))
	}
}

// Rebake bakes again the tiles that geometry within changed can reach,
// from the solids as they are now, and keeps the rest. Pass the bounds of
// a collider before and after it moved, or of one added or removed. The
// tiles it rebuilds, and their neighbours, get new revisions.
//
// A kind of ground new to the mesh is added after the others, so the mesh
// may name its kinds in another order than a fresh bake would.
func (m Mesh) Rebake(solids []Solid, changed Bounds) (Mesh, error) {
	if m.st == nil {
		return m, fmt.Errorf("rebake of a zero mesh")
	}
	if !changed.Min.finite() || !changed.Max.finite() {
		return m, fmt.Errorf("invalid changed bounds %v", changed)
	}
	st := m.st
	lo, hi := st.voxel(changed.Min), st.voxel(changed.Max)
	b := float64(st.border)
	var dirty []int32
	r := tileReach{math.Inf(1), math.Inf(-1), math.Inf(1), math.Inf(-1)}
	for i := range m.tiles {
		ox, oz, w, d := st.tileCells(int32(i)%st.tilesX, int32(i)/st.tilesX)
		if hi.X >= float64(ox)-b && lo.X <= float64(ox+w)+b && hi.Z >= float64(oz)-b && lo.Z <= float64(oz+d)+b {
			dirty = append(dirty, int32(i))
			r.add(ox-st.border, oz-st.border, w+2*st.border, d+2*st.border)
		}
	}
	if len(dirty) == 0 {
		return m, nil
	}
	n := Mesh{st: st, kinds: slices.Clone(m.kinds), tiles: slices.Clone(m.tiles), line: m.line}
	prepared, err := n.prepare(solids, &r)
	if err != nil {
		return m, err
	}
	var work bakeWork
	relink := make([]bool, len(n.tiles))
	for _, i := range dirty {
		tx, tz := i%st.tilesX, i/st.tilesX
		if n.tiles[i].data, err = st.bakeTile(&work, prepared, tx, tz); err != nil {
			return m, err
		}
		relink[i] = true
		for dir := range 4 {
			if j, ok := n.neighbourTile(i, dir); ok {
				relink[j] = true
			}
		}
	}
	n.number()
	for i, stale := range relink {
		if stale {
			n.link(int32(i))
		}
	}
	return n, nil
}

func (m *Mesh) neighbourTile(i int32, dir int) (int32, bool) {
	tx, tz := i%m.st.tilesX+dirX(dir), i/m.st.tilesX+dirZ(dir)
	if tx < 0 || tz < 0 || tx >= m.st.tilesX || tz >= m.st.tilesZ {
		return 0, false
	}
	return tz*m.st.tilesX + tx, true
}

// vert returns vertex k of a tile in voxels of the whole mesh.
func (td *tileData) vert(k uint16) Vec3 {
	return Vec3{float64(td.ox + td.verts[3*int(k)]), float64(td.verts[3*int(k)+1]), float64(td.oz + td.verts[3*int(k)+2])}
}

// edge returns the ends of edge j of a polygon, counter-clockwise.
func (td *tileData) edge(p *tilePoly, j int) (Vec3, Vec3) {
	return td.vert(p.v[j]), td.vert(p.v[(j+1)%int(p.n)])
}

// link rebuilds the links of tile i: to its own polygons, and over its
// sides to the polygons of its neighbours whose edges overlap.
func (m *Mesh) link(i int32) {
	t := &m.tiles[i]
	td := t.data
	t.first = make([]int32, len(td.polys)+1)
	t.links = nil
	for pi := range td.polys {
		t.first[pi] = int32(len(t.links))
		p := &td.polys[pi]
		for j := range int(p.n) {
			nei := p.nei[j]
			switch {
			case nei == 0:
			case nei < portalFlag:
				t.links = append(t.links, meshLink{to: makeRef(i, int32(nei)-1), edge: uint8(j)})
			default:
				dir := int(nei & 3)
				ni, ok := m.neighbourTile(i, dir)
				if !ok {
					continue
				}
				a, b := td.edge(p, j)
				ax := 2 // the axis along the side
				if dir == 1 || dir == 3 {
					ax = 0
				}
				alo, ahi := min(coord(a, ax), coord(b, ax)), max(coord(a, ax), coord(b, ax))
				nd := m.tiles[ni].data
				back := uint16(portalFlag | (dir+2)&3)
				for qi := range nd.polys {
					q := &nd.polys[qi]
					for k := range int(q.n) {
						if q.nei[k] != back {
							continue
						}
						c, d := nd.edge(q, k)
						lo, hi := max(alo, min(coord(c, ax), coord(d, ax))), min(ahi, max(coord(c, ax), coord(d, ax)))
						if hi <= lo {
							continue
						}
						mid := float64((lo + hi) * 0.5)
						if math.Abs(along(a, b, ax, mid).Y-along(c, d, ax, mid).Y) > float64(m.st.climb+1) {
							continue
						}
						t.links = append(t.links, meshLink{to: makeRef(ni, int32(qi)), edge: uint8(j), part: true, lo: int32(lo), hi: int32(hi)})
					}
				}
			}
		}
	}
	t.first[len(td.polys)] = int32(len(t.links))
	t.rev = m.line.last.Add(1)
}

func coord(v Vec3, ax int) float64 {
	if ax == 0 {
		return v.X
	}
	return v.Z
}

// along returns the point of the segment from a to b whose coordinate on
// axis ax is at.
func along(a, b Vec3, ax int, at float64) Vec3 {
	span := coord(b, ax) - coord(a, ax)
	if span == 0 {
		return a
	}
	return a.add(b.sub(a).scale((at - coord(a, ax)) / span))
}

// portal returns the ends of the way through a link, to the right and to
// the left of an agent that leaves the polygon by it.
func (m *Mesh) portal(td *tileData, p *tilePoly, l *meshLink) (right, left Vec3) {
	a, b := td.edge(p, int(l.edge))
	if !l.part {
		return a, b
	}
	ax := 0
	if a.X == b.X {
		ax = 2
	}
	lo, hi := along(a, b, ax, float64(l.lo)), along(a, b, ax, float64(l.hi))
	if coord(a, ax) < coord(b, ax) {
		return lo, hi
	}
	return hi, lo
}

func (m *Mesh) poly(r PolyRef) (*meshTile, *tileData, *tilePoly, bool) {
	if m.st == nil || r == NoPoly || int(r.tile()) >= len(m.tiles) {
		return nil, nil, nil, false
	}
	t := &m.tiles[r.tile()]
	if int(r.poly()) >= len(t.data.polys) {
		return nil, nil, nil, false
	}
	return t, t.data, &t.data.polys[r.poly()], true
}

func (m *Mesh) index(r PolyRef) int32 { return m.base[r.tile()] + r.poly() }

// Polys returns the number of polygons.
func (m Mesh) Polys() int {
	if m.st == nil {
		return 0
	}
	return int(m.base[len(m.tiles)])
}

// Refs appends the PolyRef of every polygon, tile by tile.
func (m Mesh) Refs(dst []PolyRef) []PolyRef {
	for i, t := range m.tiles {
		for p := range t.data.polys {
			dst = append(dst, makeRef(int32(i), int32(p)))
		}
	}
	return dst
}

// Polygon appends the corners of a polygon, counter-clockwise seen from
// above, and returns its kind of ground.
func (m Mesh) Polygon(r PolyRef, dst []Vec3) ([]Vec3, string) {
	_, td, p, ok := m.poly(r)
	if !ok {
		return dst, ""
	}
	for i := range int(p.n) {
		dst = append(dst, m.st.world(td.vert(p.v[i])))
	}
	return dst, m.kinds[p.kind]
}

// Neighbours appends the polygons that a polygon links to.
func (m Mesh) Neighbours(r PolyRef, dst []PolyRef) []PolyRef {
	t, _, _, ok := m.poly(r)
	if !ok {
		return dst
	}
	for _, l := range t.links[t.first[r.poly()]:t.first[r.poly()+1]] {
		dst = append(dst, l.to)
	}
	return dst
}

// Tiles returns the number of tiles along X and Z.
func (m Mesh) Tiles() (x, z int) {
	if m.st == nil {
		return 0, 0
	}
	return int(m.st.tilesX), int(m.st.tilesZ)
}

// TileAt returns the tile that holds p, if any.
func (m Mesh) TileAt(p Vec3) (x, z int, ok bool) {
	if m.st == nil {
		return 0, 0, false
	}
	v := m.st.voxel(p)
	tx, tz := math.Floor(v.X/float64(m.st.tile)), math.Floor(v.Z/float64(m.st.tile))
	if !(tx >= 0 && tz >= 0 && tx < float64(m.st.tilesX) && tz < float64(m.st.tilesZ)) {
		return 0, 0, false
	}
	return int(tx), int(tz), true
}

// TileRevision identifies the bake of a tile and of its links among the
// meshes rebaked from one BakeMesh. It changes whenever Rebake touches the
// tile. Revisions are not part of the baked data.
func (m Mesh) TileRevision(x, z int) uint64 {
	if m.st == nil || x < 0 || z < 0 || x >= int(m.st.tilesX) || z >= int(m.st.tilesZ) {
		return 0
	}
	return m.tiles[z*int(m.st.tilesX)+x].rev
}

// MarshalBinary encodes the configuration, the kinds of ground and every
// tile with its polygons and links. Equal meshes encode to equal bytes.
func (m Mesh) MarshalBinary() ([]byte, error) {
	if m.st == nil {
		return nil, fmt.Errorf("zero mesh")
	}
	le := binary.LittleEndian
	b := []byte("TNAV")
	f := func(v float64) { b = le.AppendUint64(b, math.Float64bits(v)) }
	u := func(v int32) { b = le.AppendUint32(b, uint32(v)) }
	c := m.st.cfg
	for _, v := range []float64{c.Bounds.Min.X, c.Bounds.Min.Y, c.Bounds.Min.Z, c.Bounds.Max.X, c.Bounds.Max.Y, c.Bounds.Max.Z,
		m.st.cs, m.st.ch, c.AgentRadius, c.AgentHeight, c.MaxClimb, c.MaxSlope, m.st.maxError} {
		f(v)
	}
	u(m.st.tile)
	u(m.st.tilesX)
	u(m.st.tilesZ)
	u(int32(len(m.kinds)))
	for _, k := range m.kinds {
		u(int32(len(k)))
		b = append(b, k...)
	}
	for _, t := range m.tiles {
		td := t.data
		u(int32(len(td.verts) / 3))
		for _, v := range td.verts {
			u(v)
		}
		u(int32(len(td.polys)))
		for _, p := range td.polys {
			b = append(b, p.n, p.kind)
			for i := range int(p.n) {
				b = le.AppendUint16(b, p.v[i])
				b = le.AppendUint16(b, p.nei[i])
			}
		}
		u(int32(len(t.links)))
		for pi := range td.polys {
			u(t.first[pi+1] - t.first[pi])
		}
		for _, l := range t.links {
			b = le.AppendUint32(b, uint32(l.to))
			b = append(b, l.edge)
			if l.part {
				b = append(b, 1)
				u(l.lo)
				u(l.hi)
			} else {
				b = append(b, 0)
			}
		}
	}
	return b, nil
}
