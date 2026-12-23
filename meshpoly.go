//god3:sim

package nav

import "fmt"

// Neighbour codes of a polygon edge: 0 is a wall, 1 to portalFlag-1 the
// polygon of the same tile one less, and portalFlag plus a direction an
// edge on the side of the tile, which links to the tile beyond.
const portalFlag = 0x8000

type tilePoly struct {
	v    [maxPolyVerts]uint16
	nei  [maxPolyVerts]uint16
	n    uint8
	kind uint8 // index in Mesh kinds
}

// tileData is the immutable bake of one tile. Vertices are in cells from
// the tile's first cell along X and Z, and in layers from the bottom of the
// bounds along Y. Polygons run counter-clockwise seen from above.
type tileData struct {
	tx, tz, ox, oz, w, d int32
	verts                []int32 // x, y, z
	polys                []tilePoly
	boxes                [][6]int32 // per polygon: min x, y, z, max x, y, z
}

// Integer predicates on the XZ plane, as in Recast's polygon mesh. Here
// left means clockwise from above; the polygons are turned at the end.
func iarea2(a, b, c [3]int32) int64 {
	return int64(b[0]-a[0])*int64(c[2]-a[2]) - int64(c[0]-a[0])*int64(b[2]-a[2])
}
func ileft(a, b, c [3]int32) bool      { return iarea2(a, b, c) < 0 }
func ileftOn(a, b, c [3]int32) bool    { return iarea2(a, b, c) <= 0 }
func icollinear(a, b, c [3]int32) bool { return iarea2(a, b, c) == 0 }
func ivequal(a, b [3]int32) bool       { return a[0] == b[0] && a[2] == b[2] }

func intersectProp(a, b, c, d [3]int32) bool {
	if icollinear(a, b, c) || icollinear(a, b, d) || icollinear(c, d, a) || icollinear(c, d, b) {
		return false
	}
	return ileft(a, b, c) != ileft(a, b, d) && ileft(c, d, a) != ileft(c, d, b)
}

func between(a, b, c [3]int32) bool {
	if !icollinear(a, b, c) {
		return false
	}
	if a[0] != b[0] {
		return a[0] <= c[0] && c[0] <= b[0] || a[0] >= c[0] && c[0] >= b[0]
	}
	return a[2] <= c[2] && c[2] <= b[2] || a[2] >= c[2] && c[2] >= b[2]
}

func intersect(a, b, c, d [3]int32) bool {
	return intersectProp(a, b, c, d) || between(a, b, c) || between(a, b, d) || between(c, d, a) || between(c, d, b)
}

// earClip triangulates a simple polygon by Recast's rules: the shortest
// diagonal first, loosening the test when a contour overlaps itself. It
// returns false when it had to give up early.
type earClip struct {
	pts  [][3]int32
	idx  []int32
	ear  []bool
	tris []int32
}

func (e *earClip) at(i int) [3]int32 { return e.pts[e.idx[i]] }

func (e *earClip) diagonalie(i, j int, loose bool) bool {
	d0, d1 := e.at(i), e.at(j)
	n := len(e.idx)
	for k := range n {
		k1 := (k + 1) % n
		if k == i || k1 == i || k == j || k1 == j {
			continue
		}
		p0, p1 := e.at(k), e.at(k1)
		if ivequal(d0, p0) || ivequal(d1, p0) || ivequal(d0, p1) || ivequal(d1, p1) {
			continue
		}
		if loose && intersectProp(d0, d1, p0, p1) || !loose && intersect(d0, d1, p0, p1) {
			return false
		}
	}
	return true
}

func (e *earClip) inCone(i, j int, loose bool) bool {
	n := len(e.idx)
	pi, pj := e.at(i), e.at(j)
	pi1, pin1 := e.at((i+1)%n), e.at((i+n-1)%n)
	if loose {
		if ileftOn(pin1, pi, pi1) {
			return ileftOn(pi, pj, pin1) && ileftOn(pj, pi, pi1)
		}
		return !(ileftOn(pi, pj, pi1) && ileftOn(pj, pi, pin1))
	}
	if ileftOn(pin1, pi, pi1) {
		return ileft(pi, pj, pin1) && ileft(pj, pi, pi1)
	}
	return !(ileftOn(pi, pj, pi1) && ileftOn(pj, pi, pin1))
}

func (e *earClip) diagonal(i, j int, loose bool) bool {
	return e.inCone(i, j, loose) && e.diagonalie(i, j, loose)
}

func (e *earClip) run() bool {
	n := len(e.idx)
	e.ear = e.ear[:0]
	for i := range n {
		e.ear = append(e.ear, e.diagonal(i, (i+2)%n, false))
	}
	// ear[i] says the vertex after i can be cut off.
	shift := func(ear []bool) {
		last := ear[len(ear)-1]
		copy(ear[1:], ear)
		ear[0] = last
	}
	shift(e.ear)
	for n > 3 {
		mini, minLen := -1, int64(-1)
		for i := range n {
			i1 := (i + 1) % n
			if e.ear[i1] {
				p0, p2 := e.at(i), e.at((i1+1)%n)
				dx, dz := int64(p2[0]-p0[0]), int64(p2[2]-p0[2])
				if l := dx*dx + dz*dz; minLen < 0 || l < minLen {
					mini, minLen = i, l
				}
			}
		}
		if mini == -1 {
			for i := range n {
				i2 := (i + 2) % n
				if e.diagonal(i, i2, true) {
					p0, p2 := e.at(i), e.at((i2+1)%n)
					dx, dz := int64(p2[0]-p0[0]), int64(p2[2]-p0[2])
					if l := dx*dx + dz*dz; minLen < 0 || l < minLen {
						mini, minLen = i, l
					}
				}
			}
			if mini == -1 {
				return false
			}
		}
		i := mini
		i1 := (i + 1) % n
		i2 := (i1 + 1) % n
		e.tris = append(e.tris, e.idx[i], e.idx[i1], e.idx[i2])
		n--
		e.idx = append(e.idx[:i1], e.idx[i1+1:]...)
		e.ear = append(e.ear[:i1], e.ear[i1+1:]...)
		if i1 >= n {
			i1 = 0
		}
		i = (i1 + n - 1) % n
		e.ear[i] = e.diagonal((i+n-1)%n, i1, false)
		e.ear[i1] = e.diagonal(i, (i1+1)%n, false)
	}
	e.tris = append(e.tris, e.idx[0], e.idx[1], e.idx[2])
	return true
}

type mergePoly struct {
	v [maxPolyVerts]int32
	n int
}

func (st *meshSetup) mergeValue(pa, pb *mergePoly, verts [][3]int32) (int64, int, int) {
	na, nb := pa.n, pb.n
	if na+nb-2 > maxPolyVerts {
		return -1, 0, 0
	}
	ea, eb := -1, -1
	for i := range na {
		a0, a1 := pa.v[i], pa.v[(i+1)%na]
		if a0 > a1 {
			a0, a1 = a1, a0
		}
		for j := range nb {
			b0, b1 := pb.v[j], pb.v[(j+1)%nb]
			if b0 > b1 {
				b0, b1 = b1, b0
			}
			if a0 == b0 && a1 == b1 {
				ea, eb = i, j
				break
			}
		}
	}
	if ea == -1 {
		return -1, 0, 0
	}
	if !ileft(verts[pa.v[(ea+na-1)%na]], verts[pa.v[ea]], verts[pb.v[(eb+2)%nb]]) ||
		!ileft(verts[pb.v[(eb+nb-1)%nb]], verts[pb.v[eb]], verts[pa.v[(ea+2)%na]]) {
		return -1, 0, 0
	}
	a, b := verts[pa.v[ea]], verts[pa.v[(ea+1)%na]]
	dx, dz := int64(a[0]-b[0]), int64(a[2]-b[2])
	return dx*dx + dz*dz, ea, eb
}

// polys turns the contours of a tile into convex polygons of at most
// maxPolyVerts vertices, links them to each other, and marks the edges on
// the sides of the tile.
func (st *meshSetup) polys(conts []contour, td *tileData) error {
	var verts [][3]int32
	find := map[[2]int32][]int32{}
	add := func(v contourVert) int32 {
		key := [2]int32{v.x, v.z}
		for _, k := range find[key] {
			if abs32(verts[k][1]-v.y) <= 2 {
				return k
			}
		}
		k := int32(len(verts))
		verts = append(verts, [3]int32{v.x, v.y, v.z})
		find[key] = append(find[key], k)
		return k
	}
	var ec earClip
	var polys []tilePoly
	var mp []mergePoly
	for _, ct := range conts {
		ec.pts = ec.pts[:0]
		ec.idx = ec.idx[:0]
		ec.tris = ec.tris[:0]
		for i, v := range ct.verts {
			ec.pts = append(ec.pts, [3]int32{v.x, v.y, v.z})
			ec.idx = append(ec.idx, int32(i))
		}
		ec.run() // a messy contour keeps the triangles found so far
		ids := make([]int32, len(ct.verts))
		for i, v := range ct.verts {
			ids[i] = add(v)
		}
		mp = mp[:0]
		for t := 0; t+2 < len(ec.tris); t += 3 {
			a, b, c := ids[ec.tris[t]], ids[ec.tris[t+1]], ids[ec.tris[t+2]]
			if a != b && a != c && b != c {
				mp = append(mp, mergePoly{v: [maxPolyVerts]int32{a, b, c}, n: 3})
			}
		}
		for {
			best, ba, bb, bea, beb := int64(0), 0, 0, 0, 0
			for j := 0; j < len(mp)-1; j++ {
				for k := j + 1; k < len(mp); k++ {
					if v, ea, eb := st.mergeValue(&mp[j], &mp[k], verts); v > best {
						best, ba, bb, bea, beb = v, j, k, ea, eb
					}
				}
			}
			if best <= 0 {
				break
			}
			pa, pb := mp[ba], mp[bb]
			var m mergePoly
			for i := range pa.n - 1 {
				m.v[m.n] = pa.v[(bea+1+i)%pa.n]
				m.n++
			}
			for i := range pb.n - 1 {
				m.v[m.n] = pb.v[(beb+1+i)%pb.n]
				m.n++
			}
			mp[ba] = m
			mp[bb] = mp[len(mp)-1]
			mp = mp[:len(mp)-1]
		}
		for _, m := range mp {
			// Turn to counter-clockwise from above.
			p := tilePoly{n: uint8(m.n), kind: ct.area - 1}
			for i := range m.n {
				p.v[i] = uint16(m.v[m.n-1-i])
			}
			polys = append(polys, p)
		}
	}
	if len(verts) > 0xffff || len(polys) >= portalFlag {
		return fmt.Errorf("tile %d, %d has %d vertices and %d polygons, too many", td.tx, td.tz, len(verts), len(polys))
	}
	type side struct{ poly, edge int }
	edges := map[[2]uint16]side{}
	for pi := range polys {
		p := &polys[pi]
		for j := range int(p.n) {
			a, b := p.v[j], p.v[(j+1)%int(p.n)]
			key := [2]uint16{min(a, b), max(a, b)}
			if o, ok := edges[key]; ok {
				q := &polys[o.poly]
				if q.nei[o.edge] == 0 && o.poly != pi {
					q.nei[o.edge] = uint16(pi + 1)
					p.nei[j] = uint16(o.poly + 1)
				}
				continue
			}
			edges[key] = side{pi, j}
		}
	}
	for pi := range polys {
		p := &polys[pi]
		for j := range int(p.n) {
			if p.nei[j] != 0 {
				continue
			}
			a, b := verts[p.v[j]], verts[p.v[(j+1)%int(p.n)]]
			switch {
			case a[0] == 0 && b[0] == 0:
				p.nei[j] = portalFlag | 0
			case a[2] == td.d && b[2] == td.d:
				p.nei[j] = portalFlag | 1
			case a[0] == td.w && b[0] == td.w:
				p.nei[j] = portalFlag | 2
			case a[2] == 0 && b[2] == 0:
				p.nei[j] = portalFlag | 3
			}
		}
	}
	td.verts = make([]int32, 0, 3*len(verts))
	for _, v := range verts {
		td.verts = append(td.verts, v[0], v[1], v[2])
	}
	td.polys = polys
	td.boxes = make([][6]int32, len(polys))
	for pi, p := range polys {
		b := &td.boxes[pi]
		for i := range int(p.n) {
			v := verts[p.v[i]]
			if i == 0 {
				*b = [6]int32{v[0], v[1], v[2], v[0], v[1], v[2]}
			}
			b[0], b[1], b[2] = min(b[0], v[0]), min(b[1], v[1]), min(b[2], v[2])
			b[3], b[4], b[5] = max(b[3], v[0]), max(b[4], v[1]), max(b[5], v[2])
		}
	}
	return nil
}

// bakeWork is the memory that the tiles of one bake take turns to use.
type bakeWork struct {
	heads  []int32
	spans  []hfSpan
	acc    []convexColumn
	stamp  []uint32
	mark   uint32
	cols   []int32
	cspans []cspan
	first  []int32
	dist   []int32
}

// bakeTile runs the whole pipeline for one tile.
func (st *meshSetup) bakeTile(work *bakeWork, solids []preparedSolid, tx, tz int32) (*tileData, error) {
	ox, oz, w, d := st.tileCells(tx, tz)
	td := &tileData{tx: tx, tz: tz, ox: ox, oz: oz, w: w, d: d}
	hf := st.raster(work, solids, ox, oz, w, d)
	hf.filter(st.height, st.climb)
	c := hf.compact(work, st.height, st.climb, st.border)
	c.erode(work, st.radius)
	if err := c.regions(); err != nil {
		return nil, err
	}
	if err := st.polys(c.contours(st.maxError), td); err != nil {
		return nil, err
	}
	return td, nil
}
