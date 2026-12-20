//god3:sim

package nav

// Contour vertex flags, beside the region id in regMask.
const (
	areaBorder   = 1 << 21 // the edge after the vertex divides two kinds of ground
	borderVertex = 1 << 22 // the vertex sits on the border of the tile between two regions
)

// contourVert is a corner of the cells: (x, z) is the corner before the
// cell (x, z) on both axes, y the highest floor around it.
type contourVert struct {
	x, y, z int32
	r       uint32 // the region beyond the edge that starts here, with flags
	raw     int32  // the index among the raw vertices, while simplifying
}

type contour struct {
	verts []contourVert // in the cells of the tile, border removed
	reg   uint32
	area  uint8
}

// cornerHeight returns the height of the corner after the edge of span i
// facing dir, and whether it is a vertex between two regions on the
// border of the tile, as Recast's getCornerHeight.
func (c *compact) cornerHeight(x, z, i int32, dir int) (int32, bool) {
	s := &c.spans[i]
	h := s.y
	dirp := (dir + 1) & 3
	var regs [4]uint64
	tag := func(k int32) uint64 { return uint64(c.spans[k].reg) | uint64(c.spans[k].area)<<32 }
	regs[0] = tag(i)
	if s.con[dir] != -1 {
		ax, az := x+dirX(dir), z+dirZ(dir)
		ai := c.neighbour(x, z, s, dir)
		as := &c.spans[ai]
		h = max(h, as.y)
		regs[1] = tag(ai)
		if as.con[dirp] != -1 {
			ai2 := c.neighbour(ax, az, as, dirp)
			h = max(h, c.spans[ai2].y)
			regs[2] = tag(ai2)
		}
	}
	if s.con[dirp] != -1 {
		ax, az := x+dirX(dirp), z+dirZ(dirp)
		ai := c.neighbour(x, z, s, dirp)
		as := &c.spans[ai]
		h = max(h, as.y)
		regs[3] = tag(ai)
		if as.con[dir] != -1 {
			ai2 := c.neighbour(ax, az, as, dir)
			h = max(h, c.spans[ai2].y)
			regs[2] = tag(ai2)
		}
	}
	for j := range 4 {
		a, b, cc, d := regs[j], regs[(j+1)&3], regs[(j+2)&3], regs[(j+3)&3]
		twoSameExts := a&b&regBorder != 0 && a == b
		twoInts := (cc|d)&regBorder == 0
		intsSameArea := cc>>32 == d>>32
		noZeros := a != 0 && b != 0 && cc != 0 && d != 0
		if twoSameExts && twoInts && intsSameArea && noZeros {
			return h, true
		}
	}
	return h, false
}

// walk traces the edges of a region from span i, turning clockwise at
// each edge and counter-clockwise past each open side.
func (c *compact) walk(x, z, i int32, flags []uint8, out []contourVert) []contourVert {
	dir := 0
	for flags[i]&(1<<dir) == 0 {
		dir++
	}
	startDir, start := dir, i
	area := c.spans[i].area
	for iter := 0; iter < 1<<20; iter++ {
		s := &c.spans[i]
		if flags[i]&(1<<dir) != 0 {
			py, border := c.cornerHeight(x, z, i, dir)
			px, pz := x, z
			switch dir {
			case 0:
				pz++
			case 1:
				px++
				pz++
			case 2:
				px++
			}
			r := uint32(0)
			if s.con[dir] != -1 {
				n := &c.spans[c.neighbour(x, z, s, dir)]
				r = n.reg
				if n.area != area {
					r |= areaBorder
				}
			}
			if border {
				r |= borderVertex
			}
			out = append(out, contourVert{x: px, y: py, z: pz, r: r})
			flags[i] &^= 1 << dir
			dir = (dir + 1) & 3
		} else {
			if s.con[dir] == -1 {
				return out // cannot happen: an open side has a neighbour
			}
			ni := c.neighbour(x, z, s, dir)
			x, z, i = x+dirX(dir), z+dirZ(dir), ni
			dir = (dir + 3) & 3
		}
		if i == start && dir == startDir {
			break
		}
	}
	return out
}

// distSeg is the square of the distance from (x, z) to the segment from
// (px, pz) to (qx, qz).
func distSeg(x, z, px, pz, qx, qz int32) float64 {
	dqx, dqz := float64(qx-px), float64(qz-pz)
	dx, dz := float64(x-px), float64(z-pz)
	d := float64(dqx*dqx) + float64(dqz*dqz)
	t := float64(dqx*dx) + float64(dqz*dz)
	if d > 0 {
		t /= d
	}
	t = min(max(t, 0), 1)
	ex := float64(px) + float64(t*dqx) - float64(x)
	ez := float64(pz) + float64(t*dqz) - float64(z)
	return float64(ex*ex) + float64(ez*ez)
}

// simplify keeps the vertices where the region beyond changes and then
// those of walls that stray more than maxError cells from the straight
// line, as Recast's simplifyContour.
func simplify(raw []contourVert, maxError float64, out []contourVert) []contourVert {
	out = out[:0]
	pn := int32(len(raw))
	connected := false
	for _, v := range raw {
		if v.r&regMask != 0 {
			connected = true
			break
		}
	}
	if connected {
		for i := range pn {
			a, b := raw[i].r, raw[(i+1)%pn].r
			if a&regMask != b&regMask || a&areaBorder != b&areaBorder {
				v := raw[i]
				v.raw = i
				out = append(out, v)
			}
		}
	}
	if len(out) == 0 {
		// A closed wall: start from its lowest and highest corners.
		ll, ur := int32(0), int32(0)
		for i, v := range raw {
			if v.x < raw[ll].x || v.x == raw[ll].x && v.z < raw[ll].z {
				ll = int32(i)
			}
			if v.x > raw[ur].x || v.x == raw[ur].x && v.z > raw[ur].z {
				ur = int32(i)
			}
		}
		a, b := raw[ll], raw[ur]
		a.raw, b.raw = ll, ur
		out = append(out, a, b)
	}
	limit := float64(maxError * maxError)
	for i := 0; i < len(out); {
		ii := (i + 1) % len(out)
		ax, az, ai := out[i].x, out[i].z, out[i].raw
		bx, bz, bi := out[ii].x, out[ii].z, out[ii].raw
		// Walk the segment in the same direction whichever side it is
		// seen from, so that neighbours keep the same vertices.
		var ci, inc, end int32
		if bx > ax || bx == ax && bz > az {
			inc, end = 1, bi
			ci = (ai + inc) % pn
		} else {
			inc, end = pn-1, ai
			ci = (bi + inc) % pn
			ax, bx, az, bz = bx, ax, bz, az
		}
		maxd, maxi := 0.0, int32(-1)
		if raw[ci].r&regMask == 0 || raw[ci].r&areaBorder != 0 {
			for ci != end {
				if d := distSeg(raw[ci].x, raw[ci].z, ax, az, bx, bz); d > maxd {
					maxd, maxi = d, ci
				}
				ci = (ci + inc) % pn
			}
		}
		if maxi != -1 && maxd > limit {
			v := raw[maxi]
			v.raw = maxi
			out = append(out, contourVert{})
			copy(out[i+2:], out[i+1:])
			out[i+1] = v
		} else {
			i++
		}
	}
	for i := range out {
		next := raw[(out[i].raw+1)%pn].r
		out[i].r = next&(regMask|areaBorder) | raw[out[i].raw].r&borderVertex
	}
	// Drop vertices that repeat the next one.
	for i := 0; i < len(out) && len(out) > 1; {
		n := out[(i+1)%len(out)]
		if out[i].x == n.x && out[i].z == n.z {
			out = append(out[:i], out[i+1:]...)
			continue
		}
		i++
	}
	return out
}

// contours traces the outline of every region of the tile.
func (c *compact) contours(maxError float64) []contour {
	flags := make([]uint8, len(c.spans))
	for z := range c.d {
		for x := range c.w {
			col := z*c.w + x
			for i := c.first[col]; i < c.first[col+1]; i++ {
				s := &c.spans[i]
				if s.reg == 0 || s.reg&regBorder != 0 {
					continue
				}
				same := uint8(0)
				for dir := range 4 {
					if s.con[dir] != -1 && c.spans[c.neighbour(x, z, s, dir)].reg == s.reg {
						same |= 1 << dir
					}
				}
				flags[i] = same ^ 0xf
			}
		}
	}
	var out []contour
	var raw, simple []contourVert
	for z := range c.d {
		for x := range c.w {
			col := z*c.w + x
			for i := c.first[col]; i < c.first[col+1]; i++ {
				if flags[i] == 0 || flags[i] == 0xf {
					flags[i] = 0
					continue
				}
				s := &c.spans[i]
				raw = c.walk(x, z, i, flags, raw[:0])
				simple = simplify(raw, maxError, simple)
				if len(simple) < 3 {
					continue
				}
				// Monotone regions have no holes. A loop that winds the
				// other way only rings a step inside one, so it is dropped.
				if area2(simple) <= 0 {
					continue
				}
				verts := make([]contourVert, len(simple))
				for k, v := range simple {
					v.x -= c.border
					v.z -= c.border
					verts[k] = v
				}
				out = append(out, contour{verts: verts, reg: s.reg, area: s.area})
			}
		}
	}
	return out
}

// area2 is twice the area of a contour, positive for an outline: Recast's
// calcAreaOfPolygon2D.
func area2(v []contourVert) int64 {
	var a int64
	for i, j := 0, len(v)-1; i < len(v); j, i = i, i+1 {
		a += int64(v[i].x)*int64(v[j].z) - int64(v[j].x)*int64(v[i].z)
	}
	return a
}
