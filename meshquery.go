//god3:sim

package nav

import (
	"math"
	"slices"
)

// MeshQuery finds paths and casts rays across meshes for one kind of
// agent. It keeps its working memory from call to call: once it has
// served a mesh of a given size, further queries allocate nothing. The
// slices of the results it returns are that memory, and are overwritten by
// its next query. Use one per goroutine.
type MeshQuery struct {
	// Profile prices the kinds of ground and forbids some.
	Profile Profile
	// Limit bounds the polygons a search expands. Zero means MaxExpansions.
	Limit int
	// Extents is how far, half each way, to look for the mesh around
	// Start and Goal, in metres. A zero component is two agent radii and a
	// cell across, and the agent's height up and down.
	Extents Vec3
	// Cache, when set, remembers corridors between polygons.
	Cache *PathCache

	rates    rates
	filter   uint64
	nodes    []meshNode
	stamp    uint32
	open     meshQueue
	tiles    []uint32 // per tile, the stamp of the last search that touched it
	touched  []int32
	corridor []PolyRef
	portals  [][2]Vec3
	points   []Vec3
}

// MeshPath is a way across a mesh. Points are the corners of a straight
// walk from the start to the goal, both on the mesh, and Polys the
// corridor of polygons it crosses. A Partial path ends at the point of
// the mesh nearest the goal that the search reached, and Reason says why.
// Cost is the length of the corridor, between the middles of the edges it
// crosses, times the price of each kind of ground; Cached says it came
// from the cache.
type MeshPath struct {
	Points   []Vec3
	Polys    []PolyRef
	Partial  bool
	Reason   Reason
	Expanded int
	Cost     float64
	Cached   bool
}

// MeshHit is where a ray along the mesh stops. T is the fraction of the
// way it went: 1 when it reached its end, in which case Hit is false.
// Normal points out of the wall it hit, along the ground. Poly is the
// polygon it ended in.
type MeshHit struct {
	Hit    bool
	T      float64
	Normal Vec3
	Poly   PolyRef
}

type meshNode struct {
	pos         Vec3 // in voxels: where the search entered the polygon
	cost, total int64
	parent      int32 // index of the node, or -1
	stamp       uint32
	closed      bool
}

type meshEntry struct {
	total, cost int64
	node        int32
}

type meshQueue []meshEntry

func (a meshEntry) less(b meshEntry) bool {
	if a.total != b.total {
		return a.total < b.total
	}
	if a.cost != b.cost {
		return a.cost > b.cost
	}
	return a.node < b.node
}

func (q *meshQueue) push(n meshEntry) {
	*q = append(*q, n)
	h := *q
	j := len(h) - 1
	for j > 0 {
		i := (j - 1) / 2
		if !n.less(h[i]) {
			break
		}
		h[j] = h[i]
		j = i
	}
	h[j] = n
}

func (q *meshQueue) pop() meshEntry {
	h := *q
	top := h[0]
	n := len(h) - 1
	v := h[n]
	h = h[:n]
	*q = h
	if n == 0 {
		return top
	}
	i := 0
	for {
		j := 2*i + 1
		if j >= n {
			break
		}
		if j+1 < n && h[j+1].less(h[j]) {
			j++
		}
		if !h[j].less(v) {
			break
		}
		h[i] = h[j]
		i = j
	}
	h[i] = v
	return top
}

// det2 is the cross product of two directions on the XZ plane: positive
// when b turns counter-clockwise from a, seen from above.
func det2(a, b Vec3) float64 { return float64(a.X*b.Z) - float64(a.Z*b.X) }

// height returns the height of polygon p under (x, z), from the triangle of
// its fan that holds the point, or the nearest one.
func (td *tileData) height(p *tilePoly, at Vec3) float64 {
	a := td.vert(p.v[0])
	bestY, bestMin := a.Y, math.Inf(-1)
	for k := 1; k+1 < int(p.n); k++ {
		b, c := td.vert(p.v[k]), td.vert(p.v[k+1])
		total := det2(b.sub(a), c.sub(a))
		if total <= 0 {
			continue
		}
		wa := det2(c.sub(b), at.sub(b)) / total
		wb := det2(a.sub(c), at.sub(c)) / total
		wc := det2(b.sub(a), at.sub(a)) / total
		if lo := min(wa, wb, wc); lo > bestMin {
			wa, wb, wc = max(wa, 0), max(wb, 0), max(wc, 0)
			sum := wa + wb + wc
			bestY = (float64(wa*a.Y) + float64(wb*b.Y) + float64(wc*c.Y)) / sum
			bestMin = lo
			if lo >= 0 {
				break
			}
		}
	}
	return bestY
}

// closest returns the point of polygon p nearest to at, all in voxels, and
// whether at lies over or under the polygon.
func (td *tileData) closest(p *tilePoly, at Vec3) (Vec3, bool) {
	if td.holds(p, at) {
		return Vec3{at.X, td.height(p, at), at.Z}, true
	}
	best, bestD := Vec3{}, math.Inf(1)
	for j := range int(p.n) {
		a, b := td.edge(p, j)
		e := b.sub(a)
		e.Y = 0
		t := 0.0
		if l := e.dot(e); l > 0 {
			t = min(max(e.dot(at.sub(a))/l, 0), 1)
		}
		q := a.add(b.sub(a).scale(t))
		dx, dz := q.X-at.X, q.Z-at.Z
		if d := float64(dx*dx) + float64(dz*dz); d < bestD {
			best, bestD = q, d
		}
	}
	return best, false
}

// nearest finds the polygon closest to v within half, all in voxels. A
// polygon right under or over v wins within a climb of it.
func (m *Mesh) nearest(v, half Vec3) (PolyRef, Vec3, bool) {
	st := m.st
	lo, hi := v.sub(half), v.add(half)
	tile := float64(st.tile)
	tx0, tx1, ok := cover(lo.X/tile, hi.X/tile, 0, st.tilesX)
	if !ok {
		return NoPoly, Vec3{}, false
	}
	tz0, tz1, ok := cover(lo.Z/tile, hi.Z/tile, 0, st.tilesZ)
	if !ok {
		return NoPoly, Vec3{}, false
	}
	ys := float64(st.ch / st.cs)
	best, bestP, bestD := NoPoly, Vec3{}, math.Inf(1)
	for tz := tz0; tz <= tz1; tz++ {
		for tx := tx0; tx <= tx1; tx++ {
			ti := tz*st.tilesX + tx
			td := m.tiles[ti].data
			for pi := range td.polys {
				b := &td.boxes[pi]
				if float64(td.ox+b[3]) < lo.X || float64(td.ox+b[0]) > hi.X || float64(td.oz+b[5]) < lo.Z || float64(td.oz+b[2]) > hi.Z ||
					float64(b[4]) < lo.Y || float64(b[1]) > hi.Y {
					continue
				}
				q, over := td.closest(&td.polys[pi], v)
				dy := math.Abs(q.Y - v.Y)
				var d float64
				if over {
					dy = max(dy-float64(st.climb), 0)
					d = float64(dy * ys)
					d = float64(d * d)
				} else {
					dx, dz, h := q.X-v.X, q.Z-v.Z, float64(dy*ys)
					d = float64(dx*dx) + float64(h*h) + float64(dz*dz)
				}
				if d < bestD {
					best, bestP, bestD = makeRef(ti, int32(pi)), q, d
				}
			}
		}
	}
	return best, bestP, best != NoPoly
}

// Nearest returns the polygon nearest to p within half of it on each axis,
// and the point of that polygon nearest to p.
func (m Mesh) Nearest(p, half Vec3) (PolyRef, Vec3, bool) {
	if m.st == nil || !p.finite() || !half.finite() {
		return NoPoly, Vec3{}, false
	}
	r, q, ok := m.nearest(m.st.voxel(p), Vec3{half.X / m.st.cs, half.Y / m.st.ch, half.Z / m.st.cs})
	return r, m.st.world(q), ok
}

func (q *MeshQuery) half(st *meshSetup) Vec3 {
	e := q.Extents
	if e.X == 0 {
		e.X = float64(2*st.cfg.AgentRadius) + st.cs
	}
	if e.Y == 0 {
		e.Y = st.cfg.AgentHeight
	}
	if e.Z == 0 {
		e.Z = float64(2*st.cfg.AgentRadius) + st.cs
	}
	return Vec3{math.Abs(e.X) / st.cs, math.Abs(e.Y) / st.ch, math.Abs(e.Z) / st.cs}
}

// prepare sizes the working memory for m and prices its kinds of ground.
func (q *MeshQuery) prepare(m *Mesh) {
	if n := m.Polys(); len(q.nodes) < n {
		q.nodes = make([]meshNode, n)
		q.stamp = 0
	}
	if len(q.tiles) < len(m.tiles) {
		q.tiles = make([]uint32, len(m.tiles))
		q.stamp = 0
	}
	q.stamp++
	if q.stamp == 0 {
		clear(q.nodes)
		clear(q.tiles)
		q.stamp = 1
	}
	q.rates.resolveKinds(m.kinds, q.Profile)
	// The filter names the prices this search sees, for the cache.
	h := uint64(14695981039346656037)
	for k := range max(1, len(m.kinds)) {
		h ^= uint64(uint32(q.rates.of[k]))
		h *= 1099511628211
	}
	q.filter = h
}

func (q *MeshQuery) rate(m *Mesh, r PolyRef) int32 {
	return q.rates.of[m.tiles[r.tile()].data.polys[r.poly()].kind]
}

// cost is the price of going from a to b in voxels, at a rate per cell.
func (st *meshSetup) cost(a, b Vec3, rate int32) int64 {
	d := b.sub(a)
	h := float64(d.Y * st.ch / st.cs)
	return int64(math.Round(float64(math.Sqrt(float64(d.X*d.X)+float64(h*h)+float64(d.Z*d.Z)) * float64(rate))))
}

// centre returns the mean of a polygon's corners in voxels.
func (td *tileData) centre(p *tilePoly) Vec3 {
	var c Vec3
	for i := range int(p.n) {
		c = c.add(td.vert(p.v[i]))
	}
	return c.scale(1 / float64(p.n))
}

func (q *MeshQuery) node(m *Mesh, r PolyRef) (int32, *meshNode, bool) {
	i := m.index(r)
	n := &q.nodes[i]
	fresh := n.stamp != q.stamp
	if fresh {
		*n = meshNode{stamp: q.stamp, parent: -1, cost: math.MaxInt64, total: math.MaxInt64}
		if t := r.tile(); q.tiles[t] != q.stamp {
			q.tiles[t] = q.stamp
			q.touched = append(q.touched, t)
		}
	}
	return i, n, fresh
}

// search runs A* over the polygons from start to goal and leaves the
// corridor in q.corridor. Each polygon is entered at the middle of the edge
// that the search first reached it by; the start and the goal stand at the
// centres of their polygons, so the corridor depends on the two polygons
// alone and a cache can hand it to any query between them.
func (q *MeshQuery) search(m *Mesh, start, goal PolyRef) (cost int64, expanded int, reason Reason) {
	st := m.st
	limit := q.Limit
	if limit <= 0 {
		limit = MaxExpansions
	}
	q.open = q.open[:0]
	q.touched = q.touched[:0]
	_, gtd, gp, _ := m.poly(goal)
	goalPos := gtd.centre(gp)
	si, sn, _ := q.node(m, start)
	_, std, sp, _ := m.poly(start)
	sn.pos = std.centre(sp)
	sn.cost = 0
	sn.total = st.cost(sn.pos, goalPos, q.rates.lowest)
	q.open.push(meshEntry{sn.total, 0, si})
	best, bestH := si, st.cost(sn.pos, goalPos, unit)
	found, forbidden := false, false
	for len(q.open) > 0 {
		e := q.open.pop()
		n := &q.nodes[e.node]
		if n.closed || e.total != n.total || e.cost != n.cost {
			continue
		}
		n.closed = true
		ref := q.ref(m, e.node)
		if ref == goal {
			best, found = e.node, true
			break
		}
		if expanded >= limit {
			reason = Exhausted
			break
		}
		expanded++
		t, td, p, _ := m.poly(ref)
		curRate := q.rate(m, ref)
		if curRate < 0 {
			curRate = unit // the start may lie on forbidden ground
		}
		var parent PolyRef = NoPoly
		if n.parent >= 0 {
			parent = q.ref(m, n.parent)
		}
		for li := t.first[ref.poly()]; li < t.first[ref.poly()+1]; li++ {
			l := &t.links[li]
			if l.to == parent {
				continue
			}
			rate := q.rate(m, l.to)
			if rate < 0 {
				forbidden = true
				continue
			}
			ni, nn, fresh := q.node(m, l.to)
			if fresh {
				a, b := m.portal(td, p, l)
				nn.pos = a.add(b).scale(0.5)
			}
			c := n.cost + st.cost(n.pos, nn.pos, curRate)
			h := int64(0)
			if l.to == goal {
				c += st.cost(nn.pos, goalPos, rate)
			} else {
				h = st.cost(nn.pos, goalPos, q.rates.lowest)
			}
			if !fresh && c+h >= nn.total {
				continue
			}
			nn.cost, nn.total, nn.parent, nn.closed = c, c+h, e.node, false
			q.open.push(meshEntry{nn.total, nn.cost, ni})
			if d := st.cost(nn.pos, goalPos, unit); d < bestH {
				best, bestH = ni, d
			}
		}
	}
	switch {
	case found:
		reason = Complete
	case reason == Exhausted:
	case forbidden:
		reason = Forbidden
	default:
		reason = Unreachable
	}
	q.corridor = q.corridor[:0]
	for i := best; i >= 0; i = q.nodes[i].parent {
		q.corridor = append(q.corridor, q.ref(m, i))
	}
	for i, j := 0, len(q.corridor)-1; i < j; i, j = i+1, j-1 {
		q.corridor[i], q.corridor[j] = q.corridor[j], q.corridor[i]
	}
	return q.nodes[best].cost, expanded, reason
}

// ref returns the PolyRef of the polygon of a node.
func (q *MeshQuery) ref(m *Mesh, node int32) PolyRef {
	lo, hi := 0, len(m.tiles)
	for lo < hi { // the last tile whose base is not past node
		mid := (lo + hi) / 2
		if m.base[mid+1] <= node {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	return makeRef(int32(lo), node-m.base[lo])
}

// Find returns a path from start to goal for the query's profile.
func (q *MeshQuery) Find(m Mesh, start, goal Vec3) MeshPath {
	if m.st == nil {
		return MeshPath{Partial: true, Reason: StartBlocked}
	}
	st := m.st
	q.prepare(&m)
	half := q.half(st)
	var sv, gv Vec3
	sr, gr := NoPoly, NoPoly
	if start.finite() {
		sr, sv, _ = m.nearest(st.voxel(start), half)
	}
	if sr == NoPoly {
		return MeshPath{Partial: true, Reason: StartBlocked}
	}
	if goal.finite() {
		gr, gv, _ = m.nearest(st.voxel(goal), half)
	}
	if gr == NoPoly {
		return MeshPath{Partial: true, Reason: GoalBlocked}
	}
	key := cacheKey{start: sr, goal: gr, filter: q.filter, limit: q.Limit}
	var path MeshPath
	var cost int64
	if e := q.Cache.lookup(&m, key); e != nil {
		q.corridor = append(q.corridor[:0], e.polys...)
		cost, path.Expanded, path.Reason, path.Cached = e.cost, e.expanded, e.reason, true
	} else {
		cost, path.Expanded, path.Reason = q.search(&m, sr, gr)
		q.Cache.store(&m, key, q, cost, path.Expanded, path.Reason)
	}
	path.Partial = path.Reason != Complete
	path.Cost = float64(float64(cost)/unit) * st.cs
	last := q.corridor[len(q.corridor)-1]
	end := gv
	if last != gr {
		_, td, p, _ := m.poly(last)
		end, _ = td.closest(p, gv)
	}
	q.straighten(&m, sv, end)
	path.Points, path.Polys = q.points, q.corridor
	return path
}

// straighten pulls a string through the portals of the corridor, as in
// Mikko Mononen's simple stupid funnel, and leaves its corners, in metres,
// in q.points.
func (q *MeshQuery) straighten(m *Mesh, start, end Vec3) {
	q.portals = append(q.portals[:0], [2]Vec3{start, start})
	for i := 0; i+1 < len(q.corridor); i++ {
		t, td, p, _ := m.poly(q.corridor[i])
		for li := t.first[q.corridor[i].poly()]; li < t.first[q.corridor[i].poly()+1]; li++ {
			if l := &t.links[li]; l.to == q.corridor[i+1] {
				right, left := m.portal(td, p, l)
				q.portals = append(q.portals, [2]Vec3{right, left})
				break
			}
		}
	}
	q.portals = append(q.portals, [2]Vec3{end, end})
	// area is twice the signed area of the triangle a, b, c, positive
	// when c lies to the right of a to b: Mononen's triarea2.
	area := func(a, b, c Vec3) float64 { return -det2(b.sub(a), c.sub(a)) }
	pts := append(q.points[:0], start)
	apex, right, left := start, start, start
	ai, ri, li := 0, 0, 0
	for i := 1; i < len(q.portals); i++ {
		r, l := q.portals[i][0], q.portals[i][1]
		if area(apex, right, r) <= 0 {
			if apex == right || area(apex, left, r) > 0 {
				right, ri = r, i
			} else {
				if pts[len(pts)-1] != left {
					pts = append(pts, left)
				}
				apex, ai = left, li
				right, left, ri, li = apex, apex, ai, ai
				i = ai
				continue
			}
		}
		if area(apex, left, l) >= 0 {
			if apex == left || area(apex, right, l) < 0 {
				left, li = l, i
			} else {
				if pts[len(pts)-1] != right {
					pts = append(pts, right)
				}
				apex, ai = right, ri
				right, left, ri, li = apex, apex, ai, ai
				i = ai
				continue
			}
		}
	}
	if pts[len(pts)-1] != end {
		pts = append(pts, end)
	}
	for i := range pts {
		pts[i] = m.st.world(pts[i])
	}
	q.points = pts
}

// Raycast follows the ground from `from` towards `to`, seen from above, and
// stops at the first wall, edge of the mesh or forbidden ground.
func (q *MeshQuery) Raycast(m Mesh, from, to Vec3) MeshHit {
	if m.st == nil || !from.finite() || !to.finite() {
		return MeshHit{Hit: true, Poly: NoPoly}
	}
	st := m.st
	q.prepare(&m)
	cur, a, ok := m.nearest(st.voxel(from), q.half(st))
	if !ok {
		return MeshHit{Hit: true, Poly: NoPoly}
	}
	// The ray starts from the point of the mesh nearest to from.
	dir := st.voxel(to).sub(a)
	limit := q.Limit
	if limit <= 0 {
		limit = MaxExpansions
	}
	// A ray along a wall stays out of it, whatever the rounding.
	tiny := float64(1e-9 * (math.Abs(dir.X) + math.Abs(dir.Z)))
	leaves := func(e Vec3) (float64, bool) {
		den := det2(e, dir)
		return den, den < -float64(tiny*(math.Abs(e.X)+math.Abs(e.Z)))
	}
	t, prev := 0.0, NoPoly
	for range limit {
		tl, td, p, _ := m.poly(cur)
		// Inside lies to the left of each edge: the ray leaves the polygon
		// where it crosses the first edge it runs out of.
		tmax, wall := 1.0, -1
		for j := range int(p.n) {
			v0, v1 := td.edge(p, j)
			e := v1.sub(v0)
			if den, out := leaves(e); out {
				if s := -det2(e, a.sub(v0)) / den; s < tmax {
					tmax, wall = s, j
				}
			}
		}
		if wall == -1 {
			return MeshHit{T: 1, Poly: cur}
		}
		t = max(t, tmax)
		// Through a corner the ray leaves by two edges at once: take any
		// that leads on, other than back.
		at := a.add(dir.scale(tmax))
		slack := float64(1e-9 * (1 + math.Abs(tmax)))
		next := NoPoly
		for k := range int(p.n) {
			j := (wall + k) % int(p.n) // the edge it leaves by first
			v0, v1 := td.edge(p, j)
			e := v1.sub(v0)
			den, out := leaves(e)
			if j != wall {
				// Another edge the ray leaves by at the same point, or one
				// it runs along that ends there.
				d := at.sub(v0)
				along := e.dot(Vec3{X: d.X, Z: d.Z})
				onEdge := math.Abs(det2(e, d)) <= float64(slack*(math.Abs(e.X)+math.Abs(e.Z))) &&
					along >= -slack && along <= float64(e.X*e.X)+float64(e.Z*e.Z)+slack
				if out && -det2(e, a.sub(v0))/den > tmax+slack || !out && !(onEdge && math.Abs(den) <= float64(tiny*(math.Abs(e.X)+math.Abs(e.Z)))) {
					continue
				}
			}
			ax := 0
			if v0.X == v1.X {
				ax = 2
			}
			for li := tl.first[cur.poly()]; li < tl.first[cur.poly()+1]; li++ {
				l := &tl.links[li]
				if int(l.edge) != j || l.to == prev || q.rate(&m, l.to) < 0 {
					continue
				}
				if l.part && (coord(at, ax) < float64(l.lo)-slack || coord(at, ax) > float64(l.hi)+slack) {
					continue
				}
				next = l.to
				break
			}
			if next != NoPoly {
				break
			}
		}
		if next == NoPoly {
			// Through a vertex the ray may go on into a polygon that
			// shares only that vertex.
			l := math.Abs(dir.X) + math.Abs(dir.Z)
			if l > 0 {
				next = q.around(&m, cur, prev, at, at.add(dir.scale(1e-6/l)), slack)
			}
		}
		if next == NoPoly {
			v0, v1 := td.edge(p, wall)
			return MeshHit{Hit: true, T: t, Poly: cur, Normal: st.normal(v1.sub(v0))}
		}
		prev, cur = cur, next
	}
	return MeshHit{Hit: true, T: t, Poly: cur}
}

// around looks, among the polygons linked around a corner of cur at v, for
// one other than cur and prev that holds the point ahead.
func (q *MeshQuery) around(m *Mesh, cur, prev PolyRef, v, ahead Vec3, slack float64) PolyRef {
	var seen [16]PolyRef
	n, head := 1, 0
	seen[0] = cur
	corner := func(r PolyRef) bool {
		_, td, p, _ := m.poly(r)
		for i := range int(p.n) {
			w := td.vert(p.v[i])
			if math.Abs(w.X-v.X) <= slack && math.Abs(w.Z-v.Z) <= slack {
				return true
			}
		}
		return false
	}
	if !corner(cur) {
		return NoPoly
	}
	for head < n {
		r := seen[head]
		head++
		t := &m.tiles[r.tile()]
		for _, l := range t.links[t.first[r.poly()]:t.first[r.poly()+1]] {
			if slices.Contains(seen[:n], l.to) || q.rate(m, l.to) < 0 || !corner(l.to) {
				continue
			}
			_, td, p, _ := m.poly(l.to)
			if l.to != prev && td.holds(p, ahead) {
				return l.to
			}
			if n < len(seen) {
				seen[n] = l.to
				n++
			}
		}
	}
	return NoPoly
}

// holds reports whether a point lies over or under polygon p.
func (td *tileData) holds(p *tilePoly, at Vec3) bool {
	for j := range int(p.n) {
		a, b := td.edge(p, j)
		if det2(b.sub(a), at.sub(a)) < 0 {
			return false
		}
	}
	return true
}

// normal turns an edge of a polygon, counter-clockwise, into the unit
// normal of the wall beyond it, which faces into the polygon.
func (st *meshSetup) normal(e Vec3) Vec3 {
	n := Vec3{X: -e.Z, Z: e.X}
	if l := math.Sqrt(n.dot(n)); l > 0 {
		return n.scale(1 / l)
	}
	return n
}
