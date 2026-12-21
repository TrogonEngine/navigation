package nav_test

import (
	"bytes"
	"crypto/sha256"
	"fmt"
	"math"
	"math/rand/v2"
	"testing"

	nav "github.com/trogonengine/navigation"
)

type vec = nav.Vec3

// The agent of the tests: 0.4 m wide each way, 1.8 m tall, climbs 0.4 m
// and 45 degrees.
func meshConfig(size float64) nav.MeshConfig {
	return nav.MeshConfig{
		Bounds:   nav.Bounds{Min: vec{X: 0, Y: -1, Z: 0}, Max: vec{X: size, Y: 5, Z: size}},
		CellSize: 0.2, CellHeight: 0.1, TileSize: 32,
		AgentRadius: 0.4, AgentHeight: 1.8, MaxClimb: 0.4, MaxSlope: math.Pi / 4,
	}
}

func box(centre, half vec) nav.Solid {
	return nav.Solid{Shape: nav.SolidBox, Transform: nav.Transform{Origin: centre}, HalfExtents: half}
}

// floor is a slab whose top is at height 0 over [0, size] on X and Z.
func floor(size float64) nav.Solid {
	return box(vec{X: size / 2, Y: -0.25, Z: size / 2}, vec{X: size / 2, Y: 0.25, Z: size / 2})
}

// tilted turns a box about Z, raising its +X end by angle.
func tilted(centre, half vec, angle float64) nav.Solid {
	s, c := math.Sincos(angle)
	b := box(centre, half)
	b.Transform.Axes = [3]vec{{X: c, Y: s}, {X: -s, Y: c}, {Z: 1}}
	return b
}

func bake(t testing.TB, cfg nav.MeshConfig, solids ...nav.Solid) nav.Mesh {
	t.Helper()
	m, err := nav.BakeMesh(cfg, solids)
	if err != nil {
		t.Fatal(err)
	}
	checkPolygons(t, m)
	return m
}

// checkPolygons checks that every polygon is convex and counter-clockwise
// from above, and that links go both ways.
func checkPolygons(t testing.TB, m nav.Mesh) {
	t.Helper()
	for _, r := range m.Refs(nil) {
		p, _ := m.Polygon(r, nil)
		if len(p) < 3 || len(p) > 6 {
			t.Fatalf("polygon %x has %d corners", r, len(p))
		}
		for i := range p {
			a, b, c := p[i], p[(i+1)%len(p)], p[(i+2)%len(p)]
			if cross := (b.X-a.X)*(c.Z-a.Z) - (b.Z-a.Z)*(c.X-a.X); cross < 0 {
				t.Fatalf("polygon %x is not convex counter-clockwise at %v: %v", r, b, p)
			}
		}
		for _, n := range m.Neighbours(r, nil) {
			back := false
			for _, o := range m.Neighbours(n, nil) {
				back = back || o == r
			}
			if !back {
				t.Fatalf("polygon %x links to %x, which does not link back", r, n)
			}
		}
	}
}

func polyArea(p []vec) float64 {
	a := 0.0
	for i := range p {
		j := (i + 1) % len(p)
		a += p[i].X*p[j].Z - p[j].X*p[i].Z
	}
	return a / 2
}

func meshArea(m nav.Mesh, keep func(p []vec) bool) float64 {
	sum := 0.0
	for _, r := range m.Refs(nil) {
		if p, _ := m.Polygon(r, nil); keep == nil || keep(p) {
			sum += polyArea(p)
		}
	}
	return sum
}

func pathLength(p []vec) float64 {
	l := 0.0
	for i := 1; i < len(p); i++ {
		l += math.Hypot(p[i].X-p[i-1].X, p[i].Z-p[i-1].Z)
	}
	return l
}

// checkWalk checks that a straight walk joins each pair of corners on the
// mesh.
func checkWalk(t *testing.T, m nav.Mesh, q *nav.MeshQuery, p nav.MeshPath) {
	t.Helper()
	for i := 1; i < len(p.Points); i++ {
		// Corners touch walls: start a hair along the leg.
		a, b := p.Points[i-1], p.Points[i]
		a = vec{X: a.X + (b.X-a.X)*1e-6, Y: a.Y, Z: a.Z + (b.Z-a.Z)*1e-6}
		if h := q.Raycast(m, a, b); h.Hit && h.T < 0.999 {
			t.Fatalf("leg %d from %v to %v leaves the mesh at %.3f: %+v", i, p.Points[i-1], p.Points[i], h.T, p.Points)
		}
	}
}

// A plain floor is one surface, eroded by the radius and the cell lost to
// the drop at its edge.
func TestMeshFlatFloor(t *testing.T) {
	m := bake(t, meshConfig(10), floor(10))
	if x, z := m.Tiles(); x != 2 || z != 2 {
		t.Fatalf("tiles %d by %d, want 2 by 2", x, z)
	}
	for _, r := range m.Refs(nil) {
		p, _ := m.Polygon(r, nil)
		for _, v := range p {
			if math.Abs(v.Y) > 1e-9 || v.X < 0.6-1e-9 || v.X > 9.4+1e-9 || v.Z < 0.6-1e-9 || v.Z > 9.4+1e-9 {
				t.Fatalf("corner %v off the eroded floor", v)
			}
		}
	}
	if a, want := meshArea(m, nil), 8.8*8.8; math.Abs(a-want) > 0.01 {
		t.Fatalf("area %.3f, want %.3f", a, want)
	}
	var q nav.MeshQuery
	path := q.Find(m, vec{X: 1, Z: 1}, vec{X: 9, Z: 8})
	if path.Partial || len(path.Points) != 2 {
		t.Fatalf("path across an open floor: %+v", path)
	}
	if l := pathLength(path.Points); math.Abs(l-math.Hypot(8, 7)) > 1e-9 {
		t.Fatalf("length %.4f, want %.4f", l, math.Hypot(8, 7))
	}
	r, at, ok := m.Nearest(vec{X: 5, Y: 0.7, Z: 5}, vec{X: 1, Y: 2, Z: 1})
	if !ok || at != (vec{X: 5, Y: 0, Z: 5}) || r == nav.NoPoly {
		t.Fatalf("nearest %x %v %v", r, at, ok)
	}
}

// A ramp steeper than the agent climbs is no ground; a gentle one is.
func TestMeshRampSlope(t *testing.T) {
	// A deck 2 m up from x = 12 to 16, and a ramp to it ending at x = 12.
	deck := box(vec{X: 14, Y: 1.75, Z: 4}, vec{X: 2, Y: 0.25, Z: 3})
	for _, c := range []struct {
		name  string
		angle float64
		reach bool
	}{{"steep", 60 * math.Pi / 180, false}, {"gentle", 20 * math.Pi / 180, true}} {
		t.Run(c.name, func(t *testing.T) {
			run := 2 / math.Tan(c.angle)
			length := math.Hypot(run, 2)
			mid := vec{X: 12 - run/2, Y: 1, Z: 4}
			// The ramp's top face passes through mid: lower the box by its
			// half thickness along its own up axis.
			s, co := math.Sincos(c.angle)
			ramp := tilted(vec{X: mid.X + 0.1*s, Y: mid.Y - 0.1*co, Z: 4}, vec{X: length / 2, Y: 0.1, Z: 1.5}, c.angle)
			m := bake(t, meshConfig(16), floor(16), deck, ramp)
			// Polygons follow the ramp only at their corners: there is no
			// detail mesh yet, so heights inside them are rough.
			_, at, ok := m.Nearest(vec{X: mid.X, Y: 1, Z: 4}, vec{X: 0.1, Y: 0.5, Z: 0.1})
			if ok != c.reach || ok && math.Abs(at.Y-1) > 0.5 {
				t.Fatalf("mesh on the middle of the ramp: %v at %v", ok, at)
			}
			var q nav.MeshQuery
			path := q.Find(m, vec{X: 2, Z: 4}, vec{X: 14, Y: 2, Z: 4})
			if path.Partial == c.reach {
				t.Fatalf("path to the deck: partial %v, %v", path.Partial, path.Reason)
			}
			if c.reach {
				checkWalk(t, m, &q, path)
			}
		})
	}
}

// A step higher than the climb cuts the floor off; a lower one does not.
func TestMeshStep(t *testing.T) {
	for _, c := range []struct {
		height float64
		reach  bool
	}{{0.6, false}, {0.3, true}} {
		t.Run(fmt.Sprint(c.height), func(t *testing.T) {
			step := box(vec{X: 9, Y: c.height / 2, Z: 5}, vec{X: 3, Y: c.height / 2, Z: 5})
			m := bake(t, meshConfig(12), floor(12), step)
			top := meshArea(m, func(p []vec) bool { return math.Abs(p[0].Y-c.height) < 0.11 })
			if top < 10 {
				t.Fatalf("the top of the step has %.2f m² of mesh", top)
			}
			var q nav.MeshQuery
			path := q.Find(m, vec{X: 2, Z: 5}, vec{X: 10, Y: c.height, Z: 5})
			if path.Partial == c.reach {
				t.Fatalf("path onto the step: partial %v, %v", path.Partial, path.Reason)
			}
			if !c.reach && path.Reason != nav.Unreachable {
				t.Fatalf("reason %v, want unreachable", path.Reason)
			}
		})
	}
}

// A gap narrower than the agent closes; a wide one stays open.
func TestMeshNarrowGap(t *testing.T) {
	for _, c := range []struct {
		gap   float64
		reach bool
	}{{0.6, false}, {1.6, true}} {
		t.Run(fmt.Sprint(c.gap), func(t *testing.T) {
			// A wall across the room at x = 6, open only at the gap.
			half := (12 - c.gap) / 4
			lower := box(vec{X: 6, Y: 1, Z: half}, vec{X: 0.2, Y: 1, Z: half})
			upper := box(vec{X: 6, Y: 1, Z: 12 - half}, vec{X: 0.2, Y: 1, Z: half})
			m := bake(t, meshConfig(12), floor(12), lower, upper)
			var q nav.MeshQuery
			path := q.Find(m, vec{X: 2, Z: 3}, vec{X: 10, Z: 9})
			if path.Partial == c.reach {
				t.Fatalf("path through the gap: partial %v, %v", path.Partial, path.Reason)
			}
			if !c.reach {
				return
			}
			checkWalk(t, m, &q, path)
			// The way through the middle of the gap, around the eroded
			// ends of the wall, is the shortest there is.
			lo, hi := vec{X: 5.8 - 0.4, Z: 6 - c.gap/2 + 0.4}, vec{X: 6.2 + 0.4, Z: 6 + c.gap/2 - 0.4}
			best := math.Hypot(lo.X-2, lo.Z-3) + math.Hypot(hi.X-lo.X, hi.Z-lo.Z) + math.Hypot(10-hi.X, 9-hi.Z)
			if l := pathLength(path.Points); l < best-0.3 || l > best*1.05 {
				t.Fatalf("length %.3f, shortest about %.3f: %v", l, best, path.Points)
			}
		})
	}
}

// Boxes that overlap make one surface, without seams where they meet.
func TestMeshOverlappingBoxes(t *testing.T) {
	a := box(vec{X: 4, Y: -0.25, Z: 5}, vec{X: 4, Y: 0.25, Z: 3})
	b := box(vec{X: 8, Y: -0.25, Z: 5}, vec{X: 4, Y: 0.25, Z: 3})
	m := bake(t, meshConfig(12), a, b)
	if area, want := meshArea(m, nil), (12-1.2)*(6-1.2); math.Abs(area-want) > 0.05 {
		t.Fatalf("area %.3f, want %.3f", area, want)
	}
	var q nav.MeshQuery
	path := q.Find(m, vec{X: 1, Z: 5}, vec{X: 11, Z: 5})
	if path.Partial || len(path.Points) != 2 {
		t.Fatalf("path along the joined boxes: %+v", path)
	}
}

// A deck overhead leaves the floor under it walkable, and is ground of its
// own.
func TestMeshBridge(t *testing.T) {
	deck := box(vec{X: 6, Y: 2.4, Z: 6}, vec{X: 6, Y: 0.1, Z: 1.5})
	m := bake(t, meshConfig(12), floor(12), deck)
	under, at, ok := m.Nearest(vec{X: 6, Y: 0, Z: 6}, vec{X: 0.1, Y: 0.5, Z: 0.1})
	if !ok || math.Abs(at.Y) > 1e-9 {
		t.Fatalf("floor under the deck: %v at %v", ok, at)
	}
	over, at, ok := m.Nearest(vec{X: 6, Y: 2.5, Z: 6}, vec{X: 0.1, Y: 0.5, Z: 0.1})
	if !ok || math.Abs(at.Y-2.5) > 1e-9 || over == under {
		t.Fatalf("deck: %v at %v", ok, at)
	}
	var q nav.MeshQuery
	if p := q.Find(m, vec{X: 6, Z: 1}, vec{X: 6, Z: 11}); p.Partial || len(p.Points) != 2 {
		t.Fatalf("walk under the deck: %+v", p)
	}
	if p := q.Find(m, vec{X: 6, Z: 1}, vec{X: 6, Y: 2.5, Z: 6}); !p.Partial {
		t.Fatalf("climbed onto the deck: %+v", p)
	}
}

// Height fields and spheres, capsules and meshes bake too.
func TestMeshShapes(t *testing.T) {
	const n = 41
	heights := make([]float64, n*n)
	for j := range n {
		for i := range n {
			heights[j*n+i] = 0.5 * math.Sin(float64(i)/6) * math.Cos(float64(j)/7)
		}
	}
	ground := nav.Solid{Shape: nav.SolidGround, Spacing: 0.4, Width: n, Depth: n, Heights: heights}
	rock := nav.Solid{Shape: nav.SolidSphere, Transform: nav.Transform{Origin: vec{X: 8, Y: 0.5, Z: 8}}, Radius: 1.2}
	post := nav.Solid{Shape: nav.SolidCapsule, Transform: nav.Transform{Origin: vec{X: 4, Y: 1, Z: 12}}, Radius: 0.5, Height: 2}
	// A ledge 1 m up, as a mesh wound counter-clockwise from above.
	ledge := nav.Solid{Shape: nav.SolidMesh, Vertices: []vec{{X: 12, Y: 1, Z: 2}, {X: 12, Y: 1, Z: 6}, {X: 15, Y: 1, Z: 6}, {X: 15, Y: 1, Z: 2}},
		Indices: []int32{0, 1, 2, 0, 2, 3}}
	m := bake(t, meshConfig(16), ground, rock, post, ledge)
	if a := meshArea(m, nil); a < 150 {
		t.Fatalf("only %.1f m² of ground", a)
	}
	// No ground at the foot of the rock and the post.
	for _, p := range []vec{{X: 8, Y: 0, Z: 8}, {X: 4, Y: 0, Z: 12}} {
		if r, at, ok := m.Nearest(p, vec{X: 0.1, Y: 0.6, Z: 0.1}); ok && math.Hypot(at.X-p.X, at.Z-p.Z) < 1e-9 {
			t.Fatalf("mesh %x at %v inside a solid", r, at)
		}
	}
	ledgeArea := meshArea(m, func(p []vec) bool { return p[0].Y > 0.9 })
	if want := (3 - 0.8 - 0.4) * (4 - 0.8 - 0.4); math.Abs(ledgeArea-want) > 1 {
		t.Fatalf("ledge has %.2f m², want about %.2f", ledgeArea, want)
	}
	var q nav.MeshQuery
	path := q.Find(m, vec{X: 1, Z: 1}, vec{X: 14, Z: 14})
	if path.Partial {
		t.Fatalf("path over the hills: %v", path.Reason)
	}
	checkWalk(t, m, &q, path)
}

// A random field of crates, steps and walls on a few tiles.
func crates(seed uint64, size float64) []nav.Solid {
	r := rand.New(rand.NewPCG(seed, 7))
	solids := []nav.Solid{floor(size)}
	for range int(size * size / 12) {
		c := vec{X: r.Float64() * size, Z: r.Float64() * size}
		h := vec{X: 0.2 + r.Float64()*1.5, Y: 0.1 + r.Float64()*1.2, Z: 0.2 + r.Float64()*1.5}
		c.Y = h.Y
		s := box(c, h)
		if r.IntN(4) == 0 {
			s = tilted(c, h, (r.Float64()-0.5)*0.8)
		}
		if r.IntN(5) == 0 {
			s.Area = "mud"
		}
		solids = append(solids, s)
	}
	return solids
}

func encode(t testing.TB, m nav.Mesh) []byte {
	t.Helper()
	b, err := m.MarshalBinary()
	if err != nil {
		t.Fatal(err)
	}
	return b
}

// The same solids bake the same bytes, and re-baking a tile gives what a
// fresh bake of the whole would.
func TestMeshDeterministic(t *testing.T) {
	cfg := meshConfig(24)
	solids := crates(1, 24)
	a := encode(t, bake(t, cfg, solids...))
	for range 3 {
		if b := encode(t, bake(t, cfg, solids...)); !bytes.Equal(a, b) {
			t.Fatal("two bakes differ")
		}
	}
	m := bake(t, cfg, solids...)
	moved := append([]nav.Solid(nil), solids...)
	old := moved[5]
	moved[5].Transform.Origin.X += 3
	changed := nav.Bounds{
		Min: vec{X: old.Transform.Origin.X - 3, Y: -1, Z: old.Transform.Origin.Z - 3},
		Max: vec{X: old.Transform.Origin.X + 6, Y: 5, Z: old.Transform.Origin.Z + 3},
	}
	re, err := m.Rebake(moved, changed)
	if err != nil {
		t.Fatal(err)
	}
	checkPolygons(t, re)
	if !bytes.Equal(encode(t, re), encode(t, bake(t, cfg, moved...))) {
		t.Fatal("a rebaked tile differs from a fresh bake")
	}
	if !bytes.Equal(encode(t, m), a) {
		t.Fatal("rebaking changed the original mesh")
	}
}

// The bytes of two baked scenes and the corners of paths across one,
// recorded. Re-record them when a change to the bake or the search is
// meant.
func TestMeshGolden(t *testing.T) {
	const want = "f15b8289a68e3d44cd1da3f78542a7f4989e295ebb13f91bb82fa93fd022ff9a"
	h := sha256.New()
	h.Write(encode(t, bake(t, meshConfig(10), floor(10))))
	m := bake(t, meshConfig(24), crates(2, 24)...)
	h.Write(encode(t, m))
	r := rand.New(rand.NewPCG(2, 2))
	var q nav.MeshQuery
	for range 50 {
		p := q.Find(m, vec{X: r.Float64() * 24, Z: r.Float64() * 24}, vec{X: r.Float64() * 24, Z: r.Float64() * 24})
		fmt.Fprint(h, p.Reason, p.Expanded, math.Float64bits(p.Cost), p.Polys)
		for _, c := range p.Points {
			fmt.Fprint(h, math.Float64bits(c.X), math.Float64bits(c.Y), math.Float64bits(c.Z))
		}
	}
	if got := fmt.Sprintf("%x", h.Sum(nil)); got != want {
		t.Fatalf("baked bytes or paths changed: %s", got)
	}
}

// segmentHitsRect reports whether the segment from a to b on the XZ plane
// crosses the rectangle from lo to hi.
func segmentHitsRect(a, b, lo, hi vec) bool {
	t0, t1 := 0.0, 1.0
	for _, ax := range [][4]float64{{a.X, b.X - a.X, lo.X, hi.X}, {a.Z, b.Z - a.Z, lo.Z, hi.Z}} {
		p, d, l, h := ax[0], ax[1], ax[2], ax[3]
		if d == 0 {
			if p <= l || p >= h {
				return false
			}
			continue
		}
		s0, s1 := (l-p)/d, (h-p)/d
		if s0 > s1 {
			s0, s1 = s1, s0
		}
		t0, t1 = max(t0, s0), min(t1, s1)
	}
	return t0 < t1
}

// Paths across the crates stay on the mesh and out of every crate the
// agent cannot climb.
func TestMeshPathsAvoidSolids(t *testing.T) {
	const size = 24
	for seed := range uint64(20) {
		solids := crates(seed+3, size)
		m := bake(t, meshConfig(size), solids...)
		r := rand.New(rand.NewPCG(seed, 9))
		var q nav.MeshQuery
		complete := 0
		for range 200 {
			a, b := vec{X: r.Float64() * size, Z: r.Float64() * size}, vec{X: r.Float64() * size, Z: r.Float64() * size}
			path := q.Find(m, a, b)
			if path.Reason == nav.StartBlocked || path.Reason == nav.GoalBlocked {
				continue
			}
			if !path.Partial {
				complete++
			}
			if len(path.Polys) == 0 || len(path.Points) < 1 {
				t.Fatalf("empty path %+v", path)
			}
			checkWalk(t, m, &q, path)
			for i := 1; i < len(path.Points); i++ {
				a, b := path.Points[i-1], path.Points[i]
				if a.Y > 0.05 || b.Y > 0.05 {
					continue // on or up to a crate
				}
				for _, s := range solids[1:] {
					h := s.HalfExtents
					if s.Transform.Axes != ([3]vec{}) || 2*h.Y <= 0.45 {
						continue
					}
					// Walls keep the radius from a crate give or take a
					// cell of voxels and MaxEdgeError cells of simplification,
					// which leaves no margin here: no leg enters a crate.
					c, pad := s.Transform.Origin, 0.0
					lo, hi := vec{X: c.X - h.X - pad, Z: c.Z - h.Z - pad}, vec{X: c.X + h.X + pad, Z: c.Z + h.Z + pad}
					if segmentHitsRect(a, b, lo, hi) {
						t.Fatalf("seed %d: leg from %v to %v cuts a crate at %v of %v", seed, a, b, c, h)
					}
				}
			}
		}
		if complete < 50 {
			t.Fatalf("seed %d: only %d complete paths", seed, complete)
		}
	}
}

// Mud costs more, so a profile that hates it walks around.
func TestMeshAreaCosts(t *testing.T) {
	mud := box(vec{X: 6, Y: -0.25, Z: 4}, vec{X: 2, Y: 0.25, Z: 4})
	mud.Area = "mud"
	m := bake(t, meshConfig(12), floor(12), mud)
	careful, err := nav.NewProfile([]nav.AreaCost{{Kind: "mud", Cost: 10}})
	if err != nil {
		t.Fatal(err)
	}
	never, err := nav.NewProfile([]nav.AreaCost{{Kind: "mud", Forbidden: true}})
	if err != nil {
		t.Fatal(err)
	}
	start, goal := vec{X: 2, Z: 3}, vec{X: 10, Z: 3}
	plain := (&nav.MeshQuery{}).Find(m, start, goal)
	q := nav.MeshQuery{Profile: careful}
	around := q.Find(m, start, goal)
	if plain.Partial || around.Partial || pathLength(around.Points) < pathLength(plain.Points)+2 {
		t.Fatalf("plain %v, careful %v", plain.Points, around.Points)
	}
	for _, p := range around.Points {
		if p.X > 4.2 && p.X < 7.8 && p.Z < 7.8 {
			t.Fatalf("careful path wades at %v", p)
		}
	}
	q.Profile = never
	if p := q.Find(m, start, goal); p.Partial {
		t.Fatalf("forbidden mud blocks the way round: %v", p.Reason)
	}
}

// A ray along the floor stops at a wall and says which way it faces.
func TestMeshRaycast(t *testing.T) {
	wall := box(vec{X: 6, Y: 1, Z: 6}, vec{X: 0.2, Y: 1, Z: 4})
	m := bake(t, meshConfig(12), floor(12), wall)
	var q nav.MeshQuery
	h := q.Raycast(m, vec{X: 2, Z: 6}, vec{X: 10, Z: 6})
	if !h.Hit || math.Abs(2+8*h.T-5.4) > 0.21 || h.Normal.X > -0.99 {
		t.Fatalf("ray into the wall: %+v", h)
	}
	if h := q.Raycast(m, vec{X: 2, Z: 1}, vec{X: 10, Z: 1}); h.Hit || h.T != 1 {
		t.Fatalf("ray past the wall: %+v", h)
	}
}

// The cache hands back what a search would find, until a tile it touched
// changes.
func TestMeshPathCache(t *testing.T) {
	cfg := meshConfig(48)
	solids := []nav.Solid{floor(48), box(vec{X: 12, Y: 1, Z: 8}, vec{X: 0.3, Y: 1, Z: 8})}
	m := bake(t, cfg, solids...)
	cache := nav.NewPathCache(8)
	cached := nav.MeshQuery{Cache: cache}
	var plain nav.MeshQuery
	start, goal := vec{X: 4, Z: 4}, vec{X: 20, Z: 4}
	same := func(m nav.Mesh, wantCached bool) nav.MeshPath {
		t.Helper()
		got, want := cached.Find(m, start, goal), plain.Find(m, start, goal)
		if got.Cached != wantCached {
			t.Fatalf("cached %v, want %v", got.Cached, wantCached)
		}
		if fmt.Sprint(got.Points, got.Polys, got.Cost, got.Reason) != fmt.Sprint(want.Points, want.Polys, want.Cost, want.Reason) {
			t.Fatalf("cache gives %v, search %v", got.Points, want.Points)
		}
		return got
	}
	first := same(m, false)
	same(m, true)
	// Nearby points in the same polygons share the corridor.
	if p := cached.Find(m, vec{X: 4.1, Z: 4.1}, vec{X: 20.1, Z: 4.1}); !p.Cached {
		t.Fatal("no hit for points in the same polygons")
	}
	// A crate in a corner no search came near keeps the entry.
	far := append(solids[:2:2], box(vec{X: 44, Y: 0.5, Z: 44}, vec{X: 0.5, Y: 0.5, Z: 0.5}))
	m2, err := m.Rebake(far, nav.Bounds{Min: vec{X: 43, Y: 0, Z: 43}, Max: vec{X: 45, Y: 1, Z: 45}})
	if err != nil {
		t.Fatal(err)
	}
	same(m2, true)
	// Opening the wall changes the corridor.
	open := []nav.Solid{floor(48), box(vec{X: 12, Y: 1, Z: 14}, vec{X: 0.3, Y: 1, Z: 2}), far[2]}
	m3, err := m2.Rebake(open, nav.Bounds{Min: vec{X: 11, Y: 0, Z: 0}, Max: vec{X: 13, Y: 2, Z: 16}})
	if err != nil {
		t.Fatal(err)
	}
	if p := same(m3, false); pathLength(p.Points) >= pathLength(first.Points)-1 {
		t.Fatalf("open wall: length %.2f, before %.2f", pathLength(p.Points), pathLength(first.Points))
	}
	same(m3, true)
	if hits, misses := cache.Stats(); hits != 4 || misses != 2 {
		t.Fatalf("hits %d, misses %d", hits, misses)
	}
	// A warm query with a warm cache allocates nothing.
	if n := testing.AllocsPerRun(20, func() { cached.Find(m3, start, goal) }); n != 0 {
		t.Fatalf("%v allocations per cached query", n)
	}
	if n := testing.AllocsPerRun(20, func() { plain.Find(m3, start, goal) }); n != 0 {
		t.Fatalf("%v allocations per query", n)
	}
}

func TestMeshConfigErrors(t *testing.T) {
	bad := []func(c *nav.MeshConfig){
		func(c *nav.MeshConfig) { c.CellSize = 0 },
		func(c *nav.MeshConfig) { c.TileSize = 4 },
		func(c *nav.MeshConfig) { c.MaxSlope = 2 },
		func(c *nav.MeshConfig) { c.Bounds.Max.X = -1 },
		func(c *nav.MeshConfig) { c.AgentHeight = math.NaN() },
	}
	for i, f := range bad {
		c := meshConfig(10)
		f(&c)
		if _, err := nav.BakeMesh(c, nil); err == nil {
			t.Errorf("config %d accepted", i)
		}
	}
	if _, err := nav.BakeMesh(meshConfig(10), []nav.Solid{{Shape: nav.SolidMesh, Vertices: []vec{{}}, Indices: []int32{0, 1, 2}}}); err == nil {
		t.Error("mesh with bad indices accepted")
	}
}

func BenchmarkBakeMesh(b *testing.B) {
	for _, size := range []float64{24, 64} {
		solids := crates(4, size)
		cfg := meshConfig(size)
		b.Run(fmt.Sprint(size), func(b *testing.B) {
			b.ReportAllocs()
			for b.Loop() {
				if _, err := nav.BakeMesh(cfg, solids); err != nil {
					b.Fatal(err)
				}
			}
		})
	}
}

func BenchmarkRebakeTile(b *testing.B) {
	solids := crates(4, 64)
	m := bake(b, meshConfig(64), solids...)
	changed := nav.Bounds{Min: vec{X: 30, Y: 0, Z: 30}, Max: vec{X: 31, Y: 1, Z: 31}}
	b.ReportAllocs()
	for b.Loop() {
		if _, err := m.Rebake(solids, changed); err != nil {
			b.Fatal(err)
		}
	}
}

// farPair finds two places across the crates with a path between them.
func farPair(b *testing.B, m nav.Mesh) (vec, vec) {
	var q nav.MeshQuery
	for i := range 20 {
		start, goal := vec{X: 1 + float64(i)/4, Z: 2 + float64(i)/3}, vec{X: 62 - float64(i)/5, Z: 61 - float64(i)/4}
		if p := q.Find(m, start, goal); !p.Partial && pathLength(p.Points) > 70 {
			return start, goal
		}
	}
	b.Fatal("no path across the crates")
	return vec{}, vec{}
}

func BenchmarkMeshFind(b *testing.B) {
	m := bake(b, meshConfig(64), crates(4, 64)...)
	start, goal := farPair(b, m)
	for _, c := range []struct {
		name  string
		cache *nav.PathCache
	}{{"search", nil}, {"cached", nav.NewPathCache(16)}} {
		b.Run(c.name, func(b *testing.B) {
			q := nav.MeshQuery{Cache: c.cache}
			if p := q.Find(m, start, goal); p.Partial {
				b.Fatal(p.Reason)
			}
			b.ReportAllocs()
			for b.Loop() {
				q.Find(m, start, goal)
			}
		})
	}
}

func BenchmarkMeshRaycast(b *testing.B) {
	m := bake(b, meshConfig(64), crates(4, 64)...)
	start, goal := farPair(b, m)
	var q nav.MeshQuery
	q.Raycast(m, start, goal)
	b.ReportAllocs()
	for b.Loop() {
		q.Raycast(m, start, goal)
	}
}
