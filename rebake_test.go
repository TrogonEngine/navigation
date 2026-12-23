package nav_test

import (
	"math"
	"math/rand/v2"
	"slices"
	"testing"

	nav "github.com/trogonengine/navigation"
)

// randomSolid is a solid of any shape, turned and placed anywhere around a
// square of the given size. Some hang over its edges or miss it.
func randomSolid(r *rand.Rand, size float64) nav.Solid {
	f := func(lo, hi float64) float64 { return lo + r.Float64()*(hi-lo) }
	s := nav.Solid{Shape: nav.SolidShape(r.IntN(5)), Unwalkable: r.IntN(5) == 0, Area: []string{"", "grass", "mud"}[r.IntN(3)]}
	s.Transform.Origin = vec{X: f(-4, size+4), Y: f(-1, 3), Z: f(-4, size+4)}
	if r.IntN(3) > 0 {
		sin, cos := math.Sincos(f(0, 7))
		s.Transform.Axes = [3]vec{{X: cos, Z: -sin}, {Y: 1}, {X: sin, Z: cos}}
		if r.IntN(2) == 0 { // lean over as well
			sin, cos = math.Sincos(f(-0.6, 0.6))
			a := s.Transform.Axes[2]
			s.Transform.Axes[1] = vec{X: -sin * a.X, Y: cos, Z: -sin * a.Z}
			s.Transform.Axes[2] = vec{X: cos * a.X, Y: sin, Z: cos * a.Z}
		}
	}
	switch s.Shape {
	case nav.SolidBox:
		s.HalfExtents = vec{X: f(0.1, 4), Y: f(0.05, 1), Z: f(0.1, 4)}
	case nav.SolidSphere, nav.SolidCapsule:
		s.Radius, s.Height = f(0.2, 2), f(0, 3)
	case nav.SolidMesh:
		for range 12 {
			s.Vertices = append(s.Vertices, vec{X: f(-5, 5), Y: f(-0.5, 0.5), Z: f(-5, 5)})
			s.Indices = append(s.Indices, int32(r.IntN(12)))
		}
	case nav.SolidGround:
		s.Width, s.Depth, s.Spacing = 2+r.IntN(20), 2+r.IntN(20), f(0.3, 2)
		for range s.Width * s.Depth {
			s.Heights = append(s.Heights, f(0, 0.4))
		}
	}
	return s
}

// sameMesh compares every polygon, its kind and its neighbours.
func sameMesh(t *testing.T, got, want nav.Mesh) {
	t.Helper()
	refs := want.Refs(nil)
	if !slices.Equal(got.Refs(nil), refs) {
		t.Fatalf("%d polygons, want %d", got.Polys(), want.Polys())
	}
	for _, ref := range refs {
		a, kindA := got.Polygon(ref, nil)
		b, kindB := want.Polygon(ref, nil)
		if !slices.Equal(a, b) || kindA != kindB || !slices.Equal(got.Neighbours(ref, nil), want.Neighbours(ref, nil)) {
			t.Fatalf("polygon %v differs", ref)
		}
	}
}

// Rebake looks only at what reaches the tiles it bakes again. The mesh has
// to be the one a new bake of all the solids gives.
func TestRebakeMatchesBake(t *testing.T) {
	const size = 24
	cfg := meshConfig(size)
	cfg.TileSize = 24
	r := rand.New(rand.NewPCG(3, 4))
	for range 40 {
		// Boxes that no change touches name the kinds in one order.
		solids := []nav.Solid{
			{HalfExtents: vec{X: size, Y: 0.1, Z: size}},
			{HalfExtents: vec{X: 1, Y: 0.1, Z: 1}, Area: "grass"},
			{HalfExtents: vec{X: 1, Y: 0.1, Z: 1}, Area: "mud"},
		}
		for range 1 + r.IntN(8) {
			solids = append(solids, randomSolid(r, size))
		}
		m := bake(t, cfg, solids...)
		for range 3 {
			// A box moves: the bounds hold it before and after.
			at := vec{X: r.Float64() * size, Y: 0.3, Z: r.Float64() * size}
			solids = append(solids, nav.Solid{HalfExtents: vec{X: 0.7, Y: 0.5, Z: 0.7}, Transform: nav.Transform{Origin: at}})
			var err error
			m, err = m.Rebake(solids, nav.Bounds{Min: vec{X: at.X - 0.7, Y: -0.2, Z: at.Z - 0.7}, Max: vec{X: at.X + 0.7, Y: 0.8, Z: at.Z + 0.7}})
			if err != nil {
				t.Fatal(err)
			}
			sameMesh(t, m, bake(t, cfg, solids...))
		}
	}
}

// A crate moves on a large ground.
func BenchmarkRebakeOnGround(b *testing.B) {
	const n = 513
	ground := nav.Solid{Shape: nav.SolidGround, Spacing: 1, Width: n, Depth: n, Heights: make([]float64, n*n)}
	for i := range ground.Heights {
		ground.Heights[i] = 0.2 + 0.1*math.Sin(float64(i%n)/9)*math.Cos(float64(i/n)/7)
	}
	solids := append(crates(4, 64), ground)
	m := bake(b, meshConfig(64), solids...)
	changed := nav.Bounds{Min: vec{X: 30, Y: 0, Z: 30}, Max: vec{X: 31, Y: 1, Z: 31}}
	b.ReportAllocs()
	for b.Loop() {
		if _, err := m.Rebake(solids, changed); err != nil {
			b.Fatal(err)
		}
	}
}
