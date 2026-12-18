package nav_test

import (
	"math/rand/v2"
	"testing"

	"github.com/trogonengine/core"
	nav "github.com/trogonengine/navigation"
)

func randomRects(r *rand.Rand, w, h, n, size int) []nav.Rect {
	var out []nav.Rect
	for range n {
		a := cell{X: r.IntN(w), Z: r.IntN(h)}
		out = append(out, nav.Rect{Min: a, Max: cell{X: min(w-1, a.X+r.IntN(size)), Z: min(h-1, a.Z+r.IntN(size))}})
	}
	return out
}

func hashPath(h *core.StateHasher, p nav.Path) {
	h.Bool(p.Partial)
	h.Int64(int64(p.Expanded))
	h.Int64(int64(len(p.Cells)))
	for _, c := range p.Cells {
		h.Int64(int64(c.X))
		h.Int64(int64(c.Z))
	}
}

// The hash was recorded before areas, links and Search existed. Replays
// store these paths, so a grid without the new features must keep them.
func TestPlainPathsUnchanged(t *testing.T) {
	const want = uint64(0xac2cb2b5d2a0c151)
	r := rand.New(rand.NewPCG(1, 2))
	h := core.NewStateHasher(0)
	for i := range 4000 {
		w, d := 1+r.IntN(48), 1+r.IntN(48)
		if i%500 == 0 {
			w, d = 600+r.IntN(50), 450+r.IntN(50) // sparse
		}
		g, err := nav.Bake(w, d, r.IntN(2), randomRects(r, w, d, r.IntN(1+w*d/24), 1+max(w, d)/8))
		if err != nil {
			t.Fatal(err)
		}
		pick := func() cell { return cell{X: r.IntN(w+2) - 1, Z: r.IntN(d+2) - 1} }
		if i%3 == 0 {
			if g, err = g.WithDoor(1, []cell{{X: r.IntN(w), Z: r.IntN(d)}, {X: r.IntN(w), Z: r.IntN(d)}}, i%2 == 0); err != nil {
				t.Fatal(err)
			}
		}
		for range 6 {
			a, b := pick(), pick()
			hashPath(&h, g.Find(a, b))
			h.Bool(g.Clear(a, b))
		}
		from, to := nav.Room{Grid: g}, nav.Room{Grid: g, Origin: cell{X: w, Z: r.IntN(3)}}
		z := to.Origin.Z + r.IntN(d)
		if s, err := nav.Stitch(from, to, cell{X: w - 1, Z: min(z, d-1)}, cell{X: w, Z: min(z, d-1)}); err == nil {
			b := pick()
			hashPath(&h, s.Find(pick(), cell{X: b.X + w, Z: b.Z + to.Origin.Z}))
		}
	}
	if got := h.Sum64(); got != want {
		t.Fatalf("paths changed: hash %#x, want %#x", got, want)
	}
}
