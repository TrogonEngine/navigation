package nav_test

import (
	"fmt"
	"math"
	"math/rand/v2"
	"slices"
	"testing"

	nav "github.com/trogonengine/navigation"
)

// plaza spreads n agents over a level with pillars, with so many cells of
// ground for each, and gives the share that moves a searched path. The
// others stand idle.
func plaza(t testing.TB, n int, ground, moving float64) (nav.Grid, []nav.Agent) {
	t.Helper()
	size := int(math.Ceil(math.Sqrt(float64(n)*ground*9/8))) + 2
	var pillars []nav.Rect
	for z := 6; z+2 < size; z += 9 {
		for x := 6; x+2 < size; x += 9 {
			pillars = append(pillars, nav.Rect{Min: cell{X: x, Z: z}, Max: cell{X: x + 2, Z: z + 2}})
		}
	}
	g := must(nav.Bake(size, size, 0, pillars))
	r := rand.New(rand.NewPCG(uint64(n), 7))
	taken := map[cell]bool{}
	pick := func(near cell, within int) cell {
		for {
			c := cell{X: near.X + r.IntN(2*within+1) - within, Z: near.Z + r.IntN(2*within+1) - within}
			if g.Open(c) && !taken[c] {
				return c
			}
		}
	}
	agents := make([]nav.Agent, 0, n)
	for i := range n {
		from := pick(cell{X: size / 2, Z: size / 2}, size/2)
		taken[from] = true
		a := walker(i+1, from.Center())
		for k := range a.ID { // in no order, as in a game
			a.ID[k] = byte(r.Uint32())
		}
		a.Follow(nav.Trail{})
		if r.Float64() < moving {
			to := pick(from, min(size/2, 40))
			a.Follow(must(g.Smooth(g.Find(from, to), nav.Profile{}, from.Center(), to.Center())))
		}
		agents = append(agents, a)
	}
	return g, agents
}

// BenchmarkCrowd is one step of crowds of several sizes, packed and spread
// out, with everyone on the move or most standing still.
func BenchmarkCrowd(b *testing.B) {
	for _, s := range []struct {
		name           string
		ground, moving float64
	}{{"dense", 3, 1}, {"spread", 30, 1}, {"idle", 3, .05}, {"packed", 1.2, .5}} {
		for _, n := range []int{1000, 4000} {
			b.Run(fmt.Sprintf("%s/%d", s.name, n), func(b *testing.B) {
				g, start := plaza(b, n, s.ground, s.moving)
				c := newCrowd(b, nav.CrowdConfig{})
				agents := slices.Clone(start)
				b.ReportAllocs()
				for i := 0; b.Loop(); i++ {
					if i%300 == 0 {
						copy(agents, start)
					}
					if err := c.Step(g, tick, agents); err != nil {
						b.Fatal(err)
					}
					for i := range agents {
						agents[i].Advance(tick)
					}
				}
			})
		}
	}
}
