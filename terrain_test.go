package nav_test

import (
	"fmt"
	"math"
	"math/rand/v2"
	"strings"
	"testing"

	nav "github.com/trogonengine/navigation"
)

func picture(g nav.Grid, w, h int) string {
	var b strings.Builder
	for z := range h {
		for x := range w {
			if g.Open(nav.Cell{X: x, Z: z}) {
				b.WriteByte('.')
			} else {
				b.WriteByte('#')
			}
		}
		b.WriteByte('\n')
	}
	return b.String()
}

func TestBakeTerrain(t *testing.T) {
	// A plateau of 100 cm in the east, with a ramp along the top row.
	plateau := []int32{
		0, 30, 60, 90, 100,
		0, 0, 0, 100, 100,
		0, 0, 0, 100, 100,
	}
	for name, c := range map[string]struct {
		change func(*nav.Terrain)
		want   string
	}{
		"cliff":     {func(*nav.Terrain) {}, "..#..\n...#.\n...#.\n"},
		"keep":      {func(t *nav.Terrain) { t.Keep = make([]bool, 15); t.Keep[2], t.Keep[8] = true, true }, ".....\n..#..\n...#.\n"},
		"all steps": {func(t *nav.Terrain) { t.MaxStep = 100 }, ".....\n.....\n.....\n"},
		"solid":     {func(t *nav.Terrain) { t.MaxStep = 100; t.Solid = make([]bool, 15); t.Solid[7] = true }, ".....\n..#..\n.....\n"},
		"clearance": {func(t *nav.Terrain) {
			t.MaxStep, t.Clearance = 100, 1
			t.Solid, t.Keep = make([]bool, 15), make([]bool, 15)
			t.Solid[0], t.Keep[1] = true, true
		}, "#....\n##...\n.....\n"},
	} {
		t.Run(name, func(t *testing.T) {
			in := nav.Terrain{Width: 5, Height: 3, Elevation: plateau, MaxStep: 40}
			c.change(&in)
			g, err := nav.BakeTerrain(in)
			if err != nil {
				t.Fatal(err)
			}
			if got := picture(g, 5, 3); got != c.want {
				t.Fatalf("got\n%swant\n%s", got, c.want)
			}
		})
	}
}

func TestBakeTerrainRefuses(t *testing.T) {
	for name, in := range map[string]nav.Terrain{
		"empty":     {},
		"huge":      {Width: 5000, Height: 1},
		"short":     {Width: 2, Height: 2, Elevation: make([]int32, 3)},
		"solid":     {Width: 2, Height: 2, Elevation: make([]int32, 4), Solid: make([]bool, 1)},
		"keep":      {Width: 2, Height: 2, Elevation: make([]int32, 4), Keep: make([]bool, 5)},
		"step":      {Width: 2, Height: 2, Elevation: make([]int32, 4), MaxStep: -1},
		"clearance": {Width: 2, Height: 2, Elevation: make([]int32, 4), Clearance: -1},
	} {
		if _, err := nav.BakeTerrain(in); err == nil {
			t.Errorf("%s: no error", name)
		}
	}
}

// No pair of open neighbours is farther apart than the step, whatever the
// ground, and widening matches a search of the whole neighbourhood.
func TestBakeTerrainProperties(t *testing.T) {
	r := rand.New(rand.NewPCG(1, 2))
	for range 300 {
		w, h := 1+r.IntN(12), 1+r.IntN(12)
		in := nav.Terrain{Width: w, Height: h, MaxStep: 40, Elevation: make([]int32, w*h), Keep: make([]bool, w*h), Solid: make([]bool, w*h)}
		for i := range in.Elevation {
			in.Elevation[i] = int32(r.IntN(120))
			in.Keep[i], in.Solid[i] = r.IntN(5) == 0, r.IntN(10) == 0
		}
		in.Elevation[0] = []int32{0, math.MinInt32, math.MaxInt32}[r.IntN(3)]
		g, err := nav.BakeTerrain(in)
		if err != nil {
			t.Fatal(err)
		}
		at := func(x, z int) int64 { return int64(in.Elevation[z*w+x]) }
		for z := range h {
			for x := range w {
				for _, o := range []nav.Cell{{X: x + 1, Z: z}, {X: x, Z: z + 1}} {
					if g.Open(nav.Cell{X: x, Z: z}) && g.Open(o) && max(at(x, z)-at(o.X, o.Z), at(o.X, o.Z)-at(x, z)) > 40 {
						t.Fatalf("open step from %d,%d to %v\n%s", x, z, o, picture(g, w, h))
					}
				}
			}
		}
		in.Clearance = 1 + r.IntN(3)
		wide, err := nav.BakeTerrain(in)
		if err != nil {
			t.Fatal(err)
		}
		for z := range h {
			for x := range w {
				want := g.Open(nav.Cell{X: x, Z: z})
				for dz := -in.Clearance; dz <= in.Clearance && !in.Keep[z*w+x]; dz++ {
					for dx := -in.Clearance; dx <= in.Clearance; dx++ {
						if c := (nav.Cell{X: x + dx, Z: z + dz}); c.X >= 0 && c.Z >= 0 && c.X < w && c.Z < h && !g.Open(c) {
							want = false
						}
					}
				}
				if got := wide.Open(nav.Cell{X: x, Z: z}); got != want {
					t.Fatalf("clearance %d at %d,%d: open %v, want %v\n%s\n%s", in.Clearance, x, z, got, want, picture(g, w, h), picture(wide, w, h))
				}
			}
		}
	}
}

func BenchmarkBakeTerrain(b *testing.B) {
	in := nav.Terrain{Width: 512, Height: 512, Elevation: make([]int32, 512*512), MaxStep: 40, Clearance: 1}
	for i := range in.Elevation {
		in.Elevation[i] = int32(300 * math.Sin(float64(i%512)/9) * math.Cos(float64(i/512)/7))
	}
	for b.Loop() {
		if _, err := nav.BakeTerrain(in); err != nil {
			b.Fatal(err)
		}
	}
}

func ExampleBakeTerrain() {
	// A bank of 90 cm splits the ground; the ramp at the bottom joins it.
	grid, err := nav.BakeTerrain(nav.Terrain{
		Width: 5, Height: 3, MaxStep: 40,
		Elevation: []int32{
			0, 0, 0, 90, 90,
			0, 0, 0, 90, 90,
			0, 0, 30, 60, 90,
		},
	})
	if err != nil {
		panic(err)
	}
	fmt.Println(grid.Find(nav.Cell{X: 1, Z: 0}, nav.Cell{X: 4, Z: 0}).Cost)
	// Output: 7
}
