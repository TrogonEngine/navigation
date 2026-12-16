package nav_test

import (
	"strconv"
	"testing"

	nav "github.com/trogonengine/navigation"
)

// Rooms with staggered walls force a real search around obstacles.
func mazeGrid(n int) nav.Grid {
	var walls []nav.Rect
	for x := 8; x < n-8; x += 8 {
		if (x/8)%2 == 0 {
			walls = append(walls, nav.Rect{Min: nav.Cell{X: x, Z: 0}, Max: nav.Cell{X: x, Z: n - 6}})
		} else {
			walls = append(walls, nav.Rect{Min: nav.Cell{X: x, Z: 5}, Max: nav.Cell{X: x, Z: n - 1}})
		}
	}
	g, err := nav.Bake(n, n, 0, walls)
	if err != nil {
		panic(err)
	}
	return g
}

func BenchmarkFindMaze(b *testing.B) {
	for _, n := range []int{64, 128} {
		g := mazeGrid(n)
		b.Run(strconv.Itoa(n), func(b *testing.B) {
			for b.Loop() {
				p := g.Find(nav.Cell{X: 1, Z: n / 2}, nav.Cell{X: n - 2, Z: n / 2})
				if p.Partial {
					b.Fatal(p)
				}
			}
		})
	}
}

// Grids past the dense limit keep the sparse table and its expansion cap.
func BenchmarkFindSparseCap(b *testing.B) {
	g, err := nav.Bake(600, 500, 0, []nav.Rect{{Min: nav.Cell{X: 110}, Max: nav.Cell{X: 110, Z: 499}}})
	if err != nil {
		b.Fatal(err)
	}
	for b.Loop() {
		p := g.Find(nav.Cell{X: 5, Z: 3}, nav.Cell{X: 200, Z: 3})
		if p.Expanded != nav.MaxExpansions {
			b.Fatal(p)
		}
	}
}

// Scattered pillars over a 256×256 grid: long legs with steady detours.
func BenchmarkFindField256(b *testing.B) {
	const n = 256
	var walls []nav.Rect
	for z := 4; z < n-4; z += 8 {
		for x := 4 + z%16/2; x < n-8; x += 11 {
			walls = append(walls, nav.Rect{Min: nav.Cell{X: x, Z: z}, Max: nav.Cell{X: x + 3, Z: z + 5}})
		}
	}
	g, err := nav.Bake(n, n, 0, walls)
	if err != nil {
		b.Fatal(err)
	}
	b.ReportAllocs()
	for b.Loop() {
		if p := g.Find(nav.Cell{X: 1, Z: 1}, nav.Cell{X: n - 2, Z: n - 2}); p.Partial {
			b.Fatal(p)
		}
	}
}
