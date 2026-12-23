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

// Grids past the dense limit search in tiles, up to the expansion cap.
func BenchmarkFindSparseCap(b *testing.B) {
	g, err := nav.Bake(600, 500, 0, []nav.Rect{{Min: nav.Cell{X: 110}, Max: nav.Cell{X: 110, Z: 499}}})
	if err != nil {
		b.Fatal(err)
	}
	b.ReportAllocs()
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

// A short walk on a large map should cost what it covers, not what the
// map does.
func BenchmarkFindLocal2048(b *testing.B) {
	g := mazeGrid(2048)
	b.ReportAllocs()
	for b.Loop() {
		if p := g.Find(nav.Cell{X: 1, Z: 2030}, nav.Cell{X: 6, Z: 1990}); p.Partial {
			b.Fatal(p)
		}
	}
}

// A sealed goal on a large map needs no search, even right after a door.
func BenchmarkQueryUnreachable4096(b *testing.B) {
	const n = 4096
	g, err := nav.Bake(n, n, 0, []nav.Rect{{Min: nav.Cell{X: 110}, Max: nav.Cell{X: 110, Z: n - 1}}})
	if err != nil {
		b.Fatal(err)
	}
	q := nav.Query{Start: nav.Cell{X: 5, Z: 3}, Goal: nav.Cell{X: 200, Z: 3}}
	query := func(b *testing.B, g nav.Grid) {
		if p := g.Query(q); p.Failure.Reason != nav.Unreachable || p.Expanded != 0 {
			b.Fatal(p)
		}
	}
	b.Run("Settled", func(b *testing.B) {
		b.ReportAllocs()
		for b.Loop() {
			query(b, g)
		}
	})
	b.Run("AfterDoor", func(b *testing.B) {
		b.ReportAllocs()
		for i := uint64(1); b.Loop(); i++ {
			next, err := g.WithDoor(i, []nav.Cell{{X: 3, Z: 3}}, false)
			if err != nil {
				b.Fatal(err)
			}
			query(b, next)
		}
	})
}

func BenchmarkBake4096(b *testing.B) {
	b.ReportAllocs()
	for b.Loop() {
		mazeGrid(4096)
	}
}

// A door relabels the regions of its grid, or of its block on a large one.
func BenchmarkDoor(b *testing.B) {
	for _, n := range []int{128, 512, 4096} {
		g := mazeGrid(n)
		b.Run(strconv.Itoa(n), func(b *testing.B) {
			b.ReportAllocs()
			for i := uint64(1); b.Loop(); i++ {
				if _, err := g.WithDoor(i, []nav.Cell{{X: 3, Z: 3}}, i%2 == 0); err != nil {
					b.Fatal(err)
				}
			}
		})
	}
}
