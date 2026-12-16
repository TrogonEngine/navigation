package nav_test

import (
	"context"
	"math"
	"slices"
	"testing"
	"time"
	"uuid"

	"github.com/trogonengine/core"
	"github.com/trogonengine/navigation"
)

type cell = nav.Cell

func TestPathUnreachableBounded(t *testing.T) {
	g, err := nav.Bake(220, 220, 0, []nav.Rect{{Min: cell{X: 110}, Max: cell{X: 110, Z: 219}}})
	if err != nil {
		t.Fatal(err)
	}
	p := g.Find(cell{X: 5, Z: 3}, cell{X: 200, Z: 3})
	if !p.Partial || p.Expanded > nav.MaxExpansions || p.Cells[len(p.Cells)-1] != (cell{X: 109, Z: 3}) {
		t.Fatal(p)
	}
}

func TestNavDoorRevalidation(t *testing.T) {
	grid, err := nav.Bake(9, 7, 0, []nav.Rect{{Min: cell{X: 4}, Max: cell{X: 4, Z: 2}}, {Min: cell{X: 4, Z: 4}, Max: cell{X: 4, Z: 6}}})
	if err != nil {
		t.Fatal(err)
	}
	a, b := cell{X: 1, Z: 3}, cell{X: 7, Z: 3}
	door := []cell{{X: 4, Z: 3}}
	closed, err := grid.WithDoor(10, door, false)
	if err != nil {
		t.Fatal(err)
	}
	if !grid.Clear(a, b) || closed.Clear(a, b) || !closed.Find(a, b).Partial {
		t.Fatal("stale route")
	}
	if _, err := closed.WithDoor(9, door, true); err == nil {
		t.Fatal("accepted stale door update")
	}
	open, err := closed.WithDoor(11, door, true)
	if err != nil || !slices.Equal(open.Find(a, b).Cells, []cell{a, b}) {
		t.Fatal("door did not reopen")
	}
	if grid.Clear(cell{X: 3, Z: 3}, cell{X: 4, Z: 4}) {
		t.Fatal("crossed corner")
	}
}

func TestPathJobLatency(t *testing.T) {
	g, err := nav.Bake(36, 36, 1, []nav.Rect{{Min: cell{X: 10, Z: 4}, Max: cell{X: 18, Z: 24}}})
	if err != nil {
		t.Fatal(err)
	}
	start, end := cell{X: 3, Z: 6}, cell{X: 22, Z: 18}
	run := func(speed int, restore bool) uint64 {
		group := core.NewTaskGroup(context.Background(), "paths", nil)
		defer func() {
			if err := group.Shutdown(time.Second); err != nil {
				t.Error(err)
			}
		}()
		epoch := uint64(1)
		gone := false
		owner, dead := uuid.UUID{1}, uuid.UUID{2}
		q := core.NewFixedJobs[nav.Path](group, func() uint64 { return epoch }, func(id uuid.UUID) bool { return id != dead || !gone })
		hash := core.NewStateHasher(0)
		count := 0
		for tick := uint64(1); tick <= 7; tick++ {
			if tick <= 4 {
				work := func(context.Context) (nav.Path, error) { return g.Find(start, end), nil }
				if err := q.Async("patrol", owner, tick, 3, work); err != nil {
					t.Fatal(err)
				}
				if tick == 1 {
					if err := q.Async("gone", dead, tick, 3, work); err != nil {
						t.Fatal(err)
					}
				}
			}
			if tick == 2 {
				gone = true
			}
			if tick == 3 && restore {
				saved, err := q.Capture()
				if err != nil {
					t.Fatal(err)
				}
				epoch++
				if err := saved(); err != nil {
					t.Fatal(err)
				}
			}
			if err := q.Join(tick, func(id uuid.UUID, p nav.Path, err error) {
				count++
				if err != nil || id != owner || tick != uint64(count)+3 || p.Partial {
					t.Fatalf("result %d at tick %d: %v %v", count, tick, p, err)
				}
				hash.Uint64(tick)
				hash.UUID(id)
				for i, c := range p.Cells {
					if i > 0 && !g.Clear(p.Cells[i-1], c) {
						t.Fatal("smoothed through a wall")
					}
					hash.Int64(int64(c.X))
					hash.Int64(int64(c.Z))
				}
			}); err != nil {
				t.Fatal(err)
			}
			time.Sleep(time.Second / time.Duration(60*speed))
		}
		if q.Len() != 0 || count != 4 {
			t.Fatal(count, q.Len())
		}
		return hash.Sum64()
	}
	want := run(1, false)
	if run(50, false) != want || run(50, true) != want {
		t.Fatal("pacing or restore changed the result")
	}
}

// Large grids use the sparse fallback. Make sure a sealed wall really
// exercises its cap, independently of the baked component shortcut.
func TestSparseExpansionCap(t *testing.T) {
	g, err := nav.Bake(600, 500, 0, []nav.Rect{{Min: cell{X: 110}, Max: cell{X: 110, Z: 499}}})
	if err != nil {
		t.Fatal(err)
	}
	p := g.Find(cell{X: 5, Z: 3}, cell{X: 200, Z: 3})
	if !p.Partial || p.Expanded != nav.MaxExpansions || p.Cells[len(p.Cells)-1] != (cell{X: 109, Z: 3}) {
		t.Fatal(p)
	}
}

func BenchmarkPathUnreachable(b *testing.B) {
	g, err := nav.Bake(220, 220, 0, []nav.Rect{{Min: cell{X: 110}, Max: cell{X: 110, Z: 219}}})
	if err != nil {
		b.Fatal(err)
	}
	for b.Loop() {
		p := g.Find(cell{X: 5, Z: 3}, cell{X: 200, Z: 3})
		if !p.Partial {
			b.Fatal(p)
		}
	}
}

func TestNavStitchAcrossSubScenes(t *testing.T) {
	a, err := nav.Bake(10, 8, 0, nil)
	if err != nil {
		t.Fatal(err)
	}
	b, err := nav.Bake(12, 9, 0, []nav.Rect{{Min: cell{X: 3}, Max: cell{X: 3, Z: 5}}})
	if err != nil {
		t.Fatal(err)
	}
	left := nav.Room{Grid: a, Origin: cell{X: -10, Z: -4}}
	right := nav.Room{Origin: cell{Z: -2}}
	start, exit, entry, end := cell{X: -7, Z: 1}, cell{X: -1}, cell{}, cell{X: 8}
	find := func() nav.Path {
		seam, err := nav.Stitch(left, right, exit, entry)
		if err != nil {
			t.Fatal(err)
		}
		return seam.Find(start, end)
	}
	if p := find(); !p.Partial || !slices.Equal(p.Cells, []cell{start, exit}) {
		t.Fatal("unloaded", p)
	}
	right.Grid = b
	p := find()
	if p.Partial || len(p.Cells) < 5 || p.Cells[1] != exit || p.Cells[2] != entry || p.Cells[len(p.Cells)-1] != end || p.Expanded > nav.MaxExpansions {
		t.Fatal("loaded", p)
	}
	closed, err := b.WithDoor(42, []cell{{Z: 2}}, false)
	if err != nil {
		t.Fatal(err)
	}
	right.Grid = closed
	if p := find(); !p.Partial || !slices.Equal(p.Cells, []cell{start, exit}) {
		t.Fatal("closed", p)
	}
	if _, err := nav.Stitch(left, right, exit, cell{Z: 1}); err == nil {
		t.Fatal("diagonal seam")
	}
}

func TestStitchAtWorldBoundary(t *testing.T) {
	g, err := nav.Bake(1, 1, 0, nil)
	if err != nil {
		t.Fatal(err)
	}
	edge := nav.Room{Grid: g, Origin: cell{X: math.MaxInt}}
	near := nav.Room{Grid: g, Origin: cell{X: math.MaxInt - 1}}
	far := nav.Room{Grid: g, Origin: cell{X: math.MinInt}}
	if _, err := nav.Stitch(edge, near, edge.Origin, near.Origin); err != nil {
		t.Fatal(err)
	}
	if _, err := nav.Stitch(edge, far, edge.Origin, far.Origin); err == nil {
		t.Error("connected opposite ends of the world")
	}
	link := nav.Link{Kind: "portal", From: edge.Origin, To: far.Origin, Cost: 1}
	if _, err := nav.Bridge(edge, far, link); err != nil {
		t.Errorf("rejected a long link: %v", err)
	}
	edge.Grid, err = nav.Bake(2, 1, 0, nil)
	if err != nil {
		t.Fatal(err)
	}
	if _, err := nav.Stitch(edge, near, edge.Origin, near.Origin); err == nil {
		t.Error("accepted a room that wraps across the world boundary")
	}
}

func BenchmarkPathJoin50x(b *testing.B) {
	g, err := nav.Bake(220, 220, 0, []nav.Rect{{Min: cell{X: 110}, Max: cell{X: 110, Z: 219}}})
	if err != nil {
		b.Fatal(err)
	}
	group := core.NewTaskGroup(context.Background(), "paths", nil)
	defer func() {
		if err := group.Shutdown(time.Second); err != nil {
			b.Error(err)
		}
	}()
	q := core.NewFixedJobs[nav.Path](group, func() uint64 { return 1 }, func(uuid.UUID) bool { return true })
	stalls := 0
	q.OnStall = func(string, uint64, time.Duration) { stalls++ }
	var tick uint64
	for b.Loop() {
		tick += 4
		start := time.Now()
		if err := q.Async("sealed", uuid.UUID{1}, tick, 3, func(context.Context) (nav.Path, error) {
			return g.Find(cell{X: 5, Z: 3}, cell{X: 200, Z: 3}), nil
		}); err != nil {
			b.Fatal(err)
		}
		time.Sleep(time.Until(start.Add(3 * time.Second / (60 * 50))))
		if err := q.Join(tick+3, func(_ uuid.UUID, p nav.Path, err error) {
			if err != nil || !p.Partial {
				b.Fatal(p, err)
			}
		}); err != nil {
			b.Fatal(err)
		}
	}
	b.ReportMetric(float64(stalls), "stalls")
}
