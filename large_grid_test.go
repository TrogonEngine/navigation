package nav

import (
	"math"
	"math/rand/v2"
	"reflect"
	"slices"
	"testing"
)

// floodPatches labels a grid cell by cell, as a reference for labelRegions.
func floodPatches(g *Grid) (patch []uint32, first []int32) {
	patch, first = make([]uint32, len(g.blocked)), []int32{-1}
	for i := range g.blocked {
		if g.blocked[i] || patch[i] != 0 {
			continue
		}
		id := uint32(len(first))
		first = append(first, int32(i))
		patch[i] = id
		for pending := []int{i}; len(pending) > 0; {
			k := pending[len(pending)-1]
			pending = pending[:len(pending)-1]
			c := g.cell(int32(k))
			for _, to := range [...]Cell{{c.X - 1, c.Z}, {c.X + 1, c.Z}, {c.X, c.Z - 1}, {c.X, c.Z + 1}} {
				if !g.Open(to) {
					continue
				}
				if j := g.index(to); patch[j] == 0 && g.kind(j) == g.kind(k) {
					patch[j] = id
					pending = append(pending, j)
				}
			}
		}
	}
	return patch, first
}

func TestLabelRegionsMatchesFlood(t *testing.T) {
	r := rand.New(rand.NewPCG(5, 6))
	for i := range 3000 {
		w, h := 1+r.IntN(24), 1+r.IntN(24)
		g := Grid{width: w, height: h, blocked: make([]bool, w*h)}
		density := r.IntN(11)
		for k := range g.blocked {
			g.blocked[k] = r.IntN(10) < density
		}
		if i%2 == 0 {
			g.areas = &areaMap{kinds: []string{"", "mud", "road"}, cell: make([]uint8, w*h)}
			for k := range g.areas.cell {
				if g.areas.cell[k] = uint8(r.IntN(3)); k > 0 && r.IntN(3) > 0 {
					g.areas.cell[k] = g.areas.cell[k-1]
				}
			}
		}
		g.labelRegions()
		patch, first := floodPatches(&g)
		if !slices.Equal(g.regions.patch, patch) || !slices.Equal(g.regions.first, first) {
			t.Fatalf("grid %d (%d×%d): patches %v from %v, want %v from %v", i, w, h, g.regions.patch, g.regions.first, patch, first)
		}
	}
}

// room copies a small grid into one too large for the dense table. Cells
// keep their row-major order, so every reachable goal has the same path.
func room(small *Grid, width, height int, at Cell) Grid {
	g := Grid{width: width, height: height, blocked: make([]bool, width*height)}
	for i := range g.blocked {
		g.blocked[i] = true
	}
	for i, solid := range small.blocked {
		c := small.cell(int32(i))
		g.blocked[g.index(Cell{c.X + at.X, c.Z + at.Z})] = solid
	}
	g.labelRegions()
	return g
}

func TestTiledSearchMatchesDense(t *testing.T) {
	r := rand.New(rand.NewPCG(7, 8))
	const side = 100
	found := 0
	for i := range 12 {
		small := Grid{width: side, height: side, blocked: make([]bool, side*side)}
		for k := range small.blocked {
			small.blocked[k] = r.IntN(4) == 0
		}
		small.labelRegions()
		// Uneven sides leave partial tiles at the far edges.
		width, height := 513+r.IntN(200), 513+r.IntN(200)
		at := Cell{r.IntN(width - side + 1), r.IntN(height - side + 1)}
		if i == 0 {
			at = Cell{width - side, height - side}
		}
		large := room(&small, width, height, at)
		if large.regions != nil {
			t.Fatal("the large grid is not past the dense limit")
		}
		for range 40 {
			a, b := Cell{r.IntN(side), r.IntN(side)}, Cell{r.IntN(side), r.IntN(side)}
			want := small.Query(Query{Start: a, Goal: b})
			if want.Partial {
				continue
			}
			found++
			for k := range want.Cells {
				want.Cells[k] = Cell{want.Cells[k].X + at.X, want.Cells[k].Z + at.Z}
			}
			got := large.Query(Query{Start: Cell{a.X + at.X, a.Z + at.Z}, Goal: Cell{b.X + at.X, b.Z + at.Z}})
			if !reflect.DeepEqual(got, want) {
				t.Fatalf("grid %d, %v to %v: %+v, want %+v", i, a, b, got, want)
			}
		}
	}
	if found < 100 {
		t.Fatalf("only %d paths compared", found)
	}
}

// Stamps wrap around after 2^32 searches. Visits left from the first ones
// must not look current then.
func TestSearchStampWraps(t *testing.T) {
	for _, side := range []int{32, 600} {
		g := Grid{width: side, height: side, blocked: make([]bool, side*side)}
		g.labelRegions()
		q := Query{Start: Cell{1, 1}, Goal: Cell{30, 30}}
		var s search
		run := func() Path {
			s.begin(g, q, false)
			for !s.over {
				s.run(math.MaxInt)
			}
			return s.path
		}
		want := run()
		s.stamp = math.MaxUint32
		if got := run(); !reflect.DeepEqual(got, want) {
			t.Errorf("side %d: %+v, want %+v", side, got, want)
		}
		if s.stamp != 1 {
			t.Errorf("side %d: stamp %d after wrapping", side, s.stamp)
		}
	}
}

func TestReleaseBoundsTiles(t *testing.T) {
	const side = 600
	g := Grid{width: side, height: side, blocked: make([]bool, side*side)}
	g.blocked[g.index(Cell{1, 0})], g.blocked[g.index(Cell{0, 1})] = true, true // seals the goal
	g.labelRegions()
	s := new(search)
	s.begin(g, Query{Start: Cell{300, 300}, Goal: Cell{0, 0}, Closest: true, Limit: side * side}, false)
	for !s.over {
		s.run(math.MaxInt)
	}
	if s.fail.Reason != Unreachable || s.used <= keptTiles {
		t.Fatalf("a search over %d tiles that ends %v does not test the bound", s.used, s.fail.Reason)
	}
	s.release()
	if len(s.tiles) != keptTiles {
		t.Errorf("released with %d tiles, want %d", len(s.tiles), keptTiles)
	}
}
