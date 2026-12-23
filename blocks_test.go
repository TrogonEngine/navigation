package nav

import (
	"math/rand/v2"
	"reflect"
	"slices"
	"sync"
	"testing"
)

// messyGrid scatters walls, areas and links over a grid, unlabelled.
func messyGrid(r *rand.Rand, w, h int) Grid {
	g := Grid{width: w, height: h, blocked: make([]bool, w*h)}
	spot := func(size int) (Cell, Cell) {
		a := Cell{r.IntN(w), r.IntN(h)}
		return a, Cell{min(w, a.X+1+r.IntN(size)), min(h, a.Z+1+r.IntN(size))}
	}
	for range r.IntN(1 + w*h/40) {
		a, b := spot(6)
		for z := a.Z; z < b.Z; z++ {
			for x := a.X; x < b.X; x++ {
				g.blocked[z*w+x] = true
			}
		}
	}
	for range r.IntN(6) { // walls across the map
		if x, z := r.IntN(w), r.IntN(h); r.IntN(2) == 0 {
			for z := range h {
				g.blocked[z*w+x] = true
			}
		} else {
			for x := range w {
				g.blocked[z*w+x] = true
			}
		}
	}
	if r.IntN(3) > 0 {
		g.areas = &areaMap{kinds: []string{"", "mud", "lava"}, cell: make([]uint8, w*h)}
		for range r.IntN(12) {
			a, b := spot(max(w, h) / 2)
			kind := uint8(r.IntN(3))
			for z := a.Z; z < b.Z; z++ {
				for x := a.X; x < b.X; x++ {
					g.areas.cell[z*w+x] = kind
				}
			}
		}
	}
	if r.IntN(3) > 0 {
		m := &linkMap{}
		for len(m.links) < 8 {
			l := Link{Kind: []string{"jump", "lift"}[r.IntN(2)], From: Cell{r.IntN(w), r.IntN(h)}, To: Cell{r.IntN(w), r.IntN(h)},
				Cost: 1 + float64(r.IntN(9)), TwoWay: r.IntN(2) == 0, Disabled: r.IntN(4) == 0}
			if l.check() == nil {
				m.links = append(m.links, l)
			}
		}
		linked, err := g.WithLinks(m.links)
		if err != nil {
			panic(err)
		}
		g.links = linked.links
	}
	g.regions, g.blocks = nil, nil
	return g
}

func randomDoor(r *rand.Rand, g *Grid) []Cell {
	c, size := Cell{r.IntN(g.width), r.IntN(g.height)}, 1+r.IntN(70)
	var cells []Cell
	for i := range size {
		d := Cell{c.X + i, c.Z}
		if size%2 == 0 {
			d = Cell{c.X, c.Z + i}
		}
		if g.inside(d) {
			cells = append(cells, d)
		}
	}
	return cells
}

// Joined blocks must give the very regions of a grid labelled as a whole,
// which TestLabelRegionsMatchesFlood checks in turn.
func TestBlocksMatchWhole(t *testing.T) {
	r := rand.New(rand.NewPCG(9, 10))
	for i := range 250 {
		blocks := messyGrid(r, 1+r.IntN(220), 1+r.IntN(220))
		blocks.labelBlocks()
		for tick := range uint64(4) {
			whole := blocks
			whole.labelRegions()
			want, got := whole.regions, blocks.regionMap()
			patch := make([]uint32, len(blocks.blocked))
			for k := range patch {
				patch[k] = blocks.patchAt(got, int32(k))
			}
			if !slices.Equal(patch, want.patch) || !slices.Equal(got.first, want.first) || !slices.Equal(got.root, want.root) ||
				!slices.Equal(got.from, want.from) || !slices.Equal(got.exits, want.exits) {
				t.Fatalf("grid %d (%d×%d) after %d doors: blocks differ from the whole", i, blocks.width, blocks.height, tick)
			}
			next, err := blocks.WithDoor(tick, randomDoor(r, &blocks), r.IntN(2) == 0)
			if err != nil {
				t.Fatal(err)
			}
			fresh := next
			fresh.labelBlocks()
			if !reflect.DeepEqual(next.blocks.all, fresh.blocks.all) {
				t.Fatalf("grid %d: a door leaves other blocks than a new bake", i)
			}
			before := blocks
			before.labelBlocks()
			if !reflect.DeepEqual(blocks.blocks.all, before.blocks.all) {
				t.Fatalf("grid %d: a door changed the grid it started from", i)
			}
			blocks = next
		}
	}
}

// floodReach marks the cells a profile can reach, cell by cell.
func floodReach(g *Grid, start Cell, p Profile, trespass bool) []bool {
	seen := make([]bool, len(g.blocked))
	closed := map[string]bool{}
	for _, a := range p.areas {
		closed[a.kind] = a.rate < 0 && !trespass
	}
	var pending []Cell
	enter := func(c Cell) {
		if !g.Open(c) || seen[g.index(c)] || len(closed) > 0 && closed[g.Area(c)] {
			return
		}
		seen[g.index(c)] = true
		pending = append(pending, c)
	}
	leaving := map[Cell][]Cell{}
	if g.links != nil {
		for _, l := range g.links.links {
			if l.Disabled || slices.Contains(p.without, l.Kind) {
				continue
			}
			leaving[l.From] = append(leaving[l.From], l.To)
			if l.TwoWay {
				leaving[l.To] = append(leaving[l.To], l.From)
			}
		}
	}
	for enter(start); len(pending) > 0; {
		c := pending[len(pending)-1]
		pending = pending[:len(pending)-1]
		for _, to := range [...]Cell{{c.X - 1, c.Z}, {c.X + 1, c.Z}, {c.X, c.Z - 1}, {c.X, c.Z + 1}} {
			enter(to)
		}
		if len(leaving) > 0 {
			for _, to := range leaving[c] {
				enter(to)
			}
		}
	}
	return seen
}

func TestLargeQueriesMatchFlood(t *testing.T) {
	r := rand.New(rand.NewPCG(11, 12))
	profiles := []Profile{{}}
	for _, areas := range [][]AreaCost{{{Kind: "mud", Cost: 3}}, {{Kind: "lava", Forbidden: true}}, {{Kind: "lava", Forbidden: true}, {Kind: "mud", Forbidden: true}}} {
		for _, without := range [][]string{nil, {"jump"}} {
			p, err := NewProfile(areas, without...)
			if err != nil {
				t.Fatal(err)
			}
			profiles = append(profiles, p)
		}
	}
	seen := map[Reason]int{}
	for i := range 16 {
		g := messyGrid(r, 513+r.IntN(150), 513+r.IntN(150))
		g.labelRegions()
		if g.blocks == nil {
			t.Fatal("the grid is not past the dense limit")
		}
		for tick := range uint64(3) {
			for range 2 {
				start := Cell{r.IntN(g.width), r.IntN(g.height)}
				p := profiles[r.IntN(len(profiles))]
				near, all := floodReach(&g, start, p, false), floodReach(&g, start, p, true)
				if !g.Open(start) || !near[g.index(start)] {
					continue
				}
				ground := g
				ground.links = nil
				for range 40 {
					goal := Cell{r.IntN(g.width), r.IntN(g.height)}
					if !g.Open(goal) {
						continue
					}
					k := g.index(goal)
					want := Unreachable
					if near[k] {
						want = Complete
					} else if all[k] || slices.Contains(p.areas, areaRate{g.Area(goal), -1}) {
						want = Forbidden // on the way, or at the goal itself
					}
					got := g.Query(Query{Start: start, Goal: goal, Profile: p, Limit: len(g.blocked)})
					seen[want]++
					if got.Failure.Reason != want || want != Complete && got.Expanded != 0 {
						t.Fatalf("grid %d, %v to %v: %+v, want %v", i, start, goal, got, want)
					}
					if want == Unreachable {
						first := slices.Index(floodReach(&ground, goal, Profile{}, false), true)
						if f := got.Failure; !f.HasRegion || f.Region != g.cell(int32(first)) || f.Cell != goal {
							t.Fatalf("grid %d: %+v, want region %v", i, f, g.cell(int32(first)))
						}
					}
				}
			}
			var err error
			if g, err = g.WithDoor(tick, randomDoor(r, &g), r.IntN(2) == 0); err != nil {
				t.Fatal(err)
			}
			if g.links != nil {
				if g, err = g.WithLink(tick, r.IntN(len(g.links.links)), r.IntN(2) == 0); err != nil {
					t.Fatal(err)
				}
			}
		}
	}
	if min(seen[Complete], seen[Forbidden], seen[Unreachable]) < 50 {
		t.Fatalf("too few of a kind: %v", seen)
	}
}

// Every other block stays shared, whatever the size of the map.
func TestDoorKeepsOtherBlocks(t *testing.T) {
	const side = 1024
	g := Grid{width: side, height: side, blocked: make([]bool, side*side)}
	g.labelRegions()
	next, err := g.WithDoor(1, []Cell{{500, 500}}, false)
	if err != nil {
		t.Fatal(err)
	}
	changed := 0
	for k, b := range g.blocks.all {
		if next.blocks.all[k] != b {
			changed++
		}
	}
	if changed != 3 { // its own, and the borders kept to the left and above
		t.Errorf("a door replaced %d blocks", changed)
	}
	if same, _ := next.WithDoor(2, []Cell{{500, 500}}, false); same.blocks != next.blocks {
		t.Error("a door that stays shut labelled its block again")
	}
}

func TestLargeQueriesAtOnce(t *testing.T) {
	const side = 600
	g := Grid{width: side, height: side, blocked: make([]bool, side*side)}
	for z := range side {
		g.blocked[z*side+300] = true
	}
	g.labelRegions()
	var wg sync.WaitGroup
	for range 8 {
		wg.Go(func() {
			if p := g.Query(Query{Goal: Cell{400, 5}}); p.Failure.Reason != Unreachable {
				t.Error(p)
			}
		})
	}
	wg.Wait()
}
