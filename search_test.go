package nav_test

import (
	"fmt"
	"math"
	"math/rand/v2"
	"reflect"
	"slices"
	"strings"
	"testing"

	nav "github.com/trogonengine/navigation"
)

func must[T any](v T, err error) T {
	if err != nil {
		panic(err)
	}
	return v
}

// world is a random grid with everything needed to check it from outside.
type world struct {
	w, h     int
	grid     nav.Grid
	open     [][]bool
	rate     [][]float64 // infinite where forbidden
	links    []nav.Link
	profile  nav.Profile
	noLadder bool
}

func (w *world) pick(r *rand.Rand) cell { return cell{X: r.IntN(w.w), Z: r.IntN(w.h)} }

func randomWorld(r *rand.Rand) *world {
	w := &world{w: 2 + r.IntN(14), h: 2 + r.IntN(14)}
	solid := randomRects(r, w.w, w.h, r.IntN(1+w.w*w.h/8), 3)
	w.grid = must(nav.Bake(w.w, w.h, 0, solid))
	table := []nav.AreaCost{{Kind: "mud", Cost: 1 + float64(r.IntN(9))/2}, {Kind: "road", Cost: .25}, {Kind: "lava", Forbidden: true}}
	if r.IntN(3) == 0 {
		table = append(table, nav.AreaCost{Kind: "", Cost: 1.5})
	}
	w.noLadder = r.IntN(3) == 0
	if w.noLadder {
		w.profile = must(nav.NewProfile(table, "ladder"))
	} else {
		w.profile = must(nav.NewProfile(table))
	}
	var areas []nav.Area
	for _, rect := range randomRects(r, w.w, w.h, r.IntN(6), 6) {
		areas = append(areas, nav.Area{Kind: []string{"mud", "road", "lava", "", "grass"}[r.IntN(5)], Rect: rect})
	}
	w.grid = must(w.grid.WithAreas(areas))
	for range r.IntN(8) * r.IntN(4) {
		l := nav.Link{
			Kind: []string{"jump", "ladder"}[r.IntN(2)], From: w.pick(r), To: w.pick(r), Cost: float64(1+r.IntN(64)) / 8,
			TwoWay: r.IntN(2) == 0, Disabled: r.IntN(4) == 0,
		}
		if max(l.From.X-l.To.X, l.To.X-l.From.X)+max(l.From.Z-l.To.Z, l.To.Z-l.From.Z) > 1 {
			w.links = append(w.links, l)
		}
	}
	w.grid = must(w.grid.WithLinks(w.links))
	var doors []cell
	for range r.IntN(5) {
		doors = append(doors, w.pick(r))
	}
	opened := r.IntN(2) == 0
	w.grid = must(w.grid.WithDoor(1, doors, opened))
	if len(w.links) > 0 && r.IntN(2) == 0 {
		i := r.IntN(len(w.links))
		w.links[i].Disabled = !w.links[i].Disabled
		w.grid = must(w.grid.WithLink(2, i, !w.links[i].Disabled))
	}
	for z := range w.h {
		w.open = append(w.open, make([]bool, w.w))
		w.rate = append(w.rate, make([]float64, w.w))
		for x := range w.w {
			c := cell{X: x, Z: z}
			in := func(r nav.Rect) bool {
				return x >= r.Min.X && x <= r.Max.X && z >= r.Min.Z && z <= r.Max.Z
			}
			w.open[z][x] = !slices.ContainsFunc(solid, in)
			if slices.Contains(doors, c) {
				w.open[z][x] = opened
			}
			kind := ""
			for _, a := range areas {
				if in(a.Rect) {
					kind = a.Kind
				}
			}
			if w.grid.Area(c) != kind || w.grid.Open(c) != w.open[z][x] {
				panic(fmt.Sprint("wrong cell ", c))
			}
			w.rate[z][x] = 1
			for _, t := range table {
				if t.Kind == kind {
					w.rate[z][x] = t.Cost
					if t.Forbidden {
						w.rate[z][x] = math.Inf(1)
					}
				}
			}
		}
	}
	return w
}

// step returns the cost of going from one cell to the next, and by what.
func (w *world) step(a, b cell, hop *nav.Hop) float64 {
	enter := func(c cell) float64 {
		if c.X < 0 || c.X >= w.w || c.Z < 0 || c.Z >= w.h || !w.open[c.Z][c.X] {
			return math.Inf(1)
		}
		return w.rate[c.Z][c.X]
	}
	cost := enter(a) + enter(b)
	if hop == nil {
		return cost / 2
	}
	l := w.links[hop.Link]
	if l.Disabled || w.noLadder && l.Kind == "ladder" || l.Kind != hop.Kind || math.IsInf(cost, 1) ||
		(l.From != a || l.To != b) && (!l.TwoWay || l.To != a || l.From != b) {
		return math.Inf(1)
	}
	return l.Cost
}

// distances is Bellman-Ford without any of the package's machinery.
func (w *world) distances(start cell) map[cell]float64 {
	dist := map[cell]float64{start: 0}
	if math.IsInf(w.step(start, start, nil), 1) {
		return nil
	}
	for changed := true; changed; {
		changed = false
		offer := func(a, b cell, cost float64) {
			from, ok := dist[a]
			if old, seen := dist[b]; ok && !math.IsInf(cost, 1) && (!seen || from+cost < old) {
				dist[b], changed = from+cost, true
			}
		}
		for z := range w.h {
			for x := range w.w {
				a := cell{X: x, Z: z}
				for _, b := range []cell{{X: x + 1, Z: z}, {X: x - 1, Z: z}, {X: x, Z: z + 1}, {X: x, Z: z - 1}} {
					offer(a, b, w.step(a, b, nil))
				}
			}
		}
		for i, l := range w.links {
			hop := nav.Hop{Link: i, Kind: l.Kind}
			offer(l.From, l.To, w.step(l.From, l.To, &hop))
			offer(l.To, l.From, w.step(l.To, l.From, &hop))
		}
	}
	return dist
}

// measure integrates the cost of a straight walk by sampling it.
func (w *world) measure(a, b nav.Point) float64 {
	const n = 4000
	sum := 0.
	for i := range n {
		t := (float64(i) + .5) / n
		c := nav.Point{X: a.X + t*(b.X-a.X), Z: a.Z + t*(b.Z-a.Z)}.Cell()
		sum += w.step(c, c, nil)
	}
	return sum / n * gap(a, b)
}

func checkFind(t *testing.T, seed uint64) {
	r := rand.New(rand.NewPCG(seed, 7))
	w := randomWorld(r)
	for range 4 {
		q := nav.Query{Start: w.pick(r), Goal: w.pick(r), Profile: w.profile, Closest: r.IntN(2) == 0}
		p := w.grid.Query(q)
		dist := w.distances(q.Start)
		want, ok := dist[q.Goal]
		fail := func(format string, args ...any) {
			t.Helper()
			t.Fatalf("seed %d, %v to %v: %s\n%+v", seed, q.Start, q.Goal, fmt.Sprintf(format, args...), p)
		}
		if p.Partial == ok || (p.Failure.Reason == nav.Complete) != ok {
			fail("reachable %t", ok)
		}
		if !ok {
			wantReason := nav.Unreachable
			open := func(c cell) bool { return w.open[c.Z][c.X] }
			switch {
			case !open(q.Start):
				wantReason = nav.StartBlocked
			case dist == nil:
				wantReason = nav.Forbidden
			case !open(q.Goal):
				wantReason = nav.GoalBlocked
			case math.IsInf(w.rate[q.Goal.Z][q.Goal.X], 1):
				wantReason = nav.Forbidden
			default:
				free := *w
				free.rate = make([][]float64, w.h)
				for z := range free.rate {
					free.rate[z] = slices.Repeat([]float64{1}, w.w)
				}
				if _, ok := free.distances(q.Start)[q.Goal]; ok {
					wantReason = nav.Forbidden
				}
			}
			if p.Failure.Reason != wantReason {
				fail("want reason %v", wantReason)
			}
			if f := p.Failure; f.Reason == nav.Forbidden && (f.Area != "lava" || w.grid.Area(f.Cell) != "lava") {
				fail("wrong area")
			}
			if len(p.Cells) == 0 {
				if q.Closest && dist != nil {
					fail("no closest cell")
				}
				continue
			}
			if !q.Closest {
				fail("unwanted cells")
			}
			far := func(a, b cell) int { return int(math.Abs(float64(a.X-b.X)) + math.Abs(float64(a.Z-b.Z))) }
			end := p.Cells[len(p.Cells)-1]
			for c := range dist {
				if far(c, q.Goal) < far(end, q.Goal) {
					fail("%v is closer", c)
				}
			}
			want = dist[end]
		}
		if math.Abs(p.Cost-want) > 1e-9 {
			fail("cost %v, want %v", p.Cost, want)
		}
		// The waypoints are walkable and never cost more than the route.
		total, hops := 0., p.Hops
		for i := 1; i < len(p.Cells); i++ {
			a, b := p.Cells[i-1], p.Cells[i]
			if len(hops) > 0 && hops[0].Step == i-1 {
				total += w.step(a, b, &hops[0])
				hops = hops[1:]
				continue
			}
			if !w.grid.Clear(a, b) {
				fail("walked through a wall from %v to %v", a, b)
			}
			total += w.measure(a.Center(), b.Center())
		}
		if len(hops) > 0 || total > p.Cost*1.001+1e-6 {
			fail("smoothed cost %v, hops left %v", total, hops)
		}
		s := w.grid.Search(q)
		for {
			got, done := s.Step(1 + r.IntN(5))
			if done {
				if !reflect.DeepEqual(got, p) {
					fail("in steps: %+v", got)
				}
				break
			}
			if got.Failure.Reason != nav.Pending || !got.Partial || got.Expanded > p.Expanded {
				fail("pending: %+v", got)
			}
		}
		checkSmooth(t, seed, w, q, p, r)
	}
}

func checkSmooth(t *testing.T, seed uint64, w *world, q nav.Query, p nav.Path, r *rand.Rand) {
	t.Helper()
	near := func(c cell) nav.Point {
		return nav.Point{X: float64(c.X) + r.Float64()*.98 - .49, Z: float64(c.Z) + r.Float64()*.98 - .49}
	}
	from, to := near(p.Cells[0]), near(p.Cells[len(p.Cells)-1])
	trail, err := w.grid.Smooth(p, q.Profile, from, to)
	if err != nil {
		t.Fatalf("seed %d: %v", seed, err)
	}
	pts := trail.Points
	if pts[0] != from || pts[len(pts)-1] != to || len(trail.Hops) != len(p.Hops) || len(pts) > len(p.Cells)+2 {
		t.Fatalf("seed %d: %v to %v became %+v", seed, from, to, trail)
	}
	direct := w.measure(from, p.Cells[0].Center()) + w.measure(p.Cells[len(p.Cells)-1].Center(), to)
	total, hop := 0., 0
	for i := 1; i < len(pts); i++ {
		if hop < len(trail.Hops) && trail.Hops[hop].Step == i-1 {
			h := trail.Hops[hop]
			total += w.step(pts[i-1].Cell(), pts[i].Cell(), &h)
			hop++
			continue
		}
		if c := w.measure(pts[i-1], pts[i]); math.IsInf(c, 1) {
			t.Fatalf("seed %d: leg %v to %v crosses blocked cells", seed, pts[i-1], pts[i])
		} else {
			total += c
		}
	}
	if hop != len(trail.Hops) || total > p.Cost+direct+.02*(1+p.Cost) {
		t.Fatalf("seed %d: costs %v after %v+%v: %+v", seed, total, p.Cost, direct, trail)
	}
}

func TestRandomWorlds(t *testing.T) {
	for seed := range uint64(1000) {
		checkFind(t, seed)
	}
}

func FuzzFind(f *testing.F) {
	f.Add(uint64(1))
	f.Fuzz(checkFind)
}

// On even ground every waypoint is needed, and brute force over the cells
// of the path finds no shorter string.
func TestSmoothFewest(t *testing.T) {
	r := rand.New(rand.NewPCG(3, 3))
	saved := 0
	for range 1000 {
		g := must(nav.Bake(30, 30, 0, randomRects(r, 30, 30, 40, 4)))
		a, b := cell{X: r.IntN(30), Z: r.IntN(30)}, cell{X: r.IntN(30), Z: r.IntN(30)}
		p := g.Find(a, b)
		if len(p.Cells) == 0 {
			continue
		}
		trail := must(g.Smooth(p, nav.Profile{}, p.Cells[0].Center(), p.Cells[len(p.Cells)-1].Center()))
		for i := 1; i < len(trail.Points); i++ {
			if !g.ClearLine(trail.Points[i-1], trail.Points[i]) {
				t.Fatal("blocked leg", trail)
			}
			if i > 1 && g.ClearLine(trail.Points[i-2], trail.Points[i]) {
				t.Fatal("waypoint to spare", trail)
			}
		}
		if len(trail.Points) > len(p.Cells) {
			t.Fatal(len(trail.Points), "waypoints from", len(p.Cells))
		}
		saved += len(p.Cells) - len(trail.Points)
	}
	if saved == 0 {
		t.Fatal("never pulled anything taut")
	}
}

func TestClearLineMatchesClear(t *testing.T) {
	r := rand.New(rand.NewPCG(7, 5))
	for range 300 {
		g := must(nav.Bake(40, 40, 0, randomRects(r, 40, 40, 30, 3)))
		for range 100 {
			a, b := cell{X: r.IntN(42) - 1, Z: r.IntN(42) - 1}, cell{X: r.IntN(42) - 1, Z: r.IntN(42) - 1}
			if g.Clear(a, b) != g.ClearLine(a.Center(), b.Center()) {
				t.Fatal(a, b, g.Clear(a, b))
			}
		}
	}
	g := must(nav.Bake(3, 3, 0, nil))
	if g.ClearLine(nav.Point{X: math.NaN()}, nav.Point{}) || g.ClearLine(nav.Point{}, nav.Point{X: math.Inf(1)}) {
		t.Fatal("accepted a broken point")
	}
}

// A wall with a door splits the room; a ledge drops from one side to the
// other and a ladder leads back.
func ledge(t *testing.T) (nav.Grid, []nav.Link) {
	t.Helper()
	links := []nav.Link{
		{Kind: "jump", From: cell{X: 3, Z: 1}, To: cell{X: 5, Z: 1}, Cost: 2},
		{Kind: "ladder", From: cell{X: 5, Z: 5}, To: cell{X: 3, Z: 5}, Cost: 6, TwoWay: true, Disabled: true},
	}
	g := must(nav.Bake(9, 7, 0, []nav.Rect{{Min: cell{X: 4}, Max: cell{X: 4, Z: 6}}}))
	return must(g.WithLinks(links)), links
}

func TestSmoothRechecksLinks(t *testing.T) {
	g, links := ledge(t)
	a, b := links[0].From.Center(), links[0].To.Center()
	p := g.Find(a.Cell(), b.Cell())
	check := func(grid nav.Grid, profile nav.Profile, allowed bool) {
		t.Helper()
		_, err := grid.Smooth(p, profile, a, b)
		if (err == nil) != allowed {
			t.Errorf("allowed = %t, Smooth error = %v", allowed, err)
		}
	}
	check(g, nav.Profile{}, true)
	check(g, must(nav.NewProfile(nil, "jump")), false)
	check(must(g.WithLink(1, 0, false)), nav.Profile{}, false)
	check(must(g.WithLinks(nil)), nav.Profile{}, false)
	links[0].From, links[0].To = links[0].To, links[0].From
	check(must(g.WithLinks(links)), nav.Profile{}, false)
	links[0].TwoWay = true
	check(must(g.WithLinks(links)), nav.Profile{}, true)
}

func TestLinks(t *testing.T) {
	g, _ := ledge(t)
	left, right := cell{X: 0, Z: 1}, cell{X: 8, Z: 1}
	p := g.Find(left, right)
	if p.Partial || p.Cost != 3+2+3 || !slices.Equal(p.Cells, []cell{left, {X: 3, Z: 1}, {X: 5, Z: 1}, right}) ||
		!slices.Equal(p.Hops, []nav.Hop{{Step: 1, Link: 0, Kind: "jump"}}) {
		t.Fatalf("jump down: %+v", p)
	}
	if a, _ := g.Region(left); a != (cell{}) {
		t.Fatal(a)
	}
	// Up again: the jump is one-way and the ladder is off.
	q := nav.Query{Start: right, Goal: left}
	p = g.Query(q)
	if f := p.Failure; !p.Partial || p.Cells != nil || p.Expanded != 0 || f.Reason != nav.Unreachable || f.Cell != left || !f.HasRegion || f.Region != (cell{}) {
		t.Fatalf("no way up: %+v", p)
	}
	if p := g.Find(right, left); !p.Partial || p.Cells[len(p.Cells)-1] != (cell{X: 5, Z: 1}) {
		t.Fatalf("closest: %+v", p)
	}
	up := must(g.WithLink(5, 1, true))
	if p = up.Query(q); p.Partial || p.Cost != 7+6+7 || len(p.Hops) != 1 || p.Hops[0].Link != 1 {
		t.Fatalf("ladder: %+v", p)
	}
	q.Profile = must(nav.NewProfile(nil, "ladder"))
	if p = up.Query(q); p.Failure.Reason != nav.Unreachable {
		t.Fatalf("climbed without hands: %+v", p)
	}
	q.Profile = nav.Profile{}
	// Opening a door beside the ladder is cheaper than climbing it.
	door := must(up.WithDoor(6, []cell{{X: 4, Z: 3}}, true))
	if p = door.Query(q); p.Partial || p.Cost != 12 || len(p.Hops) != 0 {
		t.Fatalf("door: %+v", p)
	}
	// A door across the foot of the ladder stops it too.
	shut := must(up.WithDoor(6, []cell{{X: 5, Z: 5}}, false))
	if p = shut.Query(q); p.Failure.Reason != nav.Unreachable {
		t.Fatalf("ladder behind a door: %+v", p)
	}
	if p = must(shut.WithDoor(7, []cell{{X: 5, Z: 5}}, true)).Query(q); p.Partial || len(p.Hops) != 1 {
		t.Fatalf("door reopened: %+v", p)
	}
	if p = g.Query(q); !p.Partial {
		t.Fatal("a copy changed its source")
	}
	if p = must(up.WithLinks(nil)).Query(nav.Query{Start: left, Goal: right}); !p.Partial {
		t.Fatal("links remain")
	}
}

// With more shortcuts than the estimate can follow, paths stay optimal.
func TestManyTeleports(t *testing.T) {
	r := rand.New(rand.NewPCG(9, 9))
	for range 60 {
		w := &world{w: 24, h: 24}
		for range 1 + r.IntN(40) {
			a, b := w.pick(r), w.pick(r)
			if max(a.X-b.X, b.X-a.X)+max(a.Z-b.Z, b.Z-a.Z) > 4 {
				w.links = append(w.links, nav.Link{Kind: "portal", From: a, To: b, Cost: .5 * float64(1+r.IntN(4)), TwoWay: r.IntN(2) == 0})
			}
		}
		for range w.h {
			w.open = append(w.open, slices.Repeat([]bool{true}, w.w))
			w.rate = append(w.rate, slices.Repeat([]float64{1}, w.w))
		}
		g := must(must(nav.Bake(w.w, w.h, 0, nil)).WithLinks(w.links))
		a, b := w.pick(r), w.pick(r)
		if p, want := g.Find(a, b), w.distances(a)[b]; p.Cost != want {
			t.Fatalf("%v to %v costs %v, want %v", a, b, p.Cost, want)
		}
	}
}

func TestAreas(t *testing.T) {
	g := must(nav.Bake(9, 5, 0, nil))
	g = must(g.WithAreas([]nav.Area{
		{Kind: "mud", Rect: nav.Rect{Min: cell{X: 3}, Max: cell{X: 5, Z: 3}}},
		{Kind: "lava", Rect: nav.Rect{Min: cell{X: 3, Z: 4}, Max: cell{X: 5, Z: 4}}},
	}))
	a, b := cell{X: 0, Z: 1}, cell{X: 8, Z: 1}
	walk := func(p nav.Profile) nav.Path { return g.Query(nav.Query{Start: a, Goal: b, Profile: p}) }
	if p := g.Find(a, b); p.Cost != 8 || len(p.Cells) != 2 {
		t.Fatalf("areas are free by default: %+v", p)
	}
	// Three cells of mud at 3 cost 9, the five others 1 each.
	boots := must(nav.NewProfile([]nav.AreaCost{{Kind: "mud", Cost: 3}, {Kind: "lava", Forbidden: true}}))
	if p := walk(boots); p.Cost != 5+9 || len(p.Cells) != 2 {
		t.Fatalf("wading: %+v", p)
	}
	// Going around by the lava takes 6 steps more and no wading.
	imp := must(nav.NewProfile([]nav.AreaCost{{Kind: "mud", Cost: 9}}))
	if p := walk(imp); p.Cost != 14 || len(p.Cells) < 4 {
		t.Fatalf("around: %+v", p)
	}
	neither := must(nav.NewProfile([]nav.AreaCost{{Kind: "mud", Forbidden: true}, {Kind: "lava", Forbidden: true}}))
	if p := walk(neither); p.Failure != (nav.Failure{Reason: nav.Forbidden, Cell: cell{X: 3}, Area: "mud"}) {
		t.Fatalf("mud in the way: %+v", p)
	}
	for _, q := range []nav.Query{{Start: cell{X: 4, Z: 4}, Goal: a}, {Start: a, Goal: cell{X: 4, Z: 4}}} {
		q.Profile = boots
		if p := g.Query(q); p.Failure != (nav.Failure{Reason: nav.Forbidden, Cell: cell{X: 4, Z: 4}, Area: "lava"}) {
			t.Fatalf("in lava: %+v", p)
		}
	}
	// The area borders do not split a region.
	if r, ok := g.Region(b); !ok || r != (cell{}) {
		t.Fatal(r, ok)
	}
	if p := must(g.WithAreas(nil)).Query(nav.Query{Start: a, Goal: b, Profile: neither}); p.Partial {
		t.Fatal("areas remain")
	}
}

func TestFailures(t *testing.T) {
	g := must(nav.Bake(9, 3, 0, []nav.Rect{{Min: cell{X: 4}, Max: cell{X: 4, Z: 2}}}))
	a, wall, b := cell{X: 1, Z: 1}, cell{X: 4, Z: 1}, cell{X: 7, Z: 1}
	for _, c := range []struct {
		from, to cell
		limit    int
		want     nav.Failure
	}{
		{wall, a, 0, nav.Failure{Reason: nav.StartBlocked, Cell: wall}},
		{cell{X: -1}, a, 0, nav.Failure{Reason: nav.StartBlocked, Cell: cell{X: -1}}},
		{a, wall, 0, nav.Failure{Reason: nav.GoalBlocked, Cell: wall}},
		{a, cell{Z: 3}, 0, nav.Failure{Reason: nav.GoalBlocked, Cell: cell{Z: 3}}},
		{a, b, 0, nav.Failure{Reason: nav.Unreachable, Cell: b, Region: cell{X: 5}, HasRegion: true}},
		{a, cell{X: 3, Z: 2}, 2, nav.Failure{Reason: nav.Exhausted, Cell: cell{X: 2, Z: 1}}},
		{a, cell{X: 3, Z: 2}, 0, nav.Failure{}},
	} {
		p := g.Query(nav.Query{Start: c.from, Goal: c.to, Limit: c.limit})
		if p.Failure != c.want || p.Partial != (c.want.Reason != nav.Complete) || p.Partial && p.Cells != nil {
			t.Errorf("%v to %v: %+v, want %+v", c.from, c.to, p, c.want)
		}
		if q := g.Query(nav.Query{Start: c.from, Goal: c.to, Limit: c.limit, Closest: true}); q.Failure != c.want {
			t.Errorf("closest %v to %v: %+v, want %+v", c.from, c.to, q, c.want)
		}
	}
	for r := nav.Complete; r <= nav.Unloaded; r++ {
		if strings.Contains(r.String(), "invalid") {
			t.Error(r)
		}
	}
	if nav.Reason(99).String() != "invalid reason" {
		t.Error("named a reason that does not exist")
	}
}

// Past the dense limit regions join up block by block, with the same answers.
func TestSparseLinks(t *testing.T) {
	g := must(nav.Bake(600, 500, 0, []nav.Rect{{Min: cell{X: 10}, Max: cell{X: 10, Z: 499}}, {Min: cell{Z: 9}, Max: cell{X: 9, Z: 9}}}))
	g = must(g.WithAreas([]nav.Area{{Kind: "mud", Rect: nav.Rect{Min: cell{X: 12}, Max: cell{X: 12, Z: 499}}}}))
	g = must(g.WithLinks([]nav.Link{{Kind: "jump", From: cell{X: 9, Z: 3}, To: cell{X: 11, Z: 3}, Cost: 1}}))
	mud := must(nav.NewProfile([]nav.AreaCost{{Kind: "mud", Cost: 2}}))
	q := nav.Query{Start: cell{X: 1, Z: 3}, Goal: cell{X: 20, Z: 3}, Profile: mud}
	if p := g.Query(q); p.Partial || p.Cost != 8+1+9+1 || len(p.Hops) != 1 {
		t.Fatalf("%+v", p)
	}
	q.Profile = must(nav.NewProfile(nil, "jump"))
	if p := g.Query(q); p.Failure != (nav.Failure{Reason: nav.Unreachable, Cell: q.Goal, Region: cell{X: 11}, HasRegion: true}) || p.Expanded != 0 {
		t.Fatalf("%+v", p)
	}
	if r, ok := g.Region(q.Start); !ok || r != (cell{}) {
		t.Fatal(r, ok)
	}
}

func TestInvalidInput(t *testing.T) {
	g := must(nav.Bake(9, 9, 0, nil))
	errs := map[string]error{}
	_, errs[`area 1 ("mud")`] = g.WithAreas([]nav.Area{{}, {Kind: "mud", Rect: nav.Rect{Max: cell{X: 9}}}})
	many := make([]nav.Area, 257)
	for i := range many {
		many[i].Kind = fmt.Sprint(i)
	}
	_, errs[`area 255 ("255")`] = g.WithAreas(many)
	_, errs[`area "mud": priced twice`] = nav.NewProfile([]nav.AreaCost{{Kind: "mud", Cost: 1}, {Kind: "mud", Cost: 2}})
	for _, c := range []float64{0, -1, 1e-9, 1025, math.NaN(), math.Inf(1)} {
		_, errs[fmt.Sprintf(`area "mud": cost %v`, c)] = nav.NewProfile([]nav.AreaCost{{Kind: "mud", Cost: c}})
		_, errs[fmt.Sprintf(`link 0 ("up"): cost %v`, c*1e6)] = g.WithLinks([]nav.Link{{Kind: "up", To: cell{X: 4}, Cost: c * 1e6}})
	}
	delete(errs, fmt.Sprintf(`link 0 ("up"): cost %v`, 1e-9*1e6)) // cheap but valid
	_, errs[`link 1 ("jump")`] = g.WithLinks([]nav.Link{{To: cell{X: 4}, Cost: 1}, {Kind: "jump", To: cell{X: 9}, Cost: 1}})
	_, errs[`link 0 ("step")`] = g.WithLinks([]nav.Link{{Kind: "step", To: cell{X: 1}, Cost: 1}})
	_, errs["no link 0"] = g.WithLink(0, 0, true)
	linked := must(g.WithLinks([]nav.Link{{To: cell{X: 4}, Cost: 1}}))
	_, errs["no link 1"] = linked.WithLink(0, 1, true)
	_, errs["link tick 3 before 4"] = must(linked.WithLink(4, 0, true)).WithLink(3, 0, true)
	p := g.Find(cell{}, cell{X: 5})
	_, errs["empty path"] = g.Smooth(nav.Path{}, nav.Profile{}, nav.Point{}, nav.Point{})
	_, errs["outside the first cell"] = g.Smooth(p, nav.Profile{}, nav.Point{X: 2}, nav.Point{X: 5})
	_, errs["outside the last cell"] = g.Smooth(p, nav.Profile{}, nav.Point{}, nav.Point{X: math.NaN()})
	_, errs["no longer clear"] = must(g.WithDoor(0, []cell{{X: 3}}, false)).Smooth(p, nav.Profile{}, nav.Point{}, nav.Point{X: 5})
	one := nav.Path{Cells: []cell{{X: 3}}}
	_, errs["is blocked"] = must(g.WithDoor(0, []cell{{X: 3}}, false)).Smooth(one, nav.Profile{}, nav.Point{X: 3}, nav.Point{X: 3})
	p.Hops = []nav.Hop{{Step: 1}}
	_, errs["hop 0 at waypoint 1"] = g.Smooth(p, nav.Profile{}, nav.Point{}, nav.Point{X: 5})
	for want, err := range errs {
		if err == nil || !strings.Contains(err.Error(), want) {
			t.Errorf("got %v, want %q", err, want)
		}
	}
}

// Two floors that overlap in the plane, joined by a lift.
func TestBridge(t *testing.T) {
	below := nav.Room{Grid: must(nav.Bake(10, 10, 0, nil))}
	above := nav.Room{Origin: cell{X: 2, Z: 2}, Grid: must(nav.Bake(6, 6, 0, []nav.Rect{{Min: cell{X: 2}, Max: cell{X: 2, Z: 4}}}))}
	lift := nav.Link{Kind: "lift", From: cell{X: 8, Z: 8}, To: cell{X: 3, Z: 3}, Cost: 4, TwoWay: true}
	up := must(nav.Bridge(below, above, lift))
	start, goal := cell{X: 0, Z: 8}, cell{X: 6, Z: 3}
	p := up.Find(start, goal)
	if p.Partial || p.Cost != 8+4+11 || len(p.Hops) != 1 || p.Hops[0] != (nav.Hop{Step: 1, Link: -1, Kind: "lift"}) ||
		p.Cells[1] != lift.From || p.Cells[2] != lift.To || p.Cells[len(p.Cells)-1] != goal {
		t.Fatalf("up: %+v", p)
	}
	s := up.Search(nav.Query{Start: start, Goal: goal, Closest: true})
	calls := 1
	for {
		got, done := s.Step(3)
		if done {
			if !reflect.DeepEqual(got, p) {
				t.Fatalf("in steps: %+v", got)
			}
			break
		}
		calls++
	}
	if calls < p.Expanded/3 {
		t.Fatal("ran past its budget", calls, p.Expanded)
	}
	trail := must(up.Smooth(p, nav.Profile{}, nav.Point{X: .2, Z: 8.1}, goal.Center()))
	if h := trail.Hops; len(h) != 1 || trail.Points[h[0].Step] != lift.From.Center() || trail.Points[h[0].Step+1] != lift.To.Center() ||
		trail.Points[0] != (nav.Point{X: .2, Z: 8.1}) || trail.Points[len(trail.Points)-1] != goal.Center() {
		t.Fatalf("smooth: %+v", trail)
	}
	down := must(up.Reverse())
	if back := down.Find(goal, start); back.Partial || back.Cost != p.Cost {
		t.Fatalf("down: %+v", back)
	}
	fails := func(name string, s nav.Seam, q nav.Query, want nav.Failure, cells int) {
		t.Helper()
		if p := s.Query(q); p.Failure != want || !p.Partial || len(p.Cells) != cells {
			t.Errorf("%s: %+v, want %+v", name, p, want)
		}
	}
	q := nav.Query{Start: start, Goal: goal, Closest: true}
	off := lift
	off.Disabled = true
	fails("switched off", must(nav.Bridge(below, above, off)), q, nav.Failure{Reason: nav.Unreachable, Cell: lift.From}, 2)
	fails("unloaded", must(nav.Bridge(below, nav.Room{Origin: above.Origin}, lift)), q, nav.Failure{Reason: nav.Unloaded, Cell: lift.From}, 2)
	q.Closest = false
	fails("unloaded without a closest cell", must(nav.Bridge(below, nav.Room{}, lift)), q, nav.Failure{Reason: nav.Unloaded, Cell: lift.From}, 0)
	q.Profile = must(nav.NewProfile(nil, "lift"))
	fails("afraid of lifts", up, q, nav.Failure{Reason: nav.Unreachable, Cell: lift.From}, 0)
	q.Profile = nav.Profile{}
	q.Limit = must(nav.Bridge(below, above, lift)).Find(start, lift.To).Expanded - 1
	fails("out of budget", up, q, nav.Failure{Reason: nav.Exhausted, Cell: lift.From}, 0)
	q.Limit++
	fails("out of budget beyond", up, q, nav.Failure{Reason: nav.Exhausted, Cell: lift.To}, 0)
	shut := below
	shut.Grid = must(shut.Grid.WithDoor(1, []cell{lift.From}, false))
	q.Limit = 0
	fails("exit shut", must(nav.Bridge(shut, above, lift)), q, nav.Failure{Reason: nav.Unreachable, Cell: lift.From}, 0)
	lava := above
	lava.Grid = must(lava.Grid.WithAreas([]nav.Area{{Kind: "lava"}, {Kind: "lava", Rect: nav.Rect{Min: cell{X: 1, Z: 1}, Max: cell{X: 1, Z: 1}}}}))
	q.Profile = must(nav.NewProfile([]nav.AreaCost{{Kind: "lava", Forbidden: true}}))
	fails("lands in lava", must(nav.Bridge(below, lava, lift)), q, nav.Failure{Reason: nav.Forbidden, Cell: lift.To, Area: "lava"}, 0)
	q = nav.Query{Start: start, Goal: cell{X: 4, Z: 3}}
	fails("goal blocked", up, q, nav.Failure{Reason: nav.GoalBlocked, Cell: q.Goal}, 0)

	// A goal outside the second room leaves the path at the lift's entrance.
	// Charging for the lift would also leave a hop without a landing cell.
	if p := up.Find(start, cell{X: 12}); !p.Partial || p.Failure.Reason != nav.GoalBlocked ||
		len(p.Cells) != 2 || p.Cells[1] != lift.From || len(p.Hops) != 0 || p.Cost != 8 {
		t.Errorf("goal outside the room: %+v", p)
	}

	lift.TwoWay = false
	if _, err := must(nav.Bridge(below, above, lift)).Reverse(); err == nil || !strings.Contains(err.Error(), "lift") {
		t.Error("reversed a one-way link", err)
	}
	if _, err := must(nav.Bridge(below, nav.Room{}, nav.Link{From: cell{}, To: cell{X: 9}, Cost: 1, TwoWay: true})).Reverse(); err == nil {
		t.Error("left an unloaded room")
	}
	lift.Cost = math.NaN()
	if _, err := nav.Bridge(below, above, lift); err == nil || !strings.Contains(err.Error(), "lift") {
		t.Error("accepted", err)
	}
}

// Links inside both rooms keep their place in the joined path.
func TestSeamLinks(t *testing.T) {
	g, _ := ledge(t)
	left, right := nav.Room{Grid: g}, nav.Room{Grid: g, Origin: cell{X: 9}}
	s := must(nav.Stitch(left, right, cell{X: 8, Z: 3}, cell{X: 9, Z: 3}))
	p := s.Find(cell{}, cell{X: 17, Z: 6})
	if p.Partial || len(p.Hops) != 2 {
		t.Fatalf("%+v", p)
	}
	trail := must(s.Smooth(p, nav.Profile{}, cell{}.Center(), cell{X: 17, Z: 6}.Center()))
	for i, room := range []int{0, 9} {
		for _, at := range []cell{p.Cells[p.Hops[i].Step], trail.Points[trail.Hops[i].Step].Cell()} {
			if at != (cell{X: room + 3, Z: 1}) {
				t.Errorf("hop %d leaves from %v", i, at)
			}
		}
	}
	// The goal must lie in the second room, even when the first holds it.
	p = s.Find(cell{}, cell{X: 3, Z: 4})
	if p.Failure != (nav.Failure{Reason: nav.GoalBlocked, Cell: cell{X: 3, Z: 4}}) || p.Cells[len(p.Cells)-1] != (cell{X: 8, Z: 3}) {
		t.Fatalf("%+v", p)
	}
	// A path that never leaves the first room smooths there.
	p = must(nav.Stitch(left, nav.Room{Origin: right.Origin}, cell{X: 8, Z: 3}, cell{X: 9, Z: 3})).Find(cell{}, cell{X: 17, Z: 6})
	if trail, err := s.Smooth(p, nav.Profile{}, cell{}.Center(), cell{X: 8, Z: 3}.Center()); err != nil || len(trail.Hops) != 1 {
		t.Fatal(trail, err)
	}
	if _, err := s.Smooth(p, nav.Profile{}, cell{}.Center(), cell{}.Center()); err == nil {
		t.Fatal("ended in the wrong cell")
	}
}

func BenchmarkSmooth(b *testing.B) {
	g := mazeGrid(128)
	start, goal := cell{X: 1, Z: 64}, cell{X: 126, Z: 64}
	p := g.Find(start, goal)
	b.ReportAllocs()
	for b.Loop() {
		must(g.Smooth(p, nav.Profile{}, start.Center(), goal.Center()))
	}
}

// The field of BenchmarkFindField256 with mud, a forbidden strip and links.
func BenchmarkQueryAreasLinks256(b *testing.B) {
	const n = 256
	g := must(nav.Bake(n, n, 0, nil))
	g = must(g.WithAreas([]nav.Area{
		{Kind: "mud", Rect: nav.Rect{Min: cell{X: 40, Z: 30}, Max: cell{X: 120, Z: n - 1}}},
		{Kind: "lava", Rect: nav.Rect{Min: cell{X: 150}, Max: cell{X: 152, Z: 200}}},
	}))
	g = must(g.WithLinks([]nav.Link{{Kind: "jump", From: cell{X: 149, Z: 100}, To: cell{X: 153, Z: 100}, Cost: 3}}))
	q := nav.Query{Start: cell{X: 1, Z: 128}, Goal: cell{X: n - 2, Z: 128}, Limit: n * n}
	q.Profile = must(nav.NewProfile([]nav.AreaCost{{Kind: "mud", Cost: 3}, {Kind: "lava", Forbidden: true}}))
	b.ReportAllocs()
	for b.Loop() {
		if p := g.Query(q); p.Partial || len(p.Hops) != 1 {
			b.Fatal(p)
		}
	}
}

// A short leg at the end of a very costly path must not drown in rounding.
func TestSmoothAfterLongPath(t *testing.T) {
	const n = 512
	rng := rand.New(rand.NewPCG(7, 5))
	var solid []nav.Rect
	for range 5500 {
		c := nav.Cell{X: rng.IntN(n), Z: 2 + rng.IntN(38)}
		solid = append(solid, nav.Rect{Min: c, Max: c})
	}
	g := must(nav.Bake(n, 40, 0, solid))
	g = must(g.WithAreas([]nav.Area{{Kind: "tar", Rect: nav.Rect{Max: nav.Cell{X: n - 1}}}}))
	p := must(nav.NewProfile([]nav.AreaCost{{Kind: "tar", Cost: 1023.7}}))
	var pacing []nav.Cell
	for range 400 {
		pacing = append(pacing, nav.Cell{X: n - 1}, nav.Cell{})
	}
	found := 0
	for x := 0; x < n; x += 13 {
		path := g.Query(nav.Query{Goal: nav.Cell{X: x, Z: 39}, Profile: p})
		if path.Partial {
			continue
		}
		found++
		path.Cells = slices.Concat(pacing, path.Cells)
		must(g.Smooth(path, p, path.Cells[0].Center(), path.Cells[len(path.Cells)-1].Center()))
	}
	if found < 20 {
		t.Fatalf("only %d paths to smooth", found)
	}
}
