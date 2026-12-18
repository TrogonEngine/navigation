package nav

import (
	"math"
	"slices"
	"testing"
)

func TestLevelBridge(t *testing.T) {
	road, deck := LevelID{"river", "road"}, LevelID{"river", "deck"}
	point := func(level LevelID, x int) LevelPoint { return LevelPoint{level, Cell{x, 7}} }
	q := LevelQuery{Start: point(road, 0), Goal: point(deck, 0), HeightCM: 180, MaxStepCM: 35}
	links := []Access{
		// Both shortcuts would be cheaper. Neither is safe.
		{From: q.Start, To: q.Goal, Kind: "step", Cost: 1, StepCM: 36, ClearanceCM: 200},
		{From: q.Start, To: q.Goal, Kind: "stairs", Cost: 1, StepCM: 15, ClearanceCM: 179},
		{From: point(road, 3), To: point(deck, 3), Kind: "stairs", Cost: 4, StepCM: 35, ClearanceCM: 180},
		{From: point(road, -2), To: point(deck, -2), Kind: "lift", Cost: 8, ClearanceCM: 200, Disabled: true},
	}
	g, err := Bake(7, 1, 0, nil)
	if err != nil {
		t.Fatal(err)
	}
	room := Room{Origin: Cell{-3, 7}, Grid: g}
	newPlan := func(q LevelQuery) *LevelPlan {
		t.Helper()
		p, err := NewLevelPlan(q, links)
		if err != nil {
			t.Fatal(err)
		}
		for _, id := range []LevelID{road, deck} {
			if err := p.SetRoom(id, room); err != nil {
				t.Fatal(err)
			}
		}
		return p
	}
	p := newPlan(q)
	route := func(exit int, cost float64) LevelRoute {
		t.Helper()
		r := p.Find()
		if r.Reason != Complete || r.Cost != cost || len(r.Legs) != 2 || r.Legs[0].Exit != exit || r.Legs[1].Exit != -1 {
			t.Fatalf("wrong crossing %+v", r)
		}
		for i, leg := range r.Legs {
			from, to := q.Start, links[exit].From
			if i == 1 {
				from, to = links[exit].To, q.Goal
			}
			cells := leg.Path.Cells
			if leg.Surface != from.Surface || len(cells) == 0 || cells[0] != from.Cell || cells[len(cells)-1] != to.Cell || leg.Path.Partial {
				t.Fatalf("unsafe leg %+v", leg)
			}
		}
		t.Logf("exit %d, cost %g, new searches %d, reused %d", exit, cost, r.Searches, r.Reused)
		return r
	}
	first := route(2, 10)
	first.Legs[0].Path.Cells[0] = Cell{99, 99}
	if r := route(2, 10); r.Searches != 0 || r.Reused != 2 {
		t.Fatal(r)
	}
	if err := p.SetRoom(deck, Room{}); err != nil {
		t.Fatal(err)
	}
	r := p.Find()
	if r.Reason != Unloaded || r.Missing != deck || r.Cost != 3 || r.Searches != 0 || r.Reused != 1 || len(r.Legs) != 1 ||
		r.Legs[0].Exit != -1 || r.Legs[0].Surface != road || !slices.Equal(r.Legs[0].Path.Cells, []Cell{q.Start.Cell, links[2].From.Cell}) {
		t.Fatalf("unsafe unloaded route %+v", r)
	}
	if err := p.SetRoom(deck, room); err != nil {
		t.Fatal(err)
	}
	if r := route(2, 10); r.Searches != 1 || r.Reused != 1 {
		t.Fatal(r)
	}
	if err := p.SetAccess(3, true); err != nil {
		t.Fatal(err)
	}
	route(2, 10)
	if err := p.SetAccess(2, false); err != nil {
		t.Fatal(err)
	}
	if r := route(3, 12); r.Searches != 1 || r.Reused != 1 {
		t.Fatal(r)
	}
	blocked, err := g.WithDoor(1, []Cell{{2, 0}}, false)
	if err != nil {
		t.Fatal(err)
	}
	if err := p.SetRoom(deck, Room{room.Origin, blocked}); err != nil {
		t.Fatal(err)
	}
	if r := p.Find(); r.Reason != Unreachable || len(r.Legs) != 0 || r.Reused != 1 || r.Searches != 1 {
		t.Fatal(r)
	}
	if err := p.SetAccess(2, true); err != nil {
		t.Fatal(err)
	}
	route(2, 10)
	q.Start, q.Goal = q.Goal, q.Start
	if r := newPlan(q).Find(); r.Reason != Unreachable {
		t.Fatal("reversed one way", r)
	}
	links[2].TwoWay = true
	if r := newPlan(q).Find(); r.Reason != Complete || r.Cost != 10 {
		t.Fatal("reverse stairs", r)
	}
	q.Profile, err = NewProfile(nil, "stairs")
	if err != nil {
		t.Fatal(err)
	}
	if r := newPlan(q).Find(); r.Reason != Unreachable {
		t.Fatal("profile ignored", r)
	}
}

func TestLevelFrontier(t *testing.T) {
	point := func(region string) LevelPoint { return LevelPoint{LevelID{region, "ground"}, Cell{}} }
	a, b, c, d := point("a"), point("b"), point("c"), point("dead end")
	q := LevelQuery{Start: a, Goal: c, HeightCM: 170}
	connect := func(a, b LevelPoint, cost float64) Access {
		return Access{From: a, To: b, Cost: cost, Kind: "lift", ClearanceCM: 200, TwoWay: true}
	}
	links := []Access{connect(a, d, 1), connect(a, b, 2), connect(b, c, 3), connect(a, c, 9)}
	links[0].TwoWay = false
	p, err := NewLevelPlan(q, links)
	if err != nil {
		t.Fatal(err)
	}
	links[1].Disabled = true
	if r := p.Find(); r.Reason != Unloaded || r.Missing != a.Surface || len(r.Legs) != 0 {
		t.Fatal(r)
	}
	g, err := Bake(1, 1, 0, nil)
	if err != nil {
		t.Fatal(err)
	}
	set := func(pt LevelPoint) {
		if err := p.SetRoom(pt.Surface, Room{Grid: g}); err != nil {
			t.Fatal(err)
		}
	}
	set(a)
	if r := p.Find(); r.Reason != Unloaded || r.Missing != b.Surface || len(r.Legs) != 1 {
		t.Fatal(r)
	}
	set(c)
	if r := p.Find(); r.Reason != Complete || r.Cost != 9 {
		t.Fatal(r)
	}
	set(b)
	if r := p.Find(); r.Reason != Complete || r.Cost != 5 || len(r.Legs) != 3 {
		t.Fatal(r)
	}
	if err := p.SetAccess(0, true); err != nil {
		t.Fatal(err)
	}
	if err := p.SetAccess(4, true); err == nil {
		t.Fatal("bad access")
	}
	if err := p.SetRoom(LevelID{}, Room{}); err == nil {
		t.Fatal("empty ID")
	}
	links[0].Cost = math.NaN()
	if _, err := NewLevelPlan(q, links); err == nil {
		t.Fatal("invalid cost")
	}
}

func TestLevelStep(t *testing.T) {
	id := LevelID{"shore", "bank"}
	q := LevelQuery{Start: LevelPoint{id, Cell{}}, Goal: LevelPoint{id, Cell{2, 0}}, HeightCM: 175, MaxStepCM: 35}
	p, err := NewLevelPlan(q, nil)
	if err != nil {
		t.Fatal(err)
	}
	for _, step := range []int32{36, 35} {
		g, err := BakeTerrain(Terrain{Width: 3, Height: 1, Elevation: []int32{0, step, 0}, MaxStep: q.MaxStepCM})
		if err != nil {
			t.Fatal(err)
		}
		if err := p.SetRoom(id, Room{Grid: g}); err != nil {
			t.Fatal(err)
		}
		if r := p.Find(); (r.Reason == Complete) != (step == 35) {
			t.Fatal(step, r)
		}
	}
}

func TestLevelLimits(t *testing.T) {
	a, b := LevelID{"west", "upper"}, LevelID{"east", "upper"}
	q := LevelQuery{Start: LevelPoint{a, Cell{}}, Goal: LevelPoint{b, Cell{4, 0}}, HeightCM: 170, Limit: 1}
	link := Access{From: LevelPoint{a, Cell{4, 0}}, To: LevelPoint{b, Cell{}}, Kind: "door", Cost: 1, ClearanceCM: 180}
	g, err := Bake(5, 2, 0, []Rect{{Min: Cell{2, 0}, Max: Cell{2, 0}}})
	if err != nil {
		t.Fatal(err)
	}
	g, err = g.WithAreas([]Area{{Kind: "staff", Rect: Rect{Min: Cell{}, Max: Cell{}}}})
	if err != nil {
		t.Fatal(err)
	}
	open, err := Bake(5, 1, 0, nil)
	if err != nil {
		t.Fatal(err)
	}
	run := func(from, to Grid) LevelRoute {
		t.Helper()
		p, err := NewLevelPlan(q, []Access{link})
		if err != nil {
			t.Fatal(err)
		}
		if err := p.SetRoom(a, Room{Grid: from}); err != nil {
			t.Fatal(err)
		}
		if err := p.SetRoom(b, Room{Grid: to}); err != nil {
			t.Fatal(err)
		}
		return p.Find()
	}
	if r := run(g, open); r.Reason != Exhausted || r.Expanded > 1 || len(r.Legs) != 0 {
		t.Fatal("limit", r)
	}
	q.Limit = 0
	q.Profile, err = NewProfile([]AreaCost{{Kind: "staff", Forbidden: true}})
	if err != nil {
		t.Fatal(err)
	}
	if r := run(open, g); r.Reason != Unreachable || len(r.Legs) != 0 {
		t.Fatal("forbidden landing", r)
	}
}
