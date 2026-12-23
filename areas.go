//god3:sim

package nav

import (
	"cmp"
	"fmt"
	"math"
	"slices"
)

// Costs are fixed point, so equal costs compare equal on every machine. A
// step costs the rates of both its cells: half of each lies on the way.
const (
	unit     = 1024
	stepUnit = 2 * unit
	maxRate  = 1024 * unit
)

// Area marks open ground as one named kind, such as "mud".
type Area struct {
	Kind string
	Rect Rect
}

type areaMap struct {
	kinds []string // kinds[0] is unmarked ground
	cell  []uint8
}

func (g *Grid) kind(i int) uint8 {
	if g.areas == nil {
		return 0
	}
	return g.areas.cell[i]
}

// WithAreas replaces the areas of the grid. Where they overlap the last
// one wins, and the kind "" restores unmarked ground.
func (g Grid) WithAreas(areas []Area) (Grid, error) {
	m := &areaMap{kinds: []string{""}, cell: make([]uint8, len(g.blocked))}
	for i, a := range areas {
		if !g.inside(a.Rect.Min) || !g.inside(a.Rect.Max) || a.Rect.Max.X < a.Rect.Min.X || a.Rect.Max.Z < a.Rect.Min.Z {
			return g, fmt.Errorf("area %d (%q): invalid rectangle %v", i, a.Kind, a.Rect)
		}
		k := slices.Index(m.kinds, a.Kind)
		if k < 0 {
			if k = len(m.kinds); k > math.MaxUint8 {
				return g, fmt.Errorf("area %d (%q): more than %d kinds", i, a.Kind, math.MaxUint8)
			}
			m.kinds = append(m.kinds, a.Kind)
		}
		for z := a.Rect.Min.Z; z <= a.Rect.Max.Z; z++ {
			for x := a.Rect.Min.X; x <= a.Rect.Max.X; x++ {
				m.cell[z*g.width+x] = uint8(k)
			}
		}
	}
	if g.areas = m; len(m.kinds) == 1 {
		g.areas = nil
	}
	g.labelRegions()
	return g, nil
}

// Area returns the kind of the area at c, or "" for unmarked ground.
func (g Grid) Area(c Cell) string {
	if g.areas == nil || !g.inside(c) {
		return ""
	}
	return g.areas.kinds[g.areas.cell[g.index(c)]]
}

// AreaCost is what one profile pays in areas of one kind: a multiplier on
// distance between 1/1024 and 1024, kept to 1/1024. A Forbidden area is as
// good as blocked and its Cost is ignored. The kind "" is unmarked ground.
type AreaCost struct {
	Kind      string
	Cost      float64
	Forbidden bool
}

// Profile says what kind of agent asks for a path. The zero Profile pays 1
// everywhere and takes every link. One profile serves any number of grids.
type Profile struct {
	areas   []areaRate // by kind
	without []string   // sorted
}

type areaRate struct {
	kind string
	rate int32 // -1 when forbidden
}

// NewProfile prices areas by kind and names the kinds of link that the
// agent cannot take. Kinds without an entry cost 1.
func NewProfile(areas []AreaCost, without ...string) (Profile, error) {
	p := Profile{without: slices.Sorted(slices.Values(without))}
	for _, a := range areas {
		r := areaRate{a.Kind, -1}
		if !a.Forbidden {
			c := math.Round(a.Cost * unit)
			if !(c >= 1 && c <= maxRate) {
				return Profile{}, fmt.Errorf("area %q: cost %v outside 1/1024 to 1024", a.Kind, a.Cost)
			}
			r.rate = int32(c)
		}
		i, dup := slices.BinarySearchFunc(p.areas, r, func(a, b areaRate) int { return cmp.Compare(a.kind, b.kind) })
		if dup {
			return Profile{}, fmt.Errorf("area %q: priced twice", a.Kind)
		}
		p.areas = slices.Insert(p.areas, i, r)
	}
	return p, nil
}

func (p Profile) takes(link string) bool {
	_, no := slices.BinarySearch(p.without, link)
	return !no
}

// rates resolves a profile against the kinds of one grid. While even, all
// ground costs 1 and no lookup is needed.
type rates struct {
	of     [math.MaxUint8 + 1]int32
	lowest int32
	even   bool
	closed bool // some kind is forbidden
}

func (r *rates) resolve(g *Grid, p Profile) {
	var kinds []string
	if g.areas != nil {
		kinds = g.areas.kinds
	}
	r.resolveKinds(kinds, p)
}

// resolveKinds prices the kinds of a grid or a mesh, kinds[0] being
// unmarked ground. Nil kinds hold only unmarked ground.
func (r *rates) resolveKinds(kinds []string, p Profile) {
	r.lowest, r.even, r.closed = unit, true, false
	r.of[0] = unit
	for k := range max(1, len(kinds)) {
		name := ""
		if k > 0 {
			name = kinds[k]
		}
		rate := int32(unit)
		if i, ok := slices.BinarySearchFunc(p.areas, name, func(a areaRate, kind string) int { return cmp.Compare(a.kind, kind) }); ok {
			rate = p.areas[i].rate
		}
		r.of[k] = rate
		r.even = r.even && rate == unit
		r.closed = r.closed || rate < 0
		if rate > 0 && (k == 0 || rate < r.lowest) {
			r.lowest = rate
		}
	}
}

// at returns the rate of an open cell, or -1 where the profile may not go.
func (r *rates) at(g *Grid, i int) int32 {
	if r.even {
		return unit
	}
	return r.of[g.kind(i)]
}
