//god3:sim

package nav

import (
	"cmp"
	"fmt"
	"math"
	"slices"
)

// Link joins two cells that are not adjacent, such as the ends of a ladder
// or a jump down. Cost is in steps of plain ground. Nobody takes a link
// while it is Disabled or either end is blocked.
type Link struct {
	Kind     string
	From, To Cell
	Cost     float64
	TwoWay   bool
	Disabled bool
}

func (l Link) check() error {
	if l.From == l.To || adjacent(l.From, l.To) {
		return fmt.Errorf("%v and %v are the same or adjacent", l.From, l.To)
	}
	if !(l.Cost > 0 && l.Cost <= 1e6) {
		return fmt.Errorf("cost %v outside 0 to 1e6", l.Cost)
	}
	return nil
}

func (l Link) fixed() int64 { return max(1, int64(math.Round(l.Cost*stepUnit))) }

// edge is one direction of a link.
type edge struct {
	from, to, link int32
	cost           int64
}

type linkMap struct {
	links []Link
	edges []edge // by from, then link
}

// leaving returns the index of the first edge that leaves cell i or a
// later one.
func (m *linkMap) leaving(i int32) int {
	k, _ := slices.BinarySearchFunc(m.edges, i, func(e edge, i int32) int { return cmp.Compare(e.from, i) })
	return k
}

// WithLinks replaces the links of the grid. A link is later named by its
// index in links. Ends may be blocked for now, by a closed door say.
func (g Grid) WithLinks(links []Link) (Grid, error) {
	m := &linkMap{links: slices.Clone(links)}
	for i, l := range links {
		if !g.inside(l.From) || !g.inside(l.To) {
			return g, fmt.Errorf("link %d (%q): %v to %v leaves the grid", i, l.Kind, l.From, l.To)
		}
		if err := l.check(); err != nil {
			return g, fmt.Errorf("link %d (%q): %w", i, l.Kind, err)
		}
		a, b := int32(g.index(l.From)), int32(g.index(l.To))
		m.edges = append(m.edges, edge{a, b, int32(i), l.fixed()})
		if l.TwoWay {
			m.edges = append(m.edges, edge{b, a, int32(i), l.fixed()})
		}
	}
	slices.SortFunc(m.edges, func(a, b edge) int {
		return cmp.Or(cmp.Compare(a.from, b.from), cmp.Compare(a.link, b.link))
	})
	if g.links = m; len(links) == 0 {
		g.links = nil
	}
	g.labelRegions()
	return g, nil
}

// WithLink enables or disables one link. Like WithDoor it is copy-on-write
// and refuses a tick before the last change.
func (g Grid) WithLink(tick uint64, link int, enabled bool) (Grid, error) {
	if tick < g.tick {
		return g, fmt.Errorf("link tick %d before %d", tick, g.tick)
	}
	if g.links == nil || link < 0 || link >= len(g.links.links) {
		return g, fmt.Errorf("no link %d", link)
	}
	m := &linkMap{links: slices.Clone(g.links.links), edges: g.links.edges}
	m.links[link].Disabled = !enabled
	g.links, g.tick = m, tick
	return g, nil
}
