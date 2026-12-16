package nav_test

import (
	"fmt"
	"log"
	"uuid"

	nav "github.com/trogonengine/navigation"
)

// A guard wades through mud only if it must, and jumps off a ledge that
// cuts the room in two.
func Example() {
	grid, err := nav.Bake(12, 6, 0, []nav.Rect{{Min: nav.Cell{X: 6}, Max: nav.Cell{X: 6, Z: 5}}})
	if err != nil {
		log.Fatal(err)
	}
	grid, err = grid.WithAreas([]nav.Area{{Kind: "mud", Rect: nav.Rect{Min: nav.Cell{X: 2}, Max: nav.Cell{X: 3, Z: 4}}}})
	if err != nil {
		log.Fatal(err)
	}
	grid, err = grid.WithLinks([]nav.Link{{Kind: "jump", From: nav.Cell{X: 5, Z: 2}, To: nav.Cell{X: 7, Z: 2}, Cost: 2}})
	if err != nil {
		log.Fatal(err)
	}
	guard, err := nav.NewProfile([]nav.AreaCost{{Kind: "mud", Cost: 8}})
	if err != nil {
		log.Fatal(err)
	}
	start, goal := nav.Cell{X: 0, Z: 2}, nav.Cell{X: 11, Z: 2}
	path := grid.Query(nav.Query{Start: start, Goal: goal, Profile: guard})
	fmt.Println(path.Cost, path.Hops)
	fmt.Println(grid.Query(nav.Query{Start: goal, Goal: start, Profile: guard}).Failure.Reason)

	trail, err := grid.Smooth(path, guard, start.Center(), goal.Center())
	if err != nil {
		log.Fatal(err)
	}
	crowd, err := nav.NewCrowd(nav.CrowdConfig{})
	if err != nil {
		log.Fatal(err)
	}
	agents := []nav.Agent{{ID: uuid.UUID{1}, Position: start.Center(), Radius: .4, MaxSpeed: 3, Acceleration: 12}}
	agents[0].Follow(trail)
	for agents[0].State != nav.Arrived {
		const dt = 1. / 60
		if err := crowd.Step(grid, dt, agents); err != nil {
			log.Fatal(err)
		}
		agents[0].Advance(dt)
		if hop, ok := agents[0].Link(); ok {
			fmt.Println("play", hop.Kind)
			agents[0].Position = trail.Points[hop.Step+1]
			agents[0].Resume()
		}
	}
	fmt.Println(agents[0].Position.Cell())
	// Output:
	// 17 [{3 0 jump}]
	// unreachable
	// play jump
	// {11 2}
}
