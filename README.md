# Trogon Navigation

Find paths across grids and steer crowds along them. Areas can cost more, doors can close, and links cover jumps, ladders and teleports. The same input gives the same result to the last bit.

[Documentation](https://trogonengine.github.io/docs/navigation/) · [All modules](https://trogonengine.github.io/docs/#modules) · [Changelog](CHANGELOG.md)

## Install

```sh
go get github.com/trogonengine/navigation@latest
```

Needs Go 1.27 or later. The package name is `nav`.

## Find a path

```go
// A 12 by 6 room with a wall across it. Cell{X: 6, Z: 5} stays open.
grid, err := nav.Bake(12, 6, 0, []nav.Rect{{Min: nav.Cell{X: 6}, Max: nav.Cell{X: 6, Z: 4}}})
path := grid.Find(nav.Cell{X: 0, Z: 2}, nav.Cell{X: 11, Z: 2})
fmt.Println(path.Cells, path.Cost) // the corners to walk through, and what it costs
```

The [example](example_test.go) adds mud, a jump and an agent that walks the path.

## What to call

| To | Call |
| --- | --- |
| Find a path, or the way to the closest cell in reach | `Grid.Find` |
| Make the grid of terrain, with its cliffs and water | `BakeTerrain` |
| Open and close doors | `Grid.WithDoor` |
| Price ground per agent, or forbid it | `Grid.WithAreas`, `NewProfile`, `Grid.Query` |
| Add jumps, ladders and teleports, one-way or both ways | `Grid.WithLinks`, `Grid.WithLink`; `Path.Hops` says where to play the action |
| Join two rooms by a doorway or a link | `Stitch`, `Bridge` |
| Plan across overlapping surfaces | `NewLevelPlan`, `SetRoom`, `SetAccess`, `Find` |
| Learn why a path falls short | `Path.Failure` |
| Spread a search over several ticks | `Grid.Search`, then `Search.Step(n)`; the path is the one `Query` gives |
| Keep the fewest waypoints, in continuous coordinates | `Grid.Smooth` |
| Walk many agents around each other | `NewCrowd`, `Crowd.Step` |

## Grids and costs

Grids are immutable; every `With` method returns a copy. A step costs the mean of its two cells, one on plain ground, and paths take the cheapest route from cell to cell. Searches expand at most 20,000 nodes unless `Query.Limit` says otherwise, so raise it for costly areas on large grids. Grids beyond 512×512 have no regions: an unreachable goal then costs a whole search.

## Overlapping surfaces

A [LevelPlan](levels.go) keeps each grid on a named surface within a region. It never joins the two cells directly above one another unless you give it an explicit access. Use a plan per trip, from one goroutine.

~~~go
road := nav.LevelID{Region: "river", Level: "road"}
deck := nav.LevelID{Region: "river", Level: "deck"}
query := nav.LevelQuery{
    Start: nav.LevelPoint{Surface: road}, Goal: nav.LevelPoint{Surface: deck},
    HeightCM: 180, MaxStepCM: 35,
}
plan, err := nav.NewLevelPlan(query, []nav.Access{{
    From: nav.LevelPoint{Surface: road, Cell: nav.Cell{X: 3}},
    To: nav.LevelPoint{Surface: deck, Cell: nav.Cell{X: 3}},
    Kind: "stairs", TwoWay: true, Cost: 4, StepCM: 18, ClearanceCM: 210,
}})
if err != nil { return err }
if err := plan.SetRoom(road, roadRoom); err != nil { return err }
before := plan.Find() // stops before the stairs if the deck is absent
if err := plan.SetRoom(deck, deckRoom); err != nil { return err }
after := plan.Find() // reuses the walk on the road
~~~

Use world cells for access endpoints and local cells when baking each room. The game supplies grids for the agent's footprint, step and headroom, plus the largest step and minimum overhead clearance along each connection. Use the same cell scale across levels. A two-way access assumes the same limits and price in both directions. For different costs, define two one-way accesses.

Walk each leg on its own surface and take only its indicated exit. A final exit of −1 means stop. When the reason is `Unloaded`, request `Missing` and replan after loading. A partial route never charges for or traverses the missing connection. Call `SetRoom(id, nav.Room{})` to unload a surface. Replace a room after a door or terrain change, or call `SetAccess(index, false)` to close a connection. Call `Find` again before moving. Start a new plan if the agent moved or its profile changed.

The planner compares complete routes by cost, preferring earlier discoveries on ties. Without a complete route it can return the cheapest reachable frontier whose remaining levels are connected ignoring grid obstacles. Each call limits new grid expansions. Exhaustion yields no route. The plan caches walks between endpoints, which can take quadratic space in the number of endpoints in a room. Use a small set of relevant regions. [Tests](levels_test.go) exercise alternate exits, reloading and impassable stairs.

## Crowds

The caller owns the [agents](crowd.go) and moves them by the `Velocity` that `Crowd.Step` picks. Positions and radii are in cells. Centres stay on open cells, so bake the clearance from walls into the grid; `Radius` only counts towards other agents. An agent that waits at a link reports `AtLink` until `Resume`, and one without progress reports `Stuck`. Agents who share a goal fill the road up to it: `Arrived` means at the end, or up against others who arrived there before, so a goal with many agents has a queue, not `Stuck` ones. Agents at rest step aside for those who want through, and one carried away from its goal walks back, so `Arrived` can turn into `Moving` again. Walls stop a crowded agent, areas do not: others may push it into a forbidden one. Results are the same to the last bit whatever the order of the agents, and a copy of the agents is a checkpoint.

### Opposing pedestrians

For walking on plain ground, use `Grid.PedestrianTrail` with the agent’s radius. Plan every participant this way. Continue calling `Crowd.Step` and advancing the agents, including the people in line.

```go
path := grid.Find(person.Position.Cell(), destination.Cell())
if path.Partial {
    return fmt.Errorf("walk to %v failed (%v)", destination, path.Failure.Reason)
}
route, err := grid.PedestrianTrail(path, person.Position, destination, person.Radius)
if err != nil {
    return err
}
person.Follow(route)
```

The planner looks for straight, one-cell-wide passages with room for a turn at both ends. Each approach needs two open rows of three cells across the path. The waiting bay sits to one side of the opening to keep the exit clear. Other stretches use ordinary steering. This planner accepts radii above zero and up to 0.45 cells, leaving room to turn. Use `Smooth` for links and weighted ground. The grid still defines clearance from walls. For extra separation between neighbours set `CrowdConfig.Padding` in cells per agent.

The front of the longest-waiting line enters first, with ties broken by stable ID. Up to four people follow in a group. An opposing line ready at handover gets the next turn. A fixed occupant or a closed cell blocks admission. A person may spend considerable time waiting at a busy passage. `Agent.Waiting` counts seconds in the approach queue, and `Agent.Batch` records the position in the active group. Save both with the route and the other agent fields. Recheck connectivity if the grid changes, and let a queue resume when temporary obstacles move.

## Test

```sh
GOWORK=off CGO_ENABLED=0 go test -short ./...
```

## Releases and license

Trogon is before 1.0, so a release can change an API or a file format in place. Each module has its own [version](VERSION) and tag. The [SDK](https://github.com/TrogonEngine/trogon) tests updates before it adopts them. See the [release policy](https://github.com/TrogonEngine/trogon/blob/main/docs/versions.md).

No license has been chosen for this module yet.
