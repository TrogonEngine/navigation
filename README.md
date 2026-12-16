# Trogon Navigation

Find paths across grids and steer crowds along them. Areas can cost more, doors can close, and links cover jumps, ladders and teleports. The same input gives the same result to the last bit.

[Documentation](https://trogonengine.github.io/docs/navigation/) · [All modules](https://trogonengine.github.io/docs/#modules) · [Changelog](CHANGELOG.md)

## Install

```sh
go get github.com/trogonengine/navigation@latest
```

Needs Go 1.27 or later. The package name is `nav`.

## Find a path

This room has a wall down column 2. Its only opening is at row 2. Closing that cell changes the route for the next search and leaves the original grid available to searches already in progress.

```go
package main

import (
	"fmt"

	"github.com/trogonengine/navigation"
)

func main() {
	wall := nav.Rect{Min: nav.Cell{X: 2}, Max: nav.Cell{X: 2, Z: 1}}
	room, err := nav.Bake(5, 3, 0, []nav.Rect{wall})
	if err != nil {
		panic(err)
	}
	closed, err := room.WithDoor(10, []nav.Cell{{X: 2, Z: 2}}, false)
	if err != nil {
		panic(err)
	}
	start, goal := nav.Cell{}, nav.Cell{X: 4}
	fmt.Println(room.Find(start, goal).Partial)   // false
	fmt.Println(closed.Find(start, goal).Partial) // true
}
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
| Learn why a path falls short | `Path.Failure` |
| Spread a search over several ticks | `Grid.Search`, then `Search.Step(n)`; the path is the one `Query` gives |
| Keep the fewest waypoints, in continuous coordinates | `Grid.Smooth` |
| Walk many agents around each other | `NewCrowd`, `Crowd.Step` |

## Grids and costs

Each grid covers one elevation on the XZ plane. [`Bake`](grid.go) takes width, height, clearance and solid rectangles. Coordinates start at zero and include both corners of a rectangle. Clearance expands obstacles along both axes, clipped to the grid.

Every `With` method returns a new grid. `WithDoor` updates only the listed cells. Use a tick at least as large as the last door or link update. To recheck a segment after a door changes, call `Grid.Clear` on the new grid. It checks both neighbours at an exact corner.

A step costs the mean of its two cells, one on plain ground. `Path.Cost` measures the original route before smoothing. `Grid.Find` charges every area like plain ground. Use `Grid.Query` for agent-specific costs.

## When a route falls short

- Check `Path.Partial` and `Path.Failure` before following a route. A blocked start or an endpoint outside a single grid gives no waypoints. For an unreachable goal, `Grid.Find` can return a usable prefix. To request that behaviour with `Grid.Query`, set `Closest`.
- Searches expand at most 20,000 nodes by default. Raise `Query.Limit` for costly areas on large grids. Above 262,144 cells, grids skip region baking, so proving a goal unreachable can use the full budget.
- [`Stitch`](stitch.go) joins adjacent door cells in world coordinates. `Bridge` joins nonadjacent cells by a link. Both rooms share one search budget. Keep the start in the first room and the goal in the second. If the second room has a zero `Grid` or the goal lies outside it, `Seam.Find` stops at the exit if it can reach it.

## Crowds

The caller owns the [agents](crowd.go) and moves them by the `Velocity` that `Crowd.Step` picks. Positions and radii are in cells. Centres stay on open cells, so bake the clearance from walls into the grid; `Radius` only counts towards other agents. An agent that waits at a link reports `AtLink` until `Resume`, and one without progress reports `Stuck`. Agents who share a goal fill the road up to it: `Arrived` means at the end, or up against others who arrived there before, so a goal with many agents has a queue, not `Stuck` ones. Agents at rest step aside for those who want through, and one carried away from its goal walks back, so `Arrived` can turn into `Moving` again. Walls stop a crowded agent, areas do not: others may push it into a forbidden one. Results are the same to the last bit whatever the order of the agents, and a copy of the agents is a checkpoint.

## Test

```sh
GOWORK=off CGO_ENABLED=0 go test -short ./...
```

## Releases and license

Trogon is before 1.0, so a release can change an API or a file format in place. Each module has its own [version](VERSION) and tag. The [SDK](https://github.com/TrogonEngine/trogon) tests updates before it adopts them. See the [release policy](https://github.com/TrogonEngine/trogon/blob/main/docs/versions.md).

No license has been chosen for this module yet.
