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
| Learn why a path falls short | `Path.Failure` |
| Spread a search over several ticks | `Grid.Search`, then `Search.Step(n)`; the path is the one `Query` gives |
| Keep the fewest waypoints, in continuous coordinates | `Grid.Smooth` |
| Walk many agents around each other | `NewCrowd`, `Crowd.Step` |

## Grids and costs

Grids are immutable; every `With` method returns a copy. A step costs the mean of its two cells, one on plain ground, and paths take the cheapest route from cell to cell. Searches expand at most 20,000 nodes unless `Query.Limit` says otherwise, so raise it for costly areas on large grids. Grids beyond 512×512 have no regions: an unreachable goal then costs a whole search.

## Crowds

The caller owns the [agents](crowd.go) and moves them by the `Velocity` that `Crowd.Step` picks. Positions and radii are in cells. Centres stay on open cells, so bake the clearance from walls into the grid; `Radius` only counts towards other agents. An agent that waits at a link reports `AtLink` until `Resume`, and one without progress reports `Stuck`. Agents who share a goal fill the road up to it: `Arrived` means at the end, or up against others who arrived there before, so a goal with many agents has a queue, not `Stuck` ones. Agents at rest step aside for those who want through, and one carried away from its goal walks back, so `Arrived` can turn into `Moving` again. Walls stop a crowded agent, areas do not: others may push it into a forbidden one. Results are the same to the last bit whatever the order of the agents, and a copy of the agents is a checkpoint.

## Test

```sh
GOWORK=off CGO_ENABLED=0 go test -short ./...
```

## Releases and license

Trogon is before 1.0, so a release can change an API or a file format in place. Each module has its own [version](VERSION) and tag. The [SDK](https://github.com/TrogonEngine/trogon) tests updates before it adopts them. See the [release policy](https://github.com/TrogonEngine/trogon/blob/main/docs/versions.md).

No license has been chosen for this module yet.
