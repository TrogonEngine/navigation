# Trogon Navigation

Find paths across grid regions and steer crowds along them. Import `github.com/trogonengine/navigation` as `nav` and call [nav.Bake](grid.go) with occupied cells. See the [example](example_test.go) and [grid tests](grid_test.go).

| To | Call |
| --- | --- |
| Find a path, or the way to the closest cell in reach | `Grid.Find` |
| Open and close doors | `Grid.WithDoor` |
| Price ground per agent, or forbid it | `Grid.WithAreas`, `NewProfile`, `Grid.Query` |
| Add jumps, ladders and teleports, one-way or both ways | `Grid.WithLinks`, `Grid.WithLink`; `Path.Hops` says where to play the action |
| Join two rooms by a doorway or a link | `Stitch`, `Bridge` |
| Learn why a path falls short | `Path.Failure` |
| Spread a search over several ticks | `Grid.Search`, then `Search.Step(n)`; the path is the one `Query` gives |
| Keep the fewest waypoints, in continuous coordinates | `Grid.Smooth` |
| Walk many agents around each other | `NewCrowd`, `Crowd.Step` |

Grids are immutable; every `With` method returns a copy. A step costs the mean of its two cells, one on plain ground, and paths take the cheapest route from cell to cell. Searches expand at most 20,000 nodes unless `Query.Limit` says otherwise, so raise it for costly areas on large grids. Grids beyond 512×512 have no regions: an unreachable goal then costs a whole search.

The caller owns the [agents](crowd.go) and moves them by the `Velocity` that `Crowd.Step` picks. Positions and radii are in cells. Centres stay on open cells, so bake the clearance from walls into the grid; `Radius` only counts towards other agents. An agent that waits at a link reports `AtLink` until `Resume`, and one without progress reports `Stuck`. Walls stop a crowded agent, areas do not: others may push it into a forbidden one. Results are the same to the last bit whatever the order of the agents, and a copy of the agents is a checkpoint.

Go 1.27.1 · `GOWORK=off CGO_ENABLED=0 go test -short ./...`

[Trogon SDK](https://github.com/TrogonEngine/trogon) · No project-wide license selected.

## Releases

This module has its own [version](VERSION). A release tag must match that file. The [SDK](https://github.com/TrogonEngine/trogon) tests compatible updates before adopting them.

[Changelog](CHANGELOG.md) · [Release policy](https://github.com/TrogonEngine/trogon/blob/main/docs/versions.md)
