# Trogon Navigation

Grid baking, regional navigation and pathfinding for Trogon.

Import `github.com/trogonengine/navigation` as `nav`. Start with [Bake](grid.go) to construct a grid from occupied cells. See [examples in the tests](grid_test.go).

## Development

Use Go 1.27.1. To test the pinned dependencies in a standalone checkout, run

```sh
GOWORK=off CGO_ENABLED=0 go test -short ./...
```

Extracted from [Trogon](https://github.com/TrogonEngine/trogon/commit/397f5c803608bfee4ca7b4846186c48aba93b707). See the [SDK](https://github.com/TrogonEngine/trogon) for the module map and integration checks. No project-wide licence has been selected.
