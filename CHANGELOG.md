# Changelog

## v0.1.2 - 2026-12-23

### Performance

- perf: rebake tiles from what reaches them ([#27](https://github.com/TrogonEngine/navigation/pull/27))
- perf: find crowd neighbours without sorting everyone in range ([#24](https://github.com/TrogonEngine/navigation/pull/24))
- perf: pool searches, relabel doors faster and reject unreachable goals on large grids ([#23](https://github.com/TrogonEngine/navigation/pull/23))

### Changed

- chore: ignore build output, caches and local settings ([#25](https://github.com/TrogonEngine/navigation/pull/25))

[Full comparison](https://github.com/TrogonEngine/navigation/compare/v0.1.1...v0.1.2)

## v0.1.1 - 2026-12-23

### Fixed

- fix(ci): reject version downgrades and start checks for generated PRs ([#21](https://github.com/TrogonEngine/navigation/pull/21))

### Changed

- Test reciprocal avoidance against brute force ([#20](https://github.com/TrogonEngine/navigation/pull/20))

[Full comparison](https://github.com/TrogonEngine/navigation/compare/v0.1.0...v0.1.1)

## v0.1.0 - 2026-12-21

### Changed

- Check navigation seams at extreme world coordinates ([#14](https://github.com/TrogonEngine/navigation/pull/14))

[Full comparison](https://github.com/TrogonEngine/navigation/compare/v0.1.0-alpha.4...v0.1.0)

## v0.1.0-alpha.4 - 2026-12-19

### Changed

- Route crowds through single-file and multi-level passages ([#15](https://github.com/TrogonEngine/navigation/pull/15))
- Connect Trogon Navigation to the GitHub Pages guides ([#16](https://github.com/TrogonEngine/navigation/pull/16))

[Full comparison](https://github.com/TrogonEngine/navigation/compare/v0.1.0-alpha.3...v0.1.0-alpha.4)

## v0.1.0-alpha.3 - 2026-12-16

### Added

- feat: make grids from sampled terrain ([#9](https://github.com/TrogonEngine/navigation/pull/9))

### Fixed

- fix: keep partial routes and world-coordinate seams valid ([#13](https://github.com/TrogonEngine/navigation/pull/13))
- fix(crowd): let a hundred agents share the roads of a town ([#12](https://github.com/TrogonEngine/navigation/pull/12))

[Full comparison](https://github.com/TrogonEngine/navigation/compare/v0.1.0-alpha.2...v0.1.0-alpha.3)

## v0.1.0-alpha.2 - 2026-12-16

### Added

- feat: add links, areas, stepped search, smoothing and crowds ([#6](https://github.com/TrogonEngine/navigation/pull/6))

[Full comparison](https://github.com/TrogonEngine/navigation/compare/v0.1.0-alpha.1...v0.1.0-alpha.2)

## v0.1.0-alpha.1 - 2026-12-13

- Find paths across grid regions.
