# Repository Guidance

Read [README.md](README.md) for setup and usage and [docs/design.md](docs/design.md) for accepted design decisions, their rationale, and issue follow-up.

## Coding Conventions

- Keep ROS messages, parameters, timers, and publishing in the nodes. Keep playground state and ray tracing in their C++20 models, with snapshots as the data boundary.
- Follow nearby C++ naming and formatting. Use `snake_case` and trailing underscores for new private node fields, group related methods with blank lines, and keep node data and ROS handles near the end of the class.
- Prefer explicit types when the numeric width, units, or ownership matter. Keep snapshot types as aggregates with public fields. Extract helpers for distinct operations or shared rules, such as snapshot index conversions.
- Register ROS subscriptions and timers with `std::bind` to named callbacks. Keep timer callbacks callable without arguments and validate startup parameters when reading them.

## Workflow Preferences

- Work in reviewable steps that follow the requested scope. Treat a request for advice, naming, or a plan as a discussion unless implementation is requested.
- For a move-only reorganization, preserve behavior and keep the diff focused on moving and grouping code. Follow the requested verification scope for each task.
- When asked to stage or commit, include the relevant changes, preserve unrelated work, and use a descriptive commit message with the relevant issue reference when available.

## Code Review Rules

- Keep playground moves, scrolling, and removal synchronized with the playground state mutex. A cell has at most one occupant. Removing a robot after a scroll collision must preserve the barrier in its cell.
- Record trail departures on both movement and scrolling. Expire each robot's visit independently using elapsed time on the steady clock.
- Keep the grid and robot position together in one immutable scan input. Release the cache mutex before tracing rays or publishing so grid updates can continue during a scan.
- Check that snapshot coordinates use the logical row order of the scrolling grid. Use the snapshot width as the row stride and check ray bounds before indexing the occupancy vector.
- Preserve LiDAR behavior across worker counts. Keep ranges in ray-angle order, treat occupied cells and the first out-of-bounds cell reached within range as hits, and let rays pass through trails.
