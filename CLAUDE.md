# Boids Rust

The Boids flocking algorithm, drawn in a window with [macroquad](https://macroquad.rs/).
Repository files such as the CI workflows come from [template-rust](https://github.com/javidahmed64592/template-rust). This project has its own copies, so copy changes across by hand.

## Layout

- `src/lib.rs` - `Vec2`, `Boid`, and the three rules: separation, alignment and cohesion
- `src/grid.rs` - `SpatialGrid`, which finds the boids that might be neighbors without checking the whole flock
- `src/sim.rs` - `Simulation`, which steps a whole flock, and its settings
- `src/main.rs` - The window, and the settings it runs with
- `docs/maintenance_guide.md` - Development guide, included in the published documentation

## Rules That Are Easy to Break

- **A step reads the old flock and writes a new one.** Updating boids in place would let later boids see their neighbors' new positions.
- **The grid's cells must be at least as large as the largest radius,** or neighbors in cells further away are missed. `Simulation::new` sizes them from the config, so changing a radius at runtime needs a new `Simulation`.
- **`.github/workflows/release.yml` is generated.** Change `dist-workspace.toml` and run `dist generate` instead of editing it. CI fails if they don't match.
- **The IDs in `Cargo.toml` and `wix/main.wxs` must match,** and every project needs its own. Windows treats applications with the same IDs as one application.
- **Pushing a version tag publishes a release.** Merging doesn't.

## Commands

```sh
cargo run --release                          # Open the window
cargo test                                   # Run tests
cargo clippy --all-targets -- -D warnings    # Linting
cargo fmt                                    # Formatting
cargo deny check                             # Check dependencies
cargo doc --no-deps --open                   # Build and open the documentation
dist generate --check                        # Check that the release workflow is up to date
```

## Conventions

- Doc comments on everything, including modules and tests. `missing_docs` is a warning, and CI treats warnings as errors.
- The version must match in `Cargo.toml` and `Cargo.lock`.
