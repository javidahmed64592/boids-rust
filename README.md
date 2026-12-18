[![Rust](https://img.shields.io/badge/Rust-1.95.0-blue?style=flat-square&logo=rust)](https://www.rust-lang.org/)
[![CI](https://img.shields.io/github/actions/workflow/status/javidahmed64592/boids-rust/ci.yml?branch=main&style=flat-square&label=CI&logo=github)](https://github.com/javidahmed64592/boids-rust/actions/workflows/ci.yml)
[![Docs](https://img.shields.io/github/actions/workflow/status/javidahmed64592/boids-rust/docs.yml?branch=main&style=flat-square&label=Docs&logo=github)](https://github.com/javidahmed64592/boids-rust/actions/workflows/docs.yml)
[![Release](https://img.shields.io/github/actions/workflow/status/javidahmed64592/boids-rust/release.yml?style=flat-square&label=Release&logo=github)](https://github.com/javidahmed64592/boids-rust/actions/workflows/release.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

<!-- omit from toc -->
# boids-rust

A Rust implementation of the Boids algorithm for simulating flocking behavior.

<!-- omit from toc -->
## Table of Contents

- [Running](#running)
- [How It Works](#how-it-works)
- [License](#license)

## Running

```sh
cargo run --release
```

This opens a window with 300 boids that bounce off its edges. To change their number, speed or rules, edit the settings in `src/main.rs`.

## How It Works

Each boid steers by three rules, using only the boids near it:

- **Separation:** move away from neighbors that are too close, more strongly the closer they are.
- **Alignment:** turn towards the neighbors' average heading.
- **Cohesion:** move towards the neighbors' average position.

The rules' results are weighted, added together and limited, then applied to the boid's velocity. Every boid is moved from the same snapshot of the flock, and a grid of cells means each boid only checks the boids in nearby cells for neighbors.

For development, see the [maintenance guide](docs/maintenance_guide.md).

## License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.
