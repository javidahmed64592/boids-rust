//! Boids algorithm — simulation layer.

use crate::{
    Boid, SpatialGrid, Vec2, Weights, alignment, cohesion, combine, find_neighbors, separation,
};
use rand::{RngExt, rng};

// ---------------------------------------------------------------------
// Config
// ---------------------------------------------------------------------

/// How out-of-bounds boids are handled at the edge of the world.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BoundaryMode {
    /// Positions wrap around to the opposite edge (torus world).
    Wrap,
    /// The relevant velocity component is flipped on contact with an edge.
    Bounce,
}

/// Settings for a [`Simulation`].
#[derive(Debug, Clone, Copy)]
pub struct SimConfig {
    /// Radius used for alignment and cohesion neighbor search.
    pub perception_radius: f32,
    /// Radius used for separation neighbor search.
    pub separation_radius: f32,
    /// How strongly each rule steers.
    pub weights: Weights,
    /// The fastest a boid can move, in world units per second.
    pub max_speed: f32,
    /// Limits steering: a boid's acceleration is at most `max_speed / max_force_scale`.
    pub max_force_scale: f32,
    /// World size.
    /// World width.
    pub width: f32,
    /// World height.
    pub height: f32,
    /// What happens at the edges of the world.
    pub boundary_mode: BoundaryMode,
}

/// Settings for [`spawn_boids`].
#[derive(Debug, Clone, Copy)]
pub struct BoidConfig {
    /// How many boids to create.
    pub count: usize,
    /// Every boid's starting speed.
    pub initial_speed: f32,
    /// The range of starting x positions.
    pub pos_x_range: (f32, f32),
    /// The range of starting y positions.
    pub pos_y_range: (f32, f32),
}

/// Creates boids at random positions within the ranges, each heading in a random direction.
pub fn spawn_boids(config: BoidConfig) -> Vec<Boid> {
    let mut rng = rng();
    (0..config.count)
        .map(|_| {
            let position = Vec2::new(
                rng.random_range(config.pos_x_range.0..config.pos_x_range.1),
                rng.random_range(config.pos_y_range.0..config.pos_y_range.1),
            );
            let angle = rng.random_range(0.0..std::f32::consts::TAU);
            let velocity = Vec2::new(angle.cos(), angle.sin()).scale(config.initial_speed);
            Boid::new(position, velocity)
        })
        .collect()
}

// ---------------------------------------------------------------------
// Simulation
// ---------------------------------------------------------------------

/// A flock, and the settings that it moves by.
pub struct Simulation {
    /// The flock as of the last step.
    pub boids: Vec<Boid>,
    /// The settings, which can be changed between steps.
    pub config: SimConfig,
    /// Speeds up neighbor search. Rebuilt at the start of every step.
    grid: SpatialGrid,
}

impl Simulation {
    /// Creates a simulation of `boids`, with cells as large as the larger of the two radii.
    pub fn new(boids: Vec<Boid>, config: SimConfig) -> Self {
        let grid = SpatialGrid::new(config.perception_radius.max(config.separation_radius));
        Simulation {
            boids,
            config,
            grid,
        }
    }

    /// Advance the simulation by one timestep.
    ///
    /// Must be two-phase: compute every boid's new (velocity, position)
    /// from the current snapshot of `self.boids` first, then apply all
    /// updates at once. Computing and mutating in the same pass would let
    /// later boids in the loop see already-updated neighbors instead of
    /// the previous frame's state.
    pub fn step(&mut self, dt: f32) {
        self.grid.rebuild(&self.boids);

        let new_boids: Vec<Boid> = self
            .boids
            .iter()
            .enumerate()
            .map(|(index, boid)| {
                let acceleration = self
                    .compute_acceleration(boid, index)
                    .clamp_length(self.config.max_speed / self.config.max_force_scale);
                let new_velocity =
                    (boid.velocity + acceleration.scale(dt)).clamp_length(self.config.max_speed);
                let new_position = boid.position + new_velocity.scale(dt);
                let (final_velocity, final_position) =
                    self.apply_boundary(new_velocity, new_position);
                Boid {
                    position: final_position,
                    velocity: final_velocity,
                }
            })
            .collect();

        self.boids = new_boids;
    }

    /// Compute the steering acceleration for a single boid against the
    /// rest of the (unmodified) flock, using `self.config`.
    fn compute_acceleration(&self, boid: &Boid, self_index: usize) -> Vec2 {
        let broad_radius = self
            .config
            .perception_radius
            .max(self.config.separation_radius);

        let candidate_indices = self.grid.query_candidates(boid, self_index);
        let candidates: Vec<&Boid> = candidate_indices.iter().map(|&i| &self.boids[i]).collect();
        let broad_neighbors = find_neighbors(boid, candidates.iter().copied(), broad_radius);

        let (perception_neighbors, separation_neighbors) =
            if self.config.perception_radius >= self.config.separation_radius {
                let separation_neighbors = find_neighbors(
                    boid,
                    broad_neighbors.iter().copied(),
                    self.config.separation_radius,
                );
                (broad_neighbors, separation_neighbors)
            } else {
                let perception_neighbors = find_neighbors(
                    boid,
                    broad_neighbors.iter().copied(),
                    self.config.perception_radius,
                );
                (perception_neighbors, broad_neighbors)
            };

        let separation = separation(boid, &separation_neighbors);
        let alignment = alignment(boid, &perception_neighbors, self.config.max_speed);
        let cohesion = cohesion(boid, &perception_neighbors);
        combine(separation, alignment, cohesion, self.config.weights)
    }

    /// Apply `self.config.boundary_mode` to a single (velocity, position)
    /// pair, returning the corrected pair.
    fn apply_boundary(&self, velocity: Vec2, position: Vec2) -> (Vec2, Vec2) {
        match self.config.boundary_mode {
            BoundaryMode::Wrap => {
                let new_position = Vec2 {
                    x: (position.x + self.config.width) % self.config.width,
                    y: (position.y + self.config.height) % self.config.height,
                };
                (velocity, new_position)
            }
            BoundaryMode::Bounce => {
                let mut new_velocity = velocity;
                let mut new_position = position;

                if new_position.x < 0.0 || new_position.x > self.config.width {
                    new_velocity.x = -new_velocity.x;
                    new_position.x = new_position.x.clamp(0.0, self.config.width);
                }
                if new_position.y < 0.0 || new_position.y > self.config.height {
                    new_velocity.y = -new_velocity.y;
                    new_position.y = new_position.y.clamp(0.0, self.config.height);
                }

                (new_velocity, new_position)
            }
        }
    }
}

// ---------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------

/// Tests of stepping the simulation and its boundaries.
#[cfg(test)]
mod tests {
    use super::*;

    /// Four boids close together, heading in different directions.
    fn test_boids() -> Vec<Boid> {
        vec![
            Boid {
                position: Vec2 { x: 0.0, y: 0.0 },
                velocity: Vec2 { x: 1.0, y: 0.0 },
            },
            Boid {
                position: Vec2 { x: 1.0, y: 1.0 },
                velocity: Vec2 { x: 0.0, y: 1.0 },
            },
            Boid {
                position: Vec2 { x: 2.0, y: 2.0 },
                velocity: Vec2 { x: -1.0, y: 0.0 },
            },
            Boid {
                position: Vec2 { x: 3.0, y: 3.0 },
                velocity: Vec2 { x: 0.0, y: -1.0 },
            },
        ]
    }

    /// Settings for a 100 by 100 world whose edges wrap around.
    fn test_config() -> SimConfig {
        SimConfig {
            perception_radius: 5.0,
            separation_radius: 1.0,
            weights: Weights {
                separation: 1.0,
                alignment: 1.0,
                cohesion: 1.0,
            },
            max_speed: 2.0,
            max_force_scale: 5.0,
            width: 100.0,
            height: 100.0,
            boundary_mode: BoundaryMode::Wrap,
        }
    }

    /// A simulation of `boids` with [`test_config`].
    fn test_simulation(boids: Vec<Boid>) -> Simulation {
        Simulation::new(boids, test_config())
    }

    /// Stepping doesn't add or remove boids.
    #[test]
    fn step_preserves_boid_count() {
        let mut sim = test_simulation(test_boids());
        let initial_boid_count = sim.boids.len();
        sim.step(1.0);
        assert_eq!(sim.boids.len(), initial_boid_count);
    }

    /// No boid is faster than the speed limit after a step.
    #[test]
    fn step_never_exceeds_max_speed() {
        let mut sim = test_simulation(test_boids());
        sim.step(1.0);
        for boid in &sim.boids {
            let speed = (boid.velocity.x.powi(2) + boid.velocity.y.powi(2)).sqrt();
            assert!(speed <= sim.config.max_speed);
        }
    }

    /// Two simulations of the same flock step to the same state.
    #[test]
    fn step_is_deterministic() {
        let mut sim1 = test_simulation(test_boids());
        let mut sim2 = test_simulation(test_boids());
        sim1.step(1.0);
        sim2.step(1.0);
        for (boid1, boid2) in sim1.boids.iter().zip(sim2.boids.iter()) {
            assert_eq!(boid1.position, boid2.position);
            assert_eq!(boid1.velocity, boid2.velocity);
        }
    }

    /// With wrapping, a boid that crosses the right edge comes back inside the world.
    #[test]
    fn wrap_boundary_wraps_position_past_edge() {
        let mut sim = test_simulation(vec![Boid {
            position: Vec2 { x: 99.0, y: 50.0 },
            velocity: Vec2 { x: 20.0, y: 0.0 },
        }]);
        sim.step(1.0);
        let new_position = sim.boids[0].position;
        assert!(new_position.x < sim.config.width);
    }

    /// With bouncing, a boid moving out through the left edge turns back.
    #[test]
    fn bounce_boundary_flips_velocity_component_at_edge() {
        let mut sim = test_simulation(vec![Boid {
            position: Vec2 { x: 0.0, y: 50.0 },
            velocity: Vec2 { x: -2.0, y: 0.0 },
        }]);
        sim.config.boundary_mode = BoundaryMode::Bounce;
        sim.step(1.0);
        let boid = &sim.boids[0];
        assert!(boid.velocity.x > 0.0);
    }
}
