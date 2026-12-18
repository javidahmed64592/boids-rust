//! Boids algorithm — pure math layer.
//!
//! [`Vec2`] and [`Boid`], and the three rules that steer a boid: [`separation`],
//! [`alignment`] and [`cohesion`]. [`sim`] runs a whole flock with them.
//!
//! See the [`maintenance_guide`] for how to set up a development environment.

// ---------------------------------------------------------------------
// Vec2
// ---------------------------------------------------------------------

mod grid;
pub mod sim;

#[cfg(doc)]
#[doc = include_str!("../docs/maintenance_guide.md")]
pub mod maintenance_guide {}

pub use grid::SpatialGrid;
use std::ops::{Add, Sub};

/// A 2D vector, used for positions, velocities and accelerations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Vec2 {
    /// Horizontal component.
    pub x: f32,
    /// Vertical component.
    pub y: f32,
}

impl Add for Vec2 {
    type Output = Vec2;

    fn add(self, other: Vec2) -> Vec2 {
        Vec2 {
            x: self.x + other.x,
            y: self.y + other.y,
        }
    }
}

impl Sub for Vec2 {
    type Output = Vec2;

    fn sub(self, other: Vec2) -> Vec2 {
        Vec2 {
            x: self.x - other.x,
            y: self.y - other.y,
        }
    }
}

impl Vec2 {
    /// Creates a vector from its components.
    pub fn new(x: f32, y: f32) -> Self {
        Vec2 { x, y }
    }

    /// The vector with both components zero.
    pub fn zero() -> Self {
        Vec2 { x: 0.0, y: 0.0 }
    }

    /// Scalar multiplication.
    pub fn scale(self, s: f32) -> Vec2 {
        Vec2 {
            x: self.x * s,
            y: self.y * s,
        }
    }

    /// Squared length — prefer this over `length()` when you only need
    /// to compare or weight by distance, to avoid an unnecessary sqrt.
    pub fn length_squared(self) -> f32 {
        self.x * self.x + self.y * self.y
    }

    /// Euclidean length.
    pub fn length(self) -> f32 {
        self.length_squared().sqrt()
    }

    /// Distance between two points.
    pub fn distance(self, other: Vec2) -> f32 {
        (self - other).length()
    }

    /// Squared distance between two points.
    pub fn distance_squared(self, other: Vec2) -> f32 {
        (self - other).length_squared()
    }

    /// Unit vector in the same direction. Decide what happens for the
    /// zero vector (return zero? panic? something else?) — and test it.
    pub fn normalize(self) -> Vec2 {
        let len = self.length();
        if len == 0.0 {
            Vec2::zero()
        } else {
            self.scale(1.0 / len)
        }
    }

    /// Clamp the vector's length to `max`, preserving direction.
    /// Vectors already at or under `max` are returned unchanged.
    pub fn clamp_length(self, max: f32) -> Vec2 {
        if self.length() > max {
            self.normalize().scale(max)
        } else {
            self
        }
    }
}

// ---------------------------------------------------------------------
// Boid
// ---------------------------------------------------------------------

/// One member of the flock.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Boid {
    /// Where the boid is, in world units.
    pub position: Vec2,
    /// How far the boid moves each second.
    pub velocity: Vec2,
}

impl Boid {
    /// Creates a boid at `position`, moving with `velocity`.
    pub fn new(position: Vec2, velocity: Vec2) -> Self {
        Boid { position, velocity }
    }
}

// ---------------------------------------------------------------------
// Neighbor finding
// ---------------------------------------------------------------------

/// Returns references to every boid in `boids` within `radius` of
/// `boid`, excluding `boid` itself.
pub fn find_neighbors<'a, I>(boid: &Boid, candidates: I, radius: f32) -> Vec<&'a Boid>
where
    I: IntoIterator<Item = &'a Boid>,
{
    candidates
        .into_iter()
        .filter(|&other| {
            let distance = boid.position.distance(other.position);
            distance < radius && boid.position != other.position
        })
        .collect()
}

// ---------------------------------------------------------------------
// The three rules
// ---------------------------------------------------------------------

/// Steer away from nearby neighbors, weighted more strongly the closer
/// they are. Returns the zero vector if `neighbors` is empty.
pub fn separation(boid: &Boid, neighbors: &[&Boid]) -> Vec2 {
    if neighbors.is_empty() {
        Vec2::zero()
    } else {
        let mut steer = Vec2::zero();
        for &neighbor in neighbors {
            let diff = boid.position - neighbor.position;
            let distance = diff.length_squared();
            if distance > 0.0 {
                steer = steer + diff.scale(1.0 / distance);
            }
        }
        steer
    }
}

/// Steer towards the average heading of `neighbors`.
/// Returns the zero vector if `neighbors` is empty.
pub fn alignment(boid: &Boid, neighbors: &[&Boid], max_speed: f32) -> Vec2 {
    if neighbors.is_empty() {
        Vec2::zero()
    } else {
        let mut avg_velocity = Vec2::zero();
        for &neighbor in neighbors {
            avg_velocity = avg_velocity + neighbor.velocity;
        }
        avg_velocity = avg_velocity.scale(1.0 / neighbors.len() as f32);

        let desired = avg_velocity.normalize().scale(max_speed);
        desired - boid.velocity
    }
}

/// Steer towards the centroid of `neighbors`.
/// Returns the zero vector if `neighbors` is empty.
pub fn cohesion(boid: &Boid, neighbors: &[&Boid]) -> Vec2 {
    if neighbors.is_empty() {
        Vec2::zero()
    } else {
        let mut steer = Vec2::zero();
        for &neighbor in neighbors {
            steer = steer + neighbor.position;
        }
        steer = steer.scale(1.0 / neighbors.len() as f32);
        steer = steer - boid.position;
        steer - boid.velocity
    }
}

// ---------------------------------------------------------------------
// Combining + integrating
// ---------------------------------------------------------------------

/// Weights for combining the three rules into one acceleration vector.
#[derive(Debug, Clone, Copy)]
pub struct Weights {
    /// Weight of [`separation`].
    pub separation: f32,
    /// Weight of [`alignment`].
    pub alignment: f32,
    /// Weight of [`cohesion`].
    pub cohesion: f32,
}

/// Combine the three rule outputs into a single acceleration vector.
pub fn combine(separation: Vec2, alignment: Vec2, cohesion: Vec2, weights: Weights) -> Vec2 {
    separation.scale(weights.separation)
        + alignment.scale(weights.alignment)
        + cohesion.scale(weights.cohesion)
}

/// Apply `acceleration` to `boid` over timestep `dt`, clamping the
/// resulting velocity to `max_speed`. Returns (new_velocity, new_position).
pub fn steer(boid: &Boid, acceleration: Vec2, dt: f32, max_speed: f32) -> (Vec2, Vec2) {
    let new_velocity = (boid.velocity + acceleration.scale(dt)).clamp_length(max_speed);
    let new_position = boid.position + new_velocity.scale(dt);
    (new_velocity, new_position)
}

// ---------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------

/// Tests of the vector maths and the three rules.
#[cfg(test)]
mod tests {
    use super::*;

    // --- Vec2 basics ---

    /// Adding vectors adds each component.
    #[test]
    fn add_combines_components() {
        assert_eq!(
            Vec2::new(1.0, 2.0) + Vec2::new(3.0, 4.0),
            Vec2::new(4.0, 6.0)
        );
    }

    /// Subtracting vectors subtracts each component.
    #[test]
    fn sub_combines_components() {
        assert_eq!(
            Vec2::new(5.0, 7.0) - Vec2::new(3.0, 4.0),
            Vec2::new(2.0, 3.0)
        );
    }

    /// Scaling multiplies each component.
    #[test]
    fn scale_multiplies_components() {
        assert_eq!(Vec2::new(1.0, 2.0).scale(3.0), Vec2::new(3.0, 6.0));
    }

    /// The squared length of (3, 4) is 25.
    #[test]
    fn length_squared_matches_length() {
        assert_eq!(Vec2::new(3.0, 4.0).length_squared(), 25.0);
    }

    /// Normalizing the zero vector gives the zero vector.
    #[test]
    fn normalize_zero_vector_behaves_as_decided() {
        assert_eq!(Vec2::zero().normalize(), Vec2::zero());
    }

    /// A vector shorter than the limit isn't changed.
    #[test]
    fn clamp_length_under_max_is_unchanged() {
        assert_eq!(Vec2::new(3.0, 4.0).clamp_length(5.0), Vec2::new(3.0, 4.0));
    }

    /// A vector longer than the limit keeps its direction and gets the limit's length.
    #[test]
    fn clamp_length_over_max_is_scaled_down() {
        assert_eq!(Vec2::new(3.0, 4.0).clamp_length(2.5), Vec2::new(1.5, 2.0));
    }

    // --- find_neighbors ---

    /// A boid isn't its own neighbor.
    #[test]
    fn find_neighbors_excludes_self() {
        let radius: f32 = 1.0;
        let radius_sqrt = radius.sqrt();
        let boids = vec![
            Boid::new(Vec2::new(0.0, 0.0), Vec2::zero()),
            Boid::new(
                Vec2::new(radius_sqrt / 2.0, radius_sqrt / 2.0),
                Vec2::zero(),
            ),
            Boid::new(Vec2::new(radius_sqrt, radius_sqrt), Vec2::zero()),
        ];
        let boid = &boids[0];
        let neighbors = find_neighbors(boid, &boids, radius);
        assert!(!neighbors.contains(&boid));
    }

    /// Boids further away than the radius aren't neighbors.
    #[test]
    fn find_neighbors_excludes_boids_outside_radius() {
        let radius: f32 = 1.0;
        let radius_sqrt = radius.sqrt();

        let boid_outside = Boid::new(
            Vec2::new(radius_sqrt * 2.0, radius_sqrt * 2.0),
            Vec2::zero(),
        );
        let boids = vec![
            Boid::new(Vec2::new(0.0, 0.0), Vec2::zero()),
            Boid::new(
                Vec2::new(radius_sqrt / 2.0, radius_sqrt / 2.0),
                Vec2::zero(),
            ),
            Boid::new(Vec2::new(radius_sqrt, radius_sqrt), Vec2::zero()),
            boid_outside,
        ];
        let boid = &boids[0];
        let neighbors = find_neighbors(boid, &boids, radius);
        assert!(!neighbors.contains(&&boid_outside));
    }

    // --- separation ---

    /// Without neighbors, separation doesn't steer.
    #[test]
    fn separation_with_no_neighbors_is_zero() {
        let boid = Boid::new(Vec2::new(0.0, 0.0), Vec2::zero());
        let neighbors: Vec<&Boid> = vec![];
        assert_eq!(separation(&boid, &neighbors), Vec2::zero());
    }

    /// Separation steers directly away from a single neighbor.
    #[test]
    fn separation_pushes_away_from_a_single_close_neighbor() {
        let boid = Boid::new(Vec2::new(0.0, 0.0), Vec2::zero());
        let neighbors = [&Boid::new(Vec2::new(1.0, 0.0), Vec2::zero())];
        assert_eq!(separation(&boid, &neighbors), Vec2::new(-1.0, 0.0));
    }

    // --- alignment ---

    /// Without neighbors, alignment doesn't steer.
    #[test]
    fn alignment_with_no_neighbors_is_zero() {
        let boid = Boid::new(Vec2::new(0.0, 0.0), Vec2::zero());
        let neighbors: Vec<&Boid> = vec![];
        assert_eq!(alignment(&boid, &neighbors, 1.0), Vec2::zero());
    }

    /// Alignment steers towards the heading of a neighbor at full speed.
    #[test]
    fn alignment_matches_identical_neighbor_velocities() {
        let boid = Boid::new(Vec2::new(0.0, 0.0), Vec2::zero());
        let neighbors = [&Boid::new(Vec2::new(1.0, 0.0), Vec2::new(1.0, 0.0))];
        assert_eq!(alignment(&boid, &neighbors, 1.0), Vec2::new(1.0, 0.0));
    }

    // --- cohesion ---

    /// Without neighbors, cohesion doesn't steer.
    #[test]
    fn cohesion_with_no_neighbors_is_zero() {
        let boid = Boid::new(Vec2::new(0.0, 0.0), Vec2::zero());
        let neighbors: Vec<&Boid> = vec![];
        assert_eq!(cohesion(&boid, &neighbors), Vec2::zero());
    }

    /// A boid in the middle of a symmetric ring is already at the centre, so cohesion barely steers.
    #[test]
    fn cohesion_toward_symmetric_ring_is_near_zero() {
        let boid = Boid::new(Vec2::new(0.0, 0.0), Vec2::zero());
        let neighbors = [
            &Boid::new(Vec2::new(1.0, 0.0), Vec2::zero()),
            &Boid::new(Vec2::new(-1.0, 0.0), Vec2::zero()),
            &Boid::new(Vec2::new(0.0, 1.0), Vec2::zero()),
            &Boid::new(Vec2::new(0.0, -1.0), Vec2::zero()),
        ];
        let result = cohesion(&boid, &neighbors);
        assert!(result.x.abs() < 1e-6 && result.y.abs() < 1e-6);
    }

    // --- steer ---
    /// Combining the rules and steering gives a moving boid within the speed limit, moved by its new velocity.
    #[test]
    fn test_steer_loop() {
        let boid = Boid::new(Vec2::new(0.0, 0.0), Vec2::zero());
        let neighbors = [
            &Boid::new(Vec2::new(1.0, 0.0), Vec2::new(1.0, 0.0)),
            &Boid::new(Vec2::new(-1.0, 0.0), Vec2::new(-1.0, 0.0)),
            &Boid::new(Vec2::new(0.0, 1.0), Vec2::new(0.0, 1.0)),
        ];

        let dt = 0.1;
        let max_speed = 1.0;

        let separation = separation(&boid, &neighbors);
        let alignment = alignment(&boid, &neighbors, max_speed);
        let cohesion = cohesion(&boid, &neighbors);

        let acceleration = combine(
            separation,
            alignment,
            cohesion,
            Weights {
                separation: 1.0,
                alignment: 1.0,
                cohesion: 1.0,
            },
        );
        let (new_velocity, new_position) = steer(&boid, acceleration, dt, max_speed);

        // Check that the new velocity is clamped to max_speed
        assert!(new_velocity.length() > 0.0);
        assert!(new_velocity.length() <= max_speed);

        // Check that the new position is updated correctly
        assert_eq!(new_position, boid.position + new_velocity.scale(dt));
    }
}
