//! A 2D box that falls under gravity and bounces on the floor `y = 0`.

#![forbid(unsafe_code)]
/// A 2D vector.
#[derive(Debug, Clone, Copy, PartialEq)]
// `len` is a length in space, not a number of items.
#[allow(clippy::len_without_is_empty)]
pub struct Vec2(pub f64, pub f64);

impl Vec2 {
    /// The zero vector.
    pub fn zero() -> Self {
        Vec2(0.0, 0.0)
    }
    /// Dot product.
    pub fn dot(&self, o: &Vec2) -> f64 {
        self.0 * o.0 + self.1 * o.1
    }
    /// The z component of the 3D cross product.
    pub fn cross(&self, o: &Vec2) -> f64 {
        self.0 * o.1 - self.1 * o.0
    }
    /// Sum.
    #[allow(clippy::should_implement_trait)]
    pub fn add(&self, o: &Vec2) -> Vec2 {
        Vec2(self.0 + o.0, self.1 + o.1)
    }
    /// Difference.
    #[allow(clippy::should_implement_trait)]
    pub fn sub(&self, o: &Vec2) -> Vec2 {
        Vec2(self.0 - o.0, self.1 - o.1)
    }
    /// Multiply by a number.
    pub fn scale(&self, s: f64) -> Vec2 {
        Vec2(self.0 * s, self.1 * s)
    }
    /// Length.
    pub fn len(&self) -> f64 {
        self.dot(self).sqrt()
    }
}

/// Gravity, in m/s².
pub const GRAVITY: f64 = 9.81;

/// A rectangular body of uniform density.
#[derive(Debug, Clone)]
pub struct RigidBody {
    /// Centre of mass.
    pub pos: Vec2,
    /// Velocity of the centre.
    pub vel: Vec2,
    /// Orientation in radians, counter-clockwise.
    pub angle: f64,
    /// Angular velocity in radians per second.
    pub ang_vel: f64,
    /// Mass.
    pub mass: f64,
    /// Moment of inertia about the centre.
    pub inertia: f64,
    /// Half the width and half the height.
    pub half_ext: Vec2,
    /// Coefficient of restitution, 0 (no bounce) to 1.
    pub restitution: f64,
    /// Share of the angular velocity kept over each 0.01 s. 1 means no damping.
    pub angular_damping: f64,
}

impl RigidBody {
    /// A box of width `w` and height `h` at rest, level, centred on (x, y).
    ///
    /// # Panics
    ///
    /// If the width, height or mass is not a positive finite number.
    pub fn new(x: f64, y: f64, w: f64, h: f64, mass: f64) -> Self {
        assert!(
            [w, h, mass].iter().all(|v| v.is_finite() && *v > 0.0),
            "width, height and mass must be positive"
        );
        RigidBody {
            pos: Vec2(x, y),
            vel: Vec2::zero(),
            angle: 0.0,
            ang_vel: 0.0,
            mass,
            inertia: mass * (w * w + h * h) / 12.0,
            half_ext: Vec2(w / 2.0, h / 2.0),
            restitution: 0.4,
            angular_damping: 0.999,
        }
    }

    /// The four corners in world space.
    pub fn corners(&self) -> [Vec2; 4] {
        let c = self.angle.cos();
        let s = self.angle.sin();
        let Vec2(hw, hh) = self.half_ext;
        let rot =
            |lx: f64, ly: f64| Vec2(self.pos.0 + c * lx - s * ly, self.pos.1 + s * lx + c * ly);
        [rot(-hw, -hh), rot(hw, -hh), rot(hw, hh), rot(-hw, hh)]
    }

    /// Apply an impulse at a point given in world space.
    pub fn apply_impulse(&mut self, impulse: &Vec2, contact: &Vec2) {
        let r = contact.sub(&self.pos);
        self.vel = self.vel.add(&impulse.scale(1.0 / self.mass));
        self.ang_vel += r.cross(impulse) / self.inertia;
    }

    /// Advance by `dt` seconds (semi-implicit Euler).
    pub fn step(&mut self, dt: f64) {
        self.vel.1 -= GRAVITY * dt;
        self.pos = self.pos.add(&self.vel.scale(dt));
        self.angle += self.ang_vel * dt;
        self.hit_floor();
        self.ang_vel *= self.angular_damping.powf(dt / 0.01);
    }

    /// Lift the box out of the floor and apply the contact impulses together.
    fn hit_floor(&mut self) {
        let below: Vec<Vec2> = self.corners().into_iter().filter(|c| c.1 < 0.0).collect();
        let Some(depth) = below.iter().map(|c| -c.1).reduce(f64::max) else {
            return;
        };

        // Each contact as (lever arm, normal velocity).
        let contacts: Vec<(f64, f64)> = below
            .iter()
            .map(|c| {
                let arm = c.0 - self.pos.0;
                (arm, self.vel.1 + self.ang_vel * arm)
            })
            .collect();
        if contacts.iter().any(|&(_, v)| v < 0.0) {
            let (up, turn) = self.impulse_for(&contacts);
            self.vel.1 += up / self.mass;
            self.ang_vel += turn / self.inertia;
        }
        self.pos.1 += depth;
    }

    /// The total upward impulse and its moment such that every contact leaves
    /// at least as fast as `-restitution * v`, and only contacts that leave at
    /// exactly that speed push. All normals point up, so there are two unknowns
    /// and at most two contacts need to push.
    fn impulse_for(&self, contacts: &[(f64, f64)]) -> (f64, f64) {
        let (m, i) = (1.0 / self.mass, 1.0 / self.inertia);
        let coupling = |a: f64, b: f64| m + i * a * b;
        // How much contact `a` must still gain.
        let need = |&(_, v): &(f64, f64)| -(1.0 + self.restitution) * v;
        let works = |pushes: &[(f64, f64)]| {
            let up: f64 = pushes.iter().map(|p| p.1).sum();
            let turn: f64 = pushes.iter().map(|p| p.0 * p.1).sum();
            let ok = pushes.iter().all(|p| p.1 >= 0.0)
                && contacts.iter().all(|c| {
                    let gained = m * up + i * c.0 * turn;
                    gained >= need(c) - 1e-9 * (1.0 + need(c).abs())
                });
            ok.then_some((up, turn))
        };

        for a in contacts {
            let push = need(a) / coupling(a.0, a.0);
            if let Some(found) = works(&[(a.0, push)]) {
                return found;
            }
        }
        for (n, a) in contacts.iter().enumerate() {
            for b in &contacts[n + 1..] {
                let (aa, bb, ab) = (coupling(a.0, a.0), coupling(b.0, b.0), coupling(a.0, b.0));
                // Zero when both contacts have the same lever arm.
                let det = m * i * (a.0 - b.0) * (a.0 - b.0);
                if det <= 1e-12 * aa * bb {
                    continue;
                }
                let pa = (need(a) * bb - need(b) * ab) / det;
                let pb = (need(b) * aa - need(a) * ab) / det;
                if let Some(found) = works(&[(a.0, pa), (b.0, pb)]) {
                    return found;
                }
            }
        }
        (0.0, 0.0)
    }
}
