//! Momentum and energy, in flight, at each impact and over long runs.

use rigid_body::{RigidBody, Vec2, GRAVITY};

struct Rng(u64);
impl Rng {
    /// A number in [-1, 1).
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % 2_000_000) as f64 / 1e6 - 1.0
    }
}

fn energy(b: &RigidBody) -> f64 {
    0.5 * b.mass * b.vel.dot(&b.vel)
        + 0.5 * b.inertia * b.ang_vel * b.ang_vel
        + b.mass * GRAVITY * b.pos.1
}

fn flat(y: f64, vy: f64) -> RigidBody {
    let mut b = RigidBody::new(0.0, y, 2.0, 1.0, 5.0);
    b.vel = Vec2(0.0, vy);
    b
}

#[test]
fn a_flat_landing_stays_flat() {
    for width in [0.01, 0.3, 2.0, 50.0] {
        let mut b = RigidBody::new(0.0, 0.51, width, 1.0, 5.0);
        b.vel = Vec2(0.0, -3.0);
        b.step(0.01);
        assert!(b.ang_vel.abs() < 1e-6, "width {width}: {}", b.ang_vel);
        assert!((b.vel.1 - 0.4 * (3.0 + GRAVITY * 0.01)).abs() < 1e-9);
    }
}

#[test]
fn a_sunk_box_is_lifted_to_the_floor_and_no_higher() {
    let mut b = flat(0.3, 0.0);
    b.step(0.01);
    assert!((b.pos.1 - 0.5).abs() < 1e-12, "{}", b.pos.1);
}

#[test]
fn free_flight_conserves_momentum() {
    let mut b = flat(1e7, 0.0);
    b.vel = Vec2(3.0, 0.0);
    b.ang_vel = 2.0;
    b.angular_damping = 1.0;
    let (dt, steps) = (0.001, 100_000);
    let start = energy(&b);
    for _ in 0..steps {
        b.step(dt);
    }
    assert_eq!((b.vel.0, b.ang_vel), (3.0, 2.0));
    assert!((b.vel.1 + GRAVITY * dt * steps as f64).abs() < 1e-7);
    // Semi-implicit Euler loses exactly m g² dt² / 2 per step.
    let drift = -0.5 * b.mass * GRAVITY * GRAVITY * dt * dt * steps as f64;
    assert!((energy(&b) - start - drift).abs() < 1e-4);
}

#[test]
fn damping_does_not_depend_on_the_time_step() {
    let run = |dt: f64, steps: usize| {
        let mut b = flat(1000.0, 0.0);
        b.ang_vel = 2.0;
        for _ in 0..steps {
            b.step(dt);
        }
        b.ang_vel
    };
    assert!((run(0.01, 100) - run(0.001, 1000)).abs() < 1e-9);
}

/// For any contact state, the impulses must satisfy Moreau's impact law. Its
/// energy change is then exactly -(1-e)/(2(1+e)) of the kinetic energy of the
/// velocity jump, so never positive.
#[test]
fn every_impact_obeys_the_impact_law() {
    let mut r = Rng(5);
    let mut impacts = 0;
    for _ in 0..200_000 {
        let w = 10f64.powf(r.next());
        let mut b = RigidBody::new(0.0, 0.0, w, 1.0, 1.0 + r.next().abs());
        b.angle = 4.0 * r.next();
        b.pos.1 = (w.hypot(1.0) / 2.0) * r.next();
        b.vel = Vec2(r.next(), 5.0 * r.next());
        b.ang_vel = 5.0 * r.next();
        b.restitution = r.next().abs();
        b.angular_damping = 1.0;

        let contacts: Vec<f64> = b
            .corners()
            .iter()
            .filter(|c| c.1 < 0.0)
            .map(|c| c.0 - b.pos.0)
            .collect();
        let before = b.clone();
        b.step(0.0);
        let dv = b.vel.1 - before.vel.1;
        let dw = b.ang_vel - before.ang_vel;
        let speed = |x: f64, s: &RigidBody| s.vel.1 + s.ang_vel * x;
        if !contacts.iter().any(|&x| speed(x, &before) < 0.0) {
            assert_eq!((dv, dw), (0.0, 0.0));
            continue;
        }
        impacts += 1;
        for &x in &contacts {
            let least = -b.restitution * speed(x, &before);
            assert!(speed(x, &b) >= least - 1e-6, "still sinking");
        }
        let jump = before.mass * dv * dv + before.inertia * dw * dw;
        let kinetic = |s: &RigidBody| {
            0.5 * s.mass * s.vel.dot(&s.vel) + 0.5 * s.inertia * s.ang_vel * s.ang_vel
        };
        let e = before.restitution;
        let want = -(1.0 - e) / (2.0 * (1.0 + e)) * jump;
        let got = kinetic(&b) - kinetic(&before);
        assert!(
            (got - want).abs() < 1e-6 * (1.0 + kinetic(&before)),
            "{got} {want}"
        );
        assert_eq!(b.vel.0, before.vel.0, "a frictionless floor");
    }
    assert!(impacts > 10_000);
}

#[test]
fn long_runs_settle_without_gaining_energy() {
    let mut worst = 0.0f64;
    for k in 0..200 {
        let mut b = RigidBody::new(0.0, 2.0 + (k % 7) as f64, 2.0, 1.0, 5.0);
        b.angle = k as f64 * 0.173;
        b.ang_vel = (k % 11) as f64 - 5.0;
        let start = energy(&b);
        let mut low = start;
        for _ in 0..5000 {
            b.step(0.01);
            worst = worst.max(energy(&b) - low);
            low = low.min(energy(&b));
            assert!(b.corners().iter().all(|c| c.1 > -1e-9));
        }
        assert!(energy(&b) < start);
        assert!(b.vel.1.abs() < 0.2, "still bouncing: {}", b.vel.1);
    }
    println!("largest energy rise: {worst}");
    // Lifting a sunk box out of the floor adds a little.
    assert!(worst < 0.5, "{worst}");
}
