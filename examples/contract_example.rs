// Compile-verified copy of the CONTRACT.md example.
fn main() {
    use rigid_body::RigidBody;
    let mut body = RigidBody::new(0.0, 5.0, 1.0, 1.0, 2.0);
    for _ in 0..600 { body.step(1.0 / 60.0); }
    assert!(body.pos.1 >= 0.5 - 1e-9);
}
