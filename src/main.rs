use rigid_body::RigidBody;

fn main() {
    let mut body = RigidBody::new(5.0, 10.0, 2.0, 1.0, 5.0);
    body.angle = 0.3;
    body.ang_vel = 2.0;

    for step in 0..300 {
        body.step(0.01);
        if step % 50 == 0 {
            let t = step as f64 * 0.01;
            println!(
                "t={t:.2}s  pos=({:.2},{:.2}) angle={:.2}° ang_vel={:.3}",
                body.pos.0,
                body.pos.1,
                body.angle.to_degrees(),
                body.ang_vel
            );
        }
    }
    println!("Rigid body simulation complete.");
}
