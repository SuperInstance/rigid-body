## 0.2.1

- Licence: MIT, everywhere and only MIT.
- Visitor-facing README: install, latest release, version history.

# Changelog

## 0.2.0

Fixed:
- The crate was a program only. `RigidBody` and `Vec2`, which the README describes, can now be used as a library.
- Two corners in the floor lifted the box twice, above the floor.
- Corners were handled one after another, so a box landing flat started to spin.
- Damping was per step, so the motion depended on the time step.

Changed:
- `RigidBody::new` gives a level box at rest. The demo sets its own start angle and spin.

Added:
- `restitution` and `angular_damping` fields.
