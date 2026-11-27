# Newton

Newton is a small 3D rigid body physics library for Rust. It supports dynamic and static boxes and spheres, static planes, gravity, forces, impulses, torque, and collision response.

## Run the example

```sh
cargo run --example falling_sphere
```

The [falling sphere example](examples/falling_sphere.rs) creates a static ground plane and a dynamic sphere, advances the simulation for two seconds, and prints the sphere's height every half second.

## Use in a Rust project

Add Newton as a path dependency while working from this repository:

```toml
[dependencies]
newton = { path = "../newton" }
```

Then create a world, add bodies, start it, and call `world_loop` with elapsed time in seconds:

```rust
use newton::{
    create_sphere_rigid_body_3d, get_rigid_body_3d, init_world,
    rigid_body_3d_position, start_world, world_loop, RigidBodyType3D, Vec3,
};

let mut world = init_world();
let ball = create_sphere_rigid_body_3d(
    &mut world, RigidBodyType3D::Dynamic, Vec3::new(0.0, 5.0, 0.0), 0.5, 1.0,
);
start_world(&mut world);
world_loop(&mut world, 1.0 / 60.0);
let position = rigid_body_3d_position(get_rigid_body_3d(&world, ball).unwrap());
println!("Ball position: {position:?}");
```

`world_loop` uses a fixed internal step of 1/120 second and accumulates smaller frame times. The default gravity is `(0, -9.81, 0)`; change it with `set_world_gravity`. Body creation functions return indices for later lookup or force application. Removing a body shifts the indices of bodies after it.

## Available bodies and controls

- `create_box_rigid_body_3d`, `create_sphere_rigid_body_3d`: create static or dynamic bodies.
- `create_plane_rigid_body_3d`: create a static plane from a normal and signed distance.
- `apply_force_to_rigid_body_3d`, `apply_force_at_point_to_rigid_body_3d`, `apply_torque_to_rigid_body_3d`, `apply_impulse_to_rigid_body_3d`: affect dynamic bodies.
- `get_rigid_body_3d` and `World::get_rigid_body_3d_mut`: inspect bodies or set velocity, friction, and bounciness.
- `World::collisions`: inspect contacts from the latest physics step.
- `stop_world`, `start_world`, `destroy_world`: control or clear the simulation.

The library reexports `Vec3`, `Quat`, and `Mat3` from `glam` for positions, rotations, and other 3D values.

## License

MIT. See [LICENSE](LICENSE).
