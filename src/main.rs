#![feature(portable_simd)]

use crate::renderer::init::run;

mod renderer;
fn main() {
    println!("Run the falling sphere example with: cargo run --example falling_sphere");
    run();
}
