#![feature(portable_simd)]

pub mod renderer;

pub use simd_gamedeve_math_lib::*;
pub use renderer::init::App as Renderer;
pub use renderer::init::init;
pub use renderer::init::run;
pub use renderer::models::Modelx32 as Models;
pub use sdl3;

pub use sdl3::{
    EventPump, Sdl, VideoSubsystem,
    event::{Event, WindowEvent},
    keyboard::{Keycode, Scancode},
    mouse::{MouseButton, MouseState, MouseWheelDirection},
    video::Window,
};
