#![no_std]

pub mod config;
pub mod encoder;
pub mod filter;
pub mod logging;
pub mod step_generation;

pub type StateVector = [f32; 4];
pub type GainMatrix = [f32; 4];
