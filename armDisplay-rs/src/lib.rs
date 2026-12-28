//! armDisplay-rs — Rust rewrite of the Tech Priest arm display for Raspberry Pi Zero 2 W.
//!
//! M0 scaffold: config parsing only. Display pipeline (M1), touch input (M2),
//! BLE controller (M3) land in later milestones. See ../armDisplay/RUST_REWRITE_PLAN.md.

pub mod ble;
pub mod config;
pub mod display;
pub mod effects;
pub mod input;