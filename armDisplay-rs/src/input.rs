//! Touch input — lands in M2.
//!
//! Planned (plan §4): evdev grab on the touchscreen device, hit-test against the
//! four button rectangles (y_start = 0.85·h, height = 0.15·h, width = w/7),
//! 50 ms debounce, press → BLE broadcast + visual pressed-state.