//! Map data layer: coordinates, what's on the map, and shared state.
//! No rendering here and no ROS code. See `components::map` for the UI.

mod calibration;
mod field;
mod geo;
mod grid;
mod guidance;
#[cfg(debug_assertions)]
mod mock;
mod model;
mod state;
mod viewport;

pub use calibration::Calibration;
pub use field::{
    Field, FieldBounds, FieldPoint, FIELD_LENGTH_M, FIELD_WIDTH_M, MIN_CALIBRATION_WALK_M,
};
pub use geo::{GeoPoint, ScreenPoint};
pub use grid::grid;
pub use guidance::Instruction;
#[cfg(debug_assertions)]
pub use mock::use_mock_feed;
pub use model::{DroneId, Mine, MineId, MineStatus};
pub use state::{provide_map_state, use_map_state};
pub use viewport::Viewport;
