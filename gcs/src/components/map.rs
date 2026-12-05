//! Map renderer and its side panel. Reads `crate::map` state; never writes mission
//! data (calibration aside).
//!
//! Layout-critical styles are inline rather than Tailwind classes, so the map
//! renders correctly even if `assets/tailwind.css` hasn't been regenerated.

mod gestures;
mod grid_layer;
mod map_view;
mod marker_layer;
mod path_layer;
mod side_panel;

pub use map_view::MapView;
pub use side_panel::MapSidePanel;

use crate::map::{MineStatus, ScreenPoint};

/// Shared by the SVG layers: cover the map, draw past the edges, ignore the mouse
/// (so pointer coordinates are always relative to the gesture surface).
const LAYER_STYLE: &str = "position: absolute; inset: 0; width: 100%; height: 100%; overflow: visible; pointer-events: none;";

const DRONE_COLOR: &str = "#0f172a";
const DRONE_STALE_COLOR: &str = "#a1a1aa";

fn mine_color(status: MineStatus) -> &'static str {
    match status {
        MineStatus::NeedsCheck => "#f59e0b", // amber
        MineStatus::Confirmed => "#ef4444",  // red
    }
}

/// SVG `points` for a diamond (square on its corner) of half-diagonal `r` around `c`.
fn diamond(c: ScreenPoint, r: f64) -> String {
    format!(
        "{:.1},{:.1} {:.1},{:.1} {:.1},{:.1} {:.1},{:.1}",
        c.x,
        c.y - r,
        c.x + r,
        c.y,
        c.x,
        c.y + r,
        c.x - r,
        c.y
    )
}
