//! Metric grid: square cells of a round size (1 m, 2 m, 5 m, 10 m, ...) anchored to a point.
//! The cell size grows as you zoom out so squares never get too small to read.

use super::{FieldPoint, ScreenPoint, Viewport};

/// Candidate cell sizes, smallest first.
const NICE_SPACINGS_M: [f64; 12] = [
    0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0, 2000.0,
];
/// Safety cap; with sensible zoom limits you never get close.
const MAX_LINES: usize = 400;

/// Grid lines to draw, already in screen coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct Grid {
    /// Side length of one square, in metres.
    pub spacing_m: f64,
    pub lines: Vec<(ScreenPoint, ScreenPoint)>,
}

/// Lines for the part of the grid that's on screen. `anchor` sits on a grid corner,
/// so the squares stay put relative to the field while you pan.
pub fn grid(viewport: &Viewport, anchor: FieldPoint, min_cell_px: f64) -> Grid {
    let meters_per_px = viewport.meters_per_pixel();
    let spacing_m = NICE_SPACINGS_M
        .into_iter()
        .find(|spacing| spacing / meters_per_px >= min_cell_px)
        .unwrap_or(NICE_SPACINGS_M[NICE_SPACINGS_M.len() - 1]);

    // The screen's extent in field metres. The map isn't rotated, so two corners do.
    let top_left = viewport.unproject(ScreenPoint::new(0.0, 0.0));
    let bottom_right = viewport.unproject(ScreenPoint::new(viewport.width, viewport.height));
    let (x_min, x_max) = (top_left.x, bottom_right.x);
    let (y_min, y_max) = (bottom_right.y, top_left.y);

    // Grid line indices on screen along one axis, relative to the anchor.
    let indices = |min: f64, max: f64, anchor: f64| {
        let first = ((min - anchor) / spacing_m).ceil() as i64;
        let last = ((max - anchor) / spacing_m).floor() as i64;
        first..=last
    };
    let columns = indices(x_min, x_max, anchor.x);
    let rows = indices(y_min, y_max, anchor.y);
    if columns.clone().count() + rows.clone().count() > MAX_LINES {
        return Grid {
            spacing_m,
            lines: Vec::new(),
        };
    }

    let project = |x: f64, y: f64| viewport.project(FieldPoint::new(x, y));
    let vertical = columns.map(|i| {
        let x = anchor.x + i as f64 * spacing_m;
        (project(x, y_min), project(x, y_max))
    });
    let horizontal = rows.map(|i| {
        let y = anchor.y + i as f64 * spacing_m;
        (project(x_min, y), project(x_max, y))
    });
    Grid {
        spacing_m,
        lines: vertical.chain(horizontal).collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ANCHOR: FieldPoint = FieldPoint::new(0.0, -15.24);

    fn viewport(zoom: f64) -> Viewport {
        let mut viewport = Viewport::new(FieldPoint::new(40.0, 0.0), zoom, -4.0, 8.0);
        viewport.resize(800.0, 600.0);
        viewport
    }

    #[test]
    fn cells_are_big_enough_but_not_huge() {
        for zoom in [-1.5, 0.0, 2.3, 4.0, 6.0] {
            let viewport = viewport(zoom);
            let grid = grid(&viewport, ANCHOR, 40.0);
            let cell_px = grid.spacing_m / viewport.meters_per_pixel();
            // Each step in the 1-2-5 series is at most 2.5x the last.
            assert!(
                (40.0..=100.0).contains(&cell_px),
                "{cell_px}px at zoom {zoom}"
            );
        }
    }

    #[test]
    fn lines_cover_the_screen() {
        let viewport = viewport(3.0);
        let grid = grid(&viewport, ANCHOR, 40.0);
        let cell_px = grid.spacing_m / viewport.meters_per_pixel();
        let xs: Vec<f64> = grid
            .lines
            .iter()
            .filter(|(a, b)| (a.x - b.x).abs() < 1e-6) // vertical lines
            .map(|(a, _)| a.x)
            .collect();
        let min = xs.iter().cloned().fold(f64::INFINITY, f64::min);
        let max = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
        assert!(min <= cell_px && max >= 800.0 - cell_px);
    }

    #[test]
    fn anchor_is_on_a_grid_corner() {
        let viewport = viewport(3.0);
        let anchor = viewport.project(ANCHOR);
        let grid = grid(&viewport, ANCHOR, 40.0);
        assert!(grid
            .lines
            .iter()
            .any(|(a, b)| (a.x - anchor.x).abs() < 1e-6 && (b.x - anchor.x).abs() < 1e-6));
        assert!(grid
            .lines
            .iter()
            .any(|(a, b)| (a.y - anchor.y).abs() < 1e-6 && (b.y - anchor.y).abs() < 1e-6));
    }
}
