//! Field coordinates <-> screen pixels. The map is flat (field metres), with the field
//! upright: field x to the right, field y up.

use super::{FieldBounds, FieldPoint, ScreenPoint};

/// What part of the field is on screen. Zoom is log2(pixels per metre) and may be
/// fractional (pinch / wheel): zoom 0 = 1 px/m, zoom 3 = 8 px/m.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Viewport {
    pub center: FieldPoint,
    pub zoom: f64,
    pub width: f64,
    pub height: f64,
    min_zoom: f64,
    max_zoom: f64,
}

impl Viewport {
    pub fn new(center: FieldPoint, zoom: f64, min_zoom: f64, max_zoom: f64) -> Self {
        Self {
            center,
            zoom: zoom.clamp(min_zoom, max_zoom),
            width: 0.0,
            height: 0.0,
            min_zoom,
            max_zoom,
        }
    }

    pub fn resize(&mut self, width: f64, height: f64) {
        self.width = width;
        self.height = height;
    }

    fn px_per_m(&self) -> f64 {
        self.zoom.exp2()
    }

    pub fn meters_per_pixel(&self) -> f64 {
        1.0 / self.px_per_m()
    }

    pub fn project(&self, point: FieldPoint) -> ScreenPoint {
        let scale = self.px_per_m();
        ScreenPoint::new(
            self.width / 2.0 + (point.x - self.center.x) * scale,
            // Screen y grows downward; field y grows upward.
            self.height / 2.0 - (point.y - self.center.y) * scale,
        )
    }

    pub fn unproject(&self, point: ScreenPoint) -> FieldPoint {
        let scale = self.px_per_m();
        FieldPoint::new(
            self.center.x + (point.x - self.width / 2.0) / scale,
            self.center.y - (point.y - self.height / 2.0) / scale,
        )
    }

    pub fn contains(&self, point: ScreenPoint, margin: f64) -> bool {
        (-margin..=self.width + margin).contains(&point.x)
            && (-margin..=self.height + margin).contains(&point.y)
    }

    /// Moves the map content by `delta` screen pixels (drag direction).
    pub fn pan_by(&mut self, delta: ScreenPoint) {
        let scale = self.px_per_m();
        self.center.x -= delta.x / scale;
        self.center.y += delta.y / scale;
    }

    /// Changes zoom while keeping the field point under `anchor` fixed on screen.
    pub fn zoom_at(&mut self, anchor: ScreenPoint, zoom: f64) {
        let anchored = self.unproject(anchor);
        self.zoom = zoom.clamp(self.min_zoom, self.max_zoom);
        let scale = self.px_per_m();
        self.center = FieldPoint::new(
            anchored.x - (anchor.x - self.width / 2.0) / scale,
            anchored.y + (anchor.y - self.height / 2.0) / scale,
        );
    }

    pub fn zoom_by(&mut self, delta: f64) {
        let middle = ScreenPoint::new(self.width / 2.0, self.height / 2.0);
        self.zoom_at(middle, self.zoom + delta);
    }

    /// Centers and zooms so `bounds` fits on screen with `padding_px` on every side.
    /// Returns false (and does nothing) while the viewport has no size yet.
    pub fn fit_bounds(&mut self, bounds: FieldBounds, padding_px: f64) -> bool {
        if self.width <= 0.0 || self.height <= 0.0 {
            return false;
        }
        let room_x = (self.width - 2.0 * padding_px).max(1.0);
        let room_y = (self.height - 2.0 * padding_px).max(1.0);
        // A single point gives infinity, which the clamp turns into max zoom.
        let scale = (room_x / bounds.width()).min(room_y / bounds.height());
        self.zoom = scale.log2().clamp(self.min_zoom, self.max_zoom);
        self.center = bounds.center();
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn assert_close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-6, "{a} != {b}");
    }

    fn viewport() -> Viewport {
        let mut viewport = Viewport::new(FieldPoint::new(40.0, 0.0), 3.0, -2.0, 6.0);
        viewport.resize(800.0, 600.0);
        viewport
    }

    #[test]
    fn center_is_middle_of_screen_and_y_is_up() {
        let viewport = viewport();
        let center = viewport.project(FieldPoint::new(40.0, 0.0));
        assert_close(center.x, 400.0);
        assert_close(center.y, 300.0);
        // 1 m right and 1 m up at zoom 3 (8 px/m).
        let p = viewport.project(FieldPoint::new(41.0, 1.0));
        assert_close(p.x, 408.0);
        assert_close(p.y, 292.0);
    }

    #[test]
    fn unproject_inverts_project() {
        let viewport = viewport();
        let point = FieldPoint::new(12.5, -7.25);
        let back = viewport.unproject(viewport.project(point));
        assert_close(back.x, point.x);
        assert_close(back.y, point.y);
    }

    #[test]
    fn zoom_at_keeps_anchor_fixed() {
        let mut viewport = viewport();
        let anchor = ScreenPoint::new(100.0, 450.0);
        let before = viewport.unproject(anchor);
        viewport.zoom_at(anchor, 4.4);
        let after = viewport.project(before);
        assert_close(after.x, anchor.x);
        assert_close(after.y, anchor.y);
    }

    #[test]
    fn pan_moves_content_with_drag() {
        let mut viewport = viewport();
        let point = FieldPoint::new(40.0, 0.0);
        viewport.pan_by(ScreenPoint::new(30.0, -20.0));
        let moved = viewport.project(point);
        assert_close(moved.x, 430.0);
        assert_close(moved.y, 280.0);
    }

    #[test]
    fn fit_bounds_shows_all_corners_snugly() {
        let mut viewport = viewport();
        let bounds = FieldBounds {
            min: FieldPoint::new(0.0, -15.0),
            max: FieldPoint::new(91.0, 15.0),
        };
        assert!(viewport.fit_bounds(bounds, 20.0));
        let (a, b) = (viewport.project(bounds.min), viewport.project(bounds.max));
        for corner in [a, b] {
            assert!(
                viewport.contains(corner, -19.9),
                "{corner:?} outside padding"
            );
        }
        // The wide field is limited by width: it spans the padded width exactly.
        assert_close(b.x - a.x, 800.0 - 40.0);
    }

    #[test]
    fn fit_bounds_waits_for_size_and_clamps_points() {
        let mut viewport = Viewport::new(FieldPoint::default(), 0.0, -2.0, 6.0);
        let point = FieldBounds {
            min: FieldPoint::default(),
            max: FieldPoint::default(),
        };
        assert!(!viewport.fit_bounds(point, 0.0));
        viewport.resize(800.0, 600.0);
        assert!(viewport.fit_bounds(point, 0.0));
        assert_eq!(viewport.zoom, 6.0);
    }
}
