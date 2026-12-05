//! The minefield and its coordinates.
//!
//! The real field can lie at any angle, so the map doesn't draw north-up. Everything is
//! converted to *field coordinates* (metres) before drawing, and the field always shows
//! as an upright rectangle with the goal on the right:
//!
//! - `x`: along the field, from the start edge (0) to the goal edge ([`FIELD_LENGTH_M`]).
//! - `y`: across the field, positive to the left when facing the goal, so it points up
//!   on screen. The field's centre line is `y = 0`.

use super::GeoPoint;

/// 300 ft. The field size is fixed; only its position and direction are calibrated.
pub const FIELD_LENGTH_M: f64 = 91.44;
/// 100 ft.
pub const FIELD_WIDTH_M: f64 = 30.48;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FieldPoint {
    pub x: f64,
    pub y: f64,
}

impl FieldPoint {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn distance(self, other: FieldPoint) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }
}

/// An axis-aligned box in field coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FieldBounds {
    pub min: FieldPoint,
    pub max: FieldPoint,
}

impl FieldBounds {
    pub fn width(&self) -> f64 {
        self.max.x - self.min.x
    }

    pub fn height(&self) -> f64 {
        self.max.y - self.min.y
    }

    pub fn center(&self) -> FieldPoint {
        FieldPoint::new(
            (self.min.x + self.max.x) / 2.0,
            (self.min.y + self.max.y) / 2.0,
        )
    }
}

/// Where the field is on the ground: converts GPS <-> field coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Field {
    /// Middle of the start edge: field (0, 0).
    origin: GeoPoint,
    /// Unit vector from the start edge toward the goal, as (north, east).
    north: f64,
    east: f64,
}

impl Field {
    /// The field from a two-step calibration: `start` is the middle of the start edge,
    /// `toward` is a point straight down the field from it. `None` if the two points
    /// are too close together to give a reliable direction.
    pub fn from_walk(start: GeoPoint, toward: GeoPoint) -> Option<Self> {
        let (north, east) = toward.local_m(start);
        let walked = north.hypot(east);
        (walked >= MIN_CALIBRATION_WALK_M).then(|| Self {
            origin: start,
            north: north / walked,
            east: east / walked,
        })
    }

    /// The whole field, in field coordinates.
    pub fn bounds() -> FieldBounds {
        FieldBounds {
            min: FieldPoint::new(0.0, -FIELD_WIDTH_M / 2.0),
            max: FieldPoint::new(FIELD_LENGTH_M, FIELD_WIDTH_M / 2.0),
        }
    }

    pub fn to_field(self, point: GeoPoint) -> FieldPoint {
        let (north, east) = point.local_m(self.origin);
        // Project onto the goal direction and onto "left of it", which is (east, -north)
        // rotated: heading north, left is west.
        FieldPoint::new(
            north * self.north + east * self.east,
            north * self.east - east * self.north,
        )
    }

    pub fn to_geo(self, point: FieldPoint) -> GeoPoint {
        let north = point.x * self.north + point.y * self.east;
        let east = point.x * self.east - point.y * self.north;
        self.origin.offset_m(north, east)
    }
}

/// Shorter walks make the direction too sensitive to GPS noise.
pub const MIN_CALIBRATION_WALK_M: f64 = 5.0;

impl Default for Field {
    /// Placeholder until calibrated: a field at Penn running west to east.
    fn default() -> Self {
        Self {
            origin: GeoPoint::new(39.952205, -75.19373),
            north: 0.0,
            east: 1.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PENN: GeoPoint = GeoPoint::new(39.9522, -75.1932);

    fn assert_close(a: FieldPoint, b: FieldPoint) {
        assert!(a.distance(b) < 1e-6, "{a:?} != {b:?}");
    }

    #[test]
    fn walking_east_puts_the_goal_east_and_north_on_the_left() {
        let field = Field::from_walk(PENN, PENN.offset_m(0.0, 12.0)).unwrap();
        assert_close(
            field.to_field(PENN.offset_m(5.0, 30.0)),
            FieldPoint::new(30.0, 5.0),
        );
    }

    #[test]
    fn any_direction_round_trips() {
        for (north, east) in [(10.0, 0.0), (-7.0, 7.0), (3.0, -11.0), (-12.0, -1.0)] {
            let field = Field::from_walk(PENN, PENN.offset_m(north, east)).unwrap();
            let point = FieldPoint::new(FIELD_LENGTH_M, -FIELD_WIDTH_M / 2.0);
            assert_close(field.to_field(field.to_geo(point)), point);
            // The far end really is a field-length away from the start.
            let far = field.to_geo(FieldPoint::new(FIELD_LENGTH_M, 0.0));
            assert!((PENN.distance_m(far) - FIELD_LENGTH_M).abs() < 0.05);
        }
    }

    #[test]
    fn the_walk_lies_on_the_centre_line() {
        let toward = PENN.offset_m(8.0, 9.0);
        let field = Field::from_walk(PENN, toward).unwrap();
        let point = field.to_field(toward);
        assert!(point.y.abs() < 1e-6 && point.x > 0.0);
    }

    #[test]
    fn short_walk_is_rejected() {
        assert_eq!(Field::from_walk(PENN, PENN.offset_m(2.0, 2.0)), None);
    }
}
