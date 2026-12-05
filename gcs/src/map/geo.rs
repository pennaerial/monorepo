//! GPS positions (with metre offsets between them) and screen pixels.
//! See `field` for converting GPS into the coordinates the map draws in.

use std::ops::{Add, Sub};

const EARTH_RADIUS_M: f64 = 6_371_008.8;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeoPoint {
    pub lat: f64,
    pub lon: f64,
}

impl GeoPoint {
    pub const fn new(lat: f64, lon: f64) -> Self {
        Self { lat, lon }
    }

    /// Great-circle distance in metres (haversine).
    pub fn distance_m(self, other: GeoPoint) -> f64 {
        let (lat1, lat2) = (self.lat.to_radians(), other.lat.to_radians());
        let dlat = lat2 - lat1;
        let dlon = (other.lon - self.lon).to_radians();
        let a = (dlat / 2.0).sin().powi(2) + lat1.cos() * lat2.cos() * (dlon / 2.0).sin().powi(2);
        2.0 * EARTH_RADIUS_M * a.sqrt().asin()
    }

    /// Point offset by metres north/east. Accurate over field-sized distances.
    pub fn offset_m(self, north_m: f64, east_m: f64) -> GeoPoint {
        let dlat = (north_m / EARTH_RADIUS_M).to_degrees();
        let dlon = (east_m / (EARTH_RADIUS_M * self.lat.to_radians().cos())).to_degrees();
        GeoPoint::new(self.lat + dlat, self.lon + dlon)
    }

    /// Inverse of `offset_m`: how far `self` is (north, east) of `origin`, in metres.
    pub fn local_m(self, origin: GeoPoint) -> (f64, f64) {
        let north = (self.lat - origin.lat).to_radians() * EARTH_RADIUS_M;
        let east =
            (self.lon - origin.lon).to_radians() * EARTH_RADIUS_M * origin.lat.to_radians().cos();
        (north, east)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ScreenPoint {
    pub x: f64,
    pub y: f64,
}

impl ScreenPoint {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    pub fn distance(self, other: ScreenPoint) -> f64 {
        (self.x - other.x).hypot(self.y - other.y)
    }

    pub fn midpoint(self, other: ScreenPoint) -> ScreenPoint {
        ScreenPoint::new((self.x + other.x) / 2.0, (self.y + other.y) / 2.0)
    }
}

impl Add for ScreenPoint {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        ScreenPoint::new(self.x + rhs.x, self.y + rhs.y)
    }
}

impl Sub for ScreenPoint {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        ScreenPoint::new(self.x - rhs.x, self.y - rhs.y)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const PENN: GeoPoint = GeoPoint::new(39.9522, -75.1932);

    fn assert_close(a: f64, b: f64, tolerance: f64) {
        assert!((a - b).abs() < tolerance, "{a} != {b}");
    }

    #[test]
    fn local_m_inverts_offset_m() {
        let (north, east) = PENN.offset_m(-12.5, 40.0).local_m(PENN);
        assert_close(north, -12.5, 1e-9);
        assert_close(east, 40.0, 1e-9);
    }

    #[test]
    fn offset_matches_distance() {
        assert_close(PENN.distance_m(PENN.offset_m(100.0, 0.0)), 100.0, 0.01);
        assert_close(PENN.distance_m(PENN.offset_m(0.0, 100.0)), 100.0, 0.01);
    }
}
