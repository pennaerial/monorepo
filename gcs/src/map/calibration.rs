//! Two-step field calibration, driven by the Calibrate button:
//!
//! 1. Stand in the middle of the start edge, facing down the field. Press Calibrate.
//! 2. Walk 10-15 m straight toward the far end. Press Set direction.
//!
//! The field is placed from those two GPS fixes of the person. No compass needed.

use super::state::MapState;
use super::{Field, GeoPoint, MIN_CALIBRATION_WALK_M};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Calibration {
    /// Showing the placeholder field.
    #[default]
    Uncalibrated,
    /// Step 1 done; waiting for the person to walk down the field.
    Started {
        start: GeoPoint,
        was_calibrated: bool,
    },
    Calibrated,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CalibrationError {
    /// No GPS fix for the person yet.
    NoPosition,
    /// Didn't walk far enough from the start point to get a reliable direction.
    TooShort { walked_m: f64 },
}

impl std::fmt::Display for CalibrationError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoPosition => write!(f, "No GPS position for you yet."),
            Self::TooShort { walked_m } => write!(
                f,
                "Only {walked_m:.1} m from the start; walk at least {MIN_CALIBRATION_WALK_M:.0} m down the field."
            ),
        }
    }
}

impl MapState {
    /// The Calibrate / Set direction button. Uses the person's current position.
    pub fn press_calibrate(&mut self) -> Result<(), CalibrationError> {
        let here = self.person.ok_or(CalibrationError::NoPosition)?;
        match self.calibration {
            Calibration::Uncalibrated | Calibration::Calibrated => {
                self.calibration = Calibration::Started {
                    start: here,
                    was_calibrated: self.calibration == Calibration::Calibrated,
                };
            }
            Calibration::Started { start, .. } => {
                let field = Field::from_walk(start, here).ok_or(CalibrationError::TooShort {
                    walked_m: start.distance_m(here),
                })?;
                self.field = field;
                self.calibration = Calibration::Calibrated;
            }
        }
        Ok(())
    }

    /// Abandons step 1, keeping whatever field was there before.
    pub fn cancel_calibration(&mut self) {
        if let Calibration::Started { was_calibrated, .. } = self.calibration {
            self.calibration = if was_calibrated {
                Calibration::Calibrated
            } else {
                Calibration::Uncalibrated
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::FieldPoint;

    const PENN: GeoPoint = GeoPoint::new(39.9522, -75.1932);

    fn at(person: GeoPoint, state: &mut MapState) {
        state.person = Some(person);
    }

    #[test]
    fn two_presses_place_the_field_along_the_walk() {
        let mut state = MapState::default();
        at(PENN, &mut state);
        state.press_calibrate().unwrap();
        assert!(matches!(state.calibration, Calibration::Started { .. }));

        // Walk 12 m north: the goal is north, so a point 50 m north is 50 m along.
        at(PENN.offset_m(12.0, 0.0), &mut state);
        state.press_calibrate().unwrap();
        assert_eq!(state.calibration, Calibration::Calibrated);
        let point = state.field.to_field(PENN.offset_m(50.0, 0.0));
        assert!(point.distance(FieldPoint::new(50.0, 0.0)) < 1e-6);
    }

    #[test]
    fn short_walk_keeps_waiting() {
        let mut state = MapState::default();
        let placeholder = state.field;
        at(PENN, &mut state);
        state.press_calibrate().unwrap();
        at(PENN.offset_m(2.0, 0.0), &mut state);
        let err = state.press_calibrate().unwrap_err();
        assert!(matches!(err, CalibrationError::TooShort { .. }));
        assert!(matches!(state.calibration, Calibration::Started { .. }));
        assert_eq!(state.field, placeholder);
    }

    #[test]
    fn needs_a_position() {
        let mut state = MapState::default();
        assert_eq!(state.press_calibrate(), Err(CalibrationError::NoPosition));
        assert_eq!(state.calibration, Calibration::Uncalibrated);
    }

    #[test]
    fn cancel_returns_to_previous_state() {
        let mut state = MapState::default();
        at(PENN, &mut state);
        state.press_calibrate().unwrap();
        state.cancel_calibration();
        assert_eq!(state.calibration, Calibration::Uncalibrated);

        state.press_calibrate().unwrap();
        at(PENN.offset_m(0.0, 10.0), &mut state);
        state.press_calibrate().unwrap();
        state.press_calibrate().unwrap(); // recalibrate: step 1 again
        state.cancel_calibration();
        assert_eq!(state.calibration, Calibration::Calibrated);
    }
}
