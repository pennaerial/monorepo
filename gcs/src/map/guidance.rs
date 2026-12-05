//! Turn-by-turn guidance for the person, from the planned route.
//!
//! Assumes the person faces the goal (down the field, +x). Directions are relative to
//! that: "left" is toward +y. Nothing reports the person's real heading yet.

use super::state::MapState;
use super::{FieldPoint, FIELD_LENGTH_M};

/// Waypoints closer than this count as reached; guidance moves on to the next one.
const REACHED_M: f64 = 0.5;
/// Within this many degrees of straight ahead counts as "go forward".
const STRAIGHT_DEG: f64 = 15.0;
/// Up to this many degrees is a gentle "bear", beyond it a "turn".
const BEAR_DEG: f64 = 60.0;
/// Beyond this many degrees the waypoint is behind.
const BEHIND_DEG: f64 = 135.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Instruction {
    GoForward,
    BearLeft,
    BearRight,
    TurnLeft,
    TurnRight,
    GoBack,
    /// At or past the goal edge.
    Arrived,
}

impl Instruction {
    pub fn text(self) -> &'static str {
        match self {
            Self::GoForward => "Go forward",
            Self::BearLeft => "Bear left",
            Self::BearRight => "Bear right",
            Self::TurnLeft => "Turn left",
            Self::TurnRight => "Turn right",
            Self::GoBack => "Go back",
            Self::Arrived => "At the goal",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Guidance {
    pub instruction: Instruction,
    /// Direction to the next waypoint, degrees from straight ahead; positive is left.
    pub angle_deg: f64,
    /// Distance to the next waypoint (or the goal edge), in metres.
    pub distance_m: f64,
    /// Turn points after the next one, before the goal edge.
    pub turns_after: usize,
}

impl MapState {
    /// What the person should do next. `None` without a GPS fix.
    pub fn guidance(&self) -> Option<Guidance> {
        let here = self.field.to_field(self.person?);
        if here.x >= FIELD_LENGTH_M {
            return Some(Guidance {
                instruction: Instruction::Arrived,
                angle_deg: 0.0,
                distance_m: 0.0,
                turns_after: 0,
            });
        }

        // The next route point not yet reached; with no route, straight to the goal edge.
        let route: Vec<FieldPoint> = self.route.iter().map(|p| self.field.to_field(*p)).collect();
        let next = route.iter().position(|p| p.distance(here) > REACHED_M);
        let (target, turns_after) = match next {
            Some(i) => (route[i], route.len() - i - 1),
            None => (FieldPoint::new(FIELD_LENGTH_M, here.y), 0),
        };

        let (ahead, left) = (target.x - here.x, target.y - here.y);
        let angle_deg = left.atan2(ahead).to_degrees();
        let off = angle_deg.abs();
        let instruction = if off <= STRAIGHT_DEG {
            Instruction::GoForward
        } else if off > BEHIND_DEG {
            Instruction::GoBack
        } else {
            match (angle_deg > 0.0, off <= BEAR_DEG) {
                (true, true) => Instruction::BearLeft,
                (false, true) => Instruction::BearRight,
                (true, false) => Instruction::TurnLeft,
                (false, false) => Instruction::TurnRight,
            }
        };
        Some(Guidance {
            instruction,
            angle_deg,
            distance_m: ahead.hypot(left),
            turns_after,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn state(person: (f64, f64), route: &[(f64, f64)]) -> MapState {
        let mut state = MapState::default();
        let field = state.field;
        state.person = Some(field.to_geo(FieldPoint::new(person.0, person.1)));
        state.route = route
            .iter()
            .map(|&(x, y)| field.to_geo(FieldPoint::new(x, y)))
            .collect();
        state
    }

    fn instruction(person: (f64, f64), route: &[(f64, f64)]) -> Instruction {
        state(person, route).guidance().unwrap().instruction
    }

    #[test]
    fn needs_a_position() {
        assert_eq!(MapState::default().guidance(), None);
    }

    #[test]
    fn no_route_means_straight_to_the_goal_edge() {
        let guidance = state((30.0, 4.0), &[]).guidance().unwrap();
        assert_eq!(guidance.instruction, Instruction::GoForward);
        assert!((guidance.distance_m - (FIELD_LENGTH_M - 30.0)).abs() < 1e-3);
    }

    #[test]
    fn left_is_positive_y_when_facing_the_goal() {
        // Route starts at the person; the first leg goes ahead and well to the left.
        let route = [(10.0, 0.0), (12.0, 6.0), (FIELD_LENGTH_M, 6.0)];
        let guidance = state((10.0, 0.0), &route).guidance().unwrap();
        assert_eq!(guidance.instruction, Instruction::TurnLeft);
        assert!(guidance.angle_deg > 0.0);
        assert_eq!(guidance.turns_after, 1);
        assert!((guidance.distance_m - 40f64.sqrt()).abs() < 1e-3);
    }

    #[test]
    fn angles_pick_the_right_words() {
        let go = |x: f64, y: f64| instruction((0.0, 0.0), &[(0.0, 0.0), (x, y)]);
        assert_eq!(go(10.0, 1.0), Instruction::GoForward);
        assert_eq!(go(10.0, -5.0), Instruction::BearRight);
        assert_eq!(go(10.0, 5.0), Instruction::BearLeft);
        assert_eq!(go(1.0, -10.0), Instruction::TurnRight);
        assert_eq!(go(-10.0, 1.0), Instruction::GoBack);
    }

    #[test]
    fn reached_waypoints_are_skipped() {
        let route = [(10.0, 0.0), (10.3, 0.0), (20.0, 0.0)];
        let guidance = state((10.0, 0.0), &route).guidance().unwrap();
        assert!((guidance.distance_m - 10.0).abs() < 1e-3);
        assert_eq!(guidance.turns_after, 0);
    }

    #[test]
    fn past_the_goal_edge_is_arrived() {
        assert_eq!(
            instruction((FIELD_LENGTH_M + 1.0, 0.0), &[]),
            Instruction::Arrived
        );
    }
}
