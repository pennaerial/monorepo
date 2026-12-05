use dioxus::prelude::*;

use super::model::{DroneStore, MineStore};
use super::{Calibration, Field, GeoPoint, FIELD_LENGTH_M};

/// Everything the map draws. ROS handlers (and the planner) write it; map layers read it.
/// Positions are GPS; layers convert them with `field` before drawing.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MapState {
    /// Where the field is. A placeholder until calibrated.
    pub field: Field,
    pub calibration: Calibration,
    /// Mines reported by the drones.
    pub mines: MineStore,
    /// Drones by id, at their last reported positions.
    pub drones: DroneStore,
    /// The person on the ground (operator's GPS). The map's "you are here".
    pub person: Option<GeoPoint>,
    /// Planned route from the person across the field to the goal edge, around the mines.
    /// Produced by the planner; the map only draws it. Empty = no plan yet.
    pub route: Vec<GeoPoint>,
}

/// Sync so ROS subscription callbacks (tokio tasks) can write to it directly.
pub type MapStateSignal = SyncSignal<MapState>;

/// Call once in `App`.
pub fn provide_map_state() -> MapStateSignal {
    let state = use_signal_sync(MapState::default);
    use_context_provider(|| state)
}

pub fn use_map_state() -> MapStateSignal {
    use_context::<MapStateSignal>()
}

impl MapState {
    /// How far the person still has to go, in metres: along the planned route if there
    /// is one, otherwise straight to the goal edge. `None` without a GPS fix.
    pub fn distance_to_goal_m(&self) -> Option<f64> {
        let person = self.person?;
        if self.route.len() >= 2 {
            return Some(
                self.route
                    .windows(2)
                    .map(|leg| leg[0].distance_m(leg[1]))
                    .sum(),
            );
        }
        Some((FIELD_LENGTH_M - self.field.to_field(person).x).max(0.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::FieldPoint;

    #[test]
    fn distance_without_route_is_straight_to_the_goal_edge() {
        let mut state = MapState::default();
        assert_eq!(state.distance_to_goal_m(), None);
        state.person = Some(state.field.to_geo(FieldPoint::new(30.0, 5.0)));
        let distance = state.distance_to_goal_m().unwrap();
        assert!((distance - (FIELD_LENGTH_M - 30.0)).abs() < 1e-3);
    }

    #[test]
    fn distance_with_route_follows_the_route() {
        let mut state = MapState::default();
        let field = state.field;
        state.person = Some(field.to_geo(FieldPoint::new(0.0, 0.0)));
        state.route = [(0.0, 0.0), (30.0, 40.0), (60.0, 0.0)]
            .map(|(x, y)| field.to_geo(FieldPoint::new(x, y)))
            .to_vec();
        // Two 3-4-5 legs of 50 m each.
        assert!((state.distance_to_goal_m().unwrap() - 100.0).abs() < 1e-3);
    }

    #[test]
    fn past_the_goal_edge_is_zero() {
        let mut state = MapState::default();
        state.person = Some(
            state
                .field
                .to_geo(FieldPoint::new(FIELD_LENGTH_M + 2.0, 0.0)),
        );
        assert_eq!(state.distance_to_goal_m(), Some(0.0));
    }
}
