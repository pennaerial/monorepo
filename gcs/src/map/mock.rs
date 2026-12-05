//! Debug-only fake data so the map can be developed without ROS. Not in release builds.
//!
//! - Drone 1 flies a lawnmower survey over the field and reports mines.
//! - Drone 2 reports for a few seconds, then goes silent (to show a stale drone).
//! - A person starts just before the start edge and walks the long way to the goal edge.
//! - A placeholder "planner" re-plans the person's route around known mines every tick.
//!
//! Everything is laid out in field coordinates from the current `MapState::field`, so it
//! follows the field when you calibrate.

use std::time::Duration;

use dioxus::prelude::*;

use super::state::MapStateSignal;
use super::{DroneId, FieldPoint, Mine, MineId, MineStatus, FIELD_LENGTH_M, FIELD_WIDTH_M};

const TICK: Duration = Duration::from_millis(200);
const DRONE_M_PER_TICK: f64 = 1.0; // 5 m/s
const WALK_M_PER_TICK: f64 = 0.1; // 0.5 m/s, careful walking pace
const LANE_SPACING_M: f64 = 5.0;
const TICKS_PER_MINE: u32 = 30;
/// Drone 2 stops reporting after this many ticks (10 s).
const DRONE_2_SILENT_AFTER: u32 = 50;
/// How far the mock route keeps from a mine.
const CLEARANCE_M: f64 = 4.0;
/// Where the person starts each run: just before the start edge, a bit right of centre.
const START: FieldPoint = FieldPoint::new(-3.0, -FIELD_WIDTH_M * 0.2);

pub fn use_mock_feed(mut state: MapStateSignal) {
    use_future(move || async move {
        let survey = Survey::over_field();
        let mut tick = 0u32;
        let mut person = state.read().field.to_geo(START);
        loop {
            tokio::time::sleep(TICK).await;
            // The write lock is dropped at the end of each iteration, before the next await.
            let mut map = state.write();
            let field = map.field;
            let here = field.to_field(person);

            if here.x >= FIELD_LENGTH_M {
                // Reached the goal edge: start over (keeping the calibration).
                map.mines.clear();
                map.drones.clear();
                map.route.clear();
                tick = 0;
                person = field.to_geo(START);
                map.person = Some(person);
                continue;
            }

            // Drone 1: keep surveying and reporting mines; hover once the pattern is done.
            let flown = (f64::from(tick) * DRONE_M_PER_TICK).min(survey.length_m());
            let drone = survey.position(flown);
            map.drones.report(DroneId(1), field.to_geo(drone));
            if flown < survey.length_m() && tick.is_multiple_of(TICKS_PER_MINE) {
                let id = tick / TICKS_PER_MINE;
                let near =
                    FieldPoint::new(drone.x + jitter(id, 2) * 3.0, drone.y + jitter(id, 1) * 2.5);
                map.mines.upsert(Mine {
                    id: MineId(id),
                    position: field.to_geo(near),
                    status: MineStatus::NeedsCheck,
                });
                // The previous one has had its second pass by now.
                if let Some(previous) = id.checked_sub(1) {
                    map.mines
                        .set_status(MineId(previous), MineStatus::Confirmed);
                }
            }

            // Drone 2: parked near the start corner, then the link "drops".
            if tick < DRONE_2_SILENT_AFTER {
                let parked = FieldPoint::new(-6.0, FIELD_WIDTH_M / 2.0 + 4.0);
                map.drones.report(DroneId(2), field.to_geo(parked));
            }

            // Planner: route from where the person is now, then take one step along it.
            let mines: Vec<FieldPoint> = map
                .mines
                .iter()
                .map(|mine| field.to_field(mine.position))
                .collect();
            let route = plan_around(here, &mines);
            person = field.to_geo(step_toward(here, route[1], WALK_M_PER_TICK));

            map.person = Some(person);
            map.route = route.into_iter().map(|p| field.to_geo(p)).collect();
            tick += 1;
        }
    });
}

/// Placeholder planner, NOT a real one: straight across to the goal edge, with one
/// sidestep per nearby mine. It can still pass close to mines that are clustered
/// together. The real planner replaces this and just writes `MapState::route`.
fn plan_around(from: FieldPoint, mines: &[FieldPoint]) -> Vec<FieldPoint> {
    let goal = FieldPoint::new(FIELD_LENGTH_M, from.y);
    let mut detours: Vec<FieldPoint> = mines
        .iter()
        .filter(|mine| (from.x..goal.x).contains(&mine.x) && (mine.y - from.y).abs() < CLEARANCE_M)
        // Step to whichever side of the mine is closer to the straight line.
        .map(|mine| {
            let side = if mine.y >= from.y { -1.0 } else { 1.0 };
            FieldPoint::new(mine.x, mine.y + side * CLEARANCE_M)
        })
        // A sidestep onto where we already stand would stall the walk forever.
        .filter(|detour| detour.distance(from) > 0.5)
        .collect();
    detours.sort_by(|a, b| a.x.total_cmp(&b.x));

    std::iter::once(from)
        .chain(detours)
        .chain(std::iter::once(goal))
        .collect()
}

/// Moves up to `step_m` from `from` toward `to`, without overshooting.
fn step_toward(from: FieldPoint, to: FieldPoint, step_m: f64) -> FieldPoint {
    let distance = from.distance(to);
    if distance <= step_m {
        return to;
    }
    let t = step_m / distance;
    FieldPoint::new(from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t)
}

/// Deterministic pseudo-random number in [-1, 1) so mines don't sit in a perfect row.
fn jitter(id: u32, salt: u32) -> f64 {
    let hash = (id ^ salt.wrapping_mul(0x9E37_79B9))
        .wrapping_mul(0x85EB_CA6B)
        .rotate_left(13)
        .wrapping_mul(0xC2B2_AE35);
    f64::from(hash >> 8) / f64::from(1u32 << 24) * 2.0 - 1.0
}

/// Drone 1's back-and-forth lanes along the field's length, stepping across between them.
struct Survey {
    lane_count: u32,
}

impl Survey {
    fn over_field() -> Self {
        Self {
            lane_count: (FIELD_WIDTH_M / LANE_SPACING_M).floor() as u32 + 1,
        }
    }

    /// Distance flown from the first lane's start to the last lane's end.
    fn length_m(&self) -> f64 {
        f64::from(self.lane_count) * (FIELD_LENGTH_M + LANE_SPACING_M) - LANE_SPACING_M
    }

    /// Position after flying `distance_m` along the pattern.
    fn position(&self, distance_m: f64) -> FieldPoint {
        let lane_with_turn = FIELD_LENGTH_M + LANE_SPACING_M;
        let lane = (distance_m / lane_with_turn).floor();
        let along = distance_m % lane_with_turn;
        let forward = (lane as u32).is_multiple_of(2);
        let lane_y = -FIELD_WIDTH_M / 2.0 + lane * LANE_SPACING_M;

        if along < FIELD_LENGTH_M {
            let x = if forward {
                along
            } else {
                FIELD_LENGTH_M - along
            };
            FieldPoint::new(x, lane_y)
        } else {
            // Turning: step across to the next lane at the end we finished on.
            let x = if forward { FIELD_LENGTH_M } else { 0.0 };
            FieldPoint::new(x, lane_y + (along - FIELD_LENGTH_M))
        }
    }
}
