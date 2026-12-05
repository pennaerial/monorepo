//! Mines and drones as ROS reports them. Plain Rust: ROS handlers fill this, layers read it.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use super::GeoPoint;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct MineId(pub u32);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MineStatus {
    /// Reported once; needs a second pass to confirm. A checked point that turns out not
    /// to be a mine is removed from the store rather than given a status.
    #[default]
    NeedsCheck,
    Confirmed,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Mine {
    pub id: MineId,
    pub position: GeoPoint,
    pub status: MineStatus,
}

/// Mines keyed by id, so repeated detections update in place instead of duplicating.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MineStore {
    mines: BTreeMap<MineId, Mine>,
}

impl MineStore {
    /// Inserts or replaces a mine, returning the previous value.
    pub fn upsert(&mut self, mine: Mine) -> Option<Mine> {
        self.mines.insert(mine.id, mine)
    }

    /// Returns false if the mine isn't known.
    pub fn set_status(&mut self, id: MineId, status: MineStatus) -> bool {
        self.mines
            .get_mut(&id)
            .map(|mine| mine.status = status)
            .is_some()
    }

    pub fn remove(&mut self, id: MineId) -> Option<Mine> {
        self.mines.remove(&id)
    }

    pub fn iter(&self) -> impl Iterator<Item = &Mine> {
        self.mines.values()
    }

    pub fn len(&self) -> usize {
        self.mines.len()
    }

    pub fn is_empty(&self) -> bool {
        self.mines.is_empty()
    }

    pub fn clear(&mut self) {
        self.mines.clear();
    }
}

/// A drone that hasn't reported for this long is shown greyed out.
pub const DRONE_STALE_AFTER: Duration = Duration::from_secs(3);

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DroneId(pub u32);

#[derive(Clone, Debug, PartialEq)]
pub struct Drone {
    pub id: DroneId,
    pub position: GeoPoint,
    /// When the drone last reported its position.
    pub last_seen: Instant,
}

impl Drone {
    pub fn is_stale(&self, now: Instant) -> bool {
        now.saturating_duration_since(self.last_seen) > DRONE_STALE_AFTER
    }
}

/// Drones keyed by id; each position report updates that drone in place.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DroneStore {
    drones: BTreeMap<DroneId, Drone>,
}

impl DroneStore {
    /// Records a position report received now. ROS handlers call this.
    pub fn report(&mut self, id: DroneId, position: GeoPoint) {
        self.drones.insert(
            id,
            Drone {
                id,
                position,
                last_seen: Instant::now(),
            },
        );
    }

    pub fn remove(&mut self, id: DroneId) -> Option<Drone> {
        self.drones.remove(&id)
    }

    pub fn iter(&self) -> impl Iterator<Item = &Drone> {
        self.drones.values()
    }

    pub fn clear(&mut self) {
        self.drones.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ORIGIN: GeoPoint = GeoPoint::new(39.9522, -75.1932);

    fn mine(id: u32) -> Mine {
        Mine {
            id: MineId(id),
            position: ORIGIN,
            status: MineStatus::NeedsCheck,
        }
    }

    #[test]
    fn upsert_replaces_by_id() {
        let mut store = MineStore::default();
        assert!(store.upsert(mine(1)).is_none());
        assert!(store.upsert(mine(1)).is_some());
        assert_eq!(store.len(), 1);
    }

    #[test]
    fn set_status_and_remove() {
        let mut store = MineStore::default();
        store.upsert(mine(1));
        assert!(store.set_status(MineId(1), MineStatus::Confirmed));
        assert!(!store.set_status(MineId(2), MineStatus::Confirmed));
        assert_eq!(store.iter().next().unwrap().status, MineStatus::Confirmed);
        assert!(store.remove(MineId(1)).is_some());
        assert!(store.is_empty());
    }

    #[test]
    fn drone_reports_update_in_place() {
        let mut store = DroneStore::default();
        store.report(DroneId(1), ORIGIN);
        store.report(DroneId(1), ORIGIN.offset_m(5.0, 0.0));
        store.report(DroneId(2), ORIGIN);
        assert_eq!(store.iter().count(), 2);
        let first = store.iter().next().unwrap();
        assert_eq!(first.position, ORIGIN.offset_m(5.0, 0.0));
    }

    #[test]
    fn drone_goes_stale_without_reports() {
        let mut store = DroneStore::default();
        store.report(DroneId(1), ORIGIN);
        let drone = store.iter().next().unwrap();
        assert!(!drone.is_stale(drone.last_seen + Duration::from_secs(1)));
        assert!(drone.is_stale(drone.last_seen + Duration::from_secs(4)));
    }
}
