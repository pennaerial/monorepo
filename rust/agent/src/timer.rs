use std::time::Duration;
use tokio::time::{self, Instant, Interval, MissedTickBehavior};

// Helper type for easier usage with tokio::select! macro
pub struct Timer {
    interval: Interval,
}

impl Timer {
    /// Waits one full period before the first tick.
    /// Panics if `period` is zero.
    pub fn new(period: Duration) -> Self {
        let mut interval = time::interval_at(Instant::now() + period, period);
        interval.set_missed_tick_behavior(MissedTickBehavior::Skip);
        Self { interval }
    }

    pub async fn tick(&mut self) {
        self.interval.tick().await;
    }
}
