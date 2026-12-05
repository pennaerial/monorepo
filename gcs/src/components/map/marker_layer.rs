use std::time::{Duration, Instant};

use dioxus::prelude::*;

use super::{diamond, mine_color, DRONE_COLOR, DRONE_STALE_COLOR, LAYER_STYLE};
use crate::map::{use_map_state, Viewport};

/// Keep markers slightly past the edge so they don't pop in while panning.
const CULL_MARGIN_PX: f64 = 32.0;
const DRONE_RADIUS_PX: f64 = 11.0;
/// How often to re-check for stale drones when no new data arrives.
const STALE_CHECK_EVERY: Duration = Duration::from_secs(1);

/// Mines, drones, and the person.
#[component]
pub fn MarkerLayer(viewport: Viewport) -> Element {
    let map_state = use_map_state();
    // A drone that stops reporting doesn't change the state, so nothing would re-render
    // it as stale. This clock forces a re-check every second.
    let mut now = use_signal(Instant::now);
    use_future(move || async move {
        loop {
            tokio::time::sleep(STALE_CHECK_EVERY).await;
            now.set(Instant::now());
        }
    });

    let state = map_state.read();
    let field = state.field;
    let on_screen = |point| viewport.contains(point, CULL_MARGIN_PX);
    let mines: Vec<_> = state
        .mines
        .iter()
        .map(|mine| {
            (
                mine.id,
                viewport.project(field.to_field(mine.position)),
                mine.status,
            )
        })
        .filter(|(_, point, _)| on_screen(*point))
        .collect();
    let drones: Vec<_> = state
        .drones
        .iter()
        .map(|drone| {
            let point = viewport.project(field.to_field(drone.position));
            (drone.id, point, drone.is_stale(now()))
        })
        .filter(|(_, point, _)| on_screen(*point))
        .collect();
    let person = state
        .person
        .map(|position| viewport.project(field.to_field(position)));

    rsx! {
        svg { style: LAYER_STYLE,
            for (id, point, status) in mines {
                circle {
                    key: "mine-{id.0}",
                    cx: point.x,
                    cy: point.y,
                    r: 7,
                    fill: mine_color(status),
                    stroke: "white",
                    stroke_width: "2",
                }
            }
            // Drones: a diamond with the drone's number; grey once it stops reporting.
            for (id, point, stale) in drones {
                g { key: "drone-{id.0}", opacity: if stale { "0.6" } else { "1" },
                    polygon {
                        points: diamond(point, DRONE_RADIUS_PX),
                        fill: if stale { DRONE_STALE_COLOR } else { DRONE_COLOR },
                        stroke: "white",
                        stroke_width: "2",
                    }
                    text {
                        x: point.x,
                        y: point.y,
                        dy: "0.35em",
                        text_anchor: "middle",
                        fill: "white",
                        font_family: "sans-serif",
                        font_size: "10",
                        font_weight: "bold",
                        "{id.0}"
                    }
                }
            }
            // Person: drawn last so it's on top. Halo + dot, like "you are here" on phone maps.
            if let Some(point) = person {
                circle { cx: point.x, cy: point.y, r: 16, fill: "#2563eb", fill_opacity: "0.2" }
                circle { cx: point.x, cy: point.y, r: 7, fill: "#2563eb", stroke: "white", stroke_width: "3" }
            }
        }
    }
}
