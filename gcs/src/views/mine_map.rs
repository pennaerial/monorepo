use crate::components::{MapSidePanel, MapView, SideBar};
use dioxus::prelude::*;

#[component]
pub fn MineMap() -> Element {
    // fake drone + mines so the map has something to show without ROS (debug builds only).
    #[cfg(debug_assertions)]
    crate::map::use_mock_feed(crate::map::use_map_state());

    rsx! {
        div { class: "app-layout",
            SideBar {}

            // Exactly one screen tall (padding included), stacked as a column: the title
            // takes its natural height and the map gets everything left, so nothing scrolls.
            main {
                class: "main-content",
                style: "height: 100vh; display: flex; flex-direction: column; overflow: hidden;",

                h1 { class: "page-title", "Mine Map" }

                // Panel + map row. flex: 1 1 0% (Tailwind's flex-1) takes the leftover
                // height; min-height: 0 lets it shrink below its content's size.
                div { style: "flex: 1 1 0%; min-height: 0; display: flex; gap: 12px;",
                    MapSidePanel {}
                    // The map takes all remaining width. It fills this box absolutely, so
                    // it tracks every resize instead of relying on height: 100% inside a
                    // stretched flex item (unreliable in WebKit).
                    div { style: "flex: 1 1 0%; min-width: 0; position: relative; overflow: hidden; border-radius: 8px;",
                        div { style: "position: absolute; inset: 0;", MapView {} }
                    }
                }
            }
        }
    }
}
