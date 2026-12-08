mod components;
mod hooks;
#[cfg(not(target_arch = "wasm32"))]
use gcs::discovery::{run_discovery_task, DiscoveredAgents};
use gcs::ros;
mod routes;
mod views;

use dioxus::prelude::*;
use dioxus::{logger, logger::tracing};

use ros_interfaces::rcl_interfaces::msg::Log;
use routes::Route;

use crate::hooks::use_subscription;
use crate::ros::RosNode;

const TAILWIND_CSS: Asset = asset!("/assets/tailwind.css");

fn main() {
    logger::init(tracing::Level::INFO).expect("Failed to initialize logger");
    info!("Starting PennAiR ground control station");
    dioxus::launch(App);
}

#[component]
fn App() -> Element {
    #[cfg(not(target_arch = "wasm32"))]
    use_agent_discovery();

    // sidebar state
    use_context_provider(|| components::SidebarContext {
        expanded: Signal::new(false), // sidebar is closed by default at launch
    });

    // instantiate global ros node
    let node_handle = use_context_provider(|| {
        let (node_handle, mut node) = RosNode::new(64); // channel depth 64

        #[cfg(not(target_arch = "wasm32"))]
        tokio::spawn(async move {
            if let Err(e) = node.spin().await {
                error!("Node stopped: {:?}", e);
            }
        });
        #[cfg(target_arch = "wasm32")]
        spawn(async move {
            if let Err(e) = node.spin().await {
                error!("Node stopped: {:?}", e);
            }
        });
        node_handle
    });

    // global state for rosout logs
    let rosout_sub = use_subscription::<Log>(node_handle, "/rosout", 10);
    let mut logs = use_signal_sync(components::LogHistory::new);
    use_context_provider(move || logs);

    use_future(move || {
        let mut sub = rosout_sub.clone();
        async move {
            let res = sub
                .subscribe(move |msg| {
                    logs.write().add_log(msg);
                })
                .await;

            if let Err(error) = res {
                error!("Failed to subscribe to /rosout: {error:?}");
            }
        }
    });

    // render entire app thru Router
    rsx! {
        document::Link { rel: "stylesheet", href: TAILWIND_CSS }
        Router::<Route> {}
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn use_agent_discovery() {
    let discovered_agents = use_signal_sync(DiscoveredAgents::new);
    let shutdown_tx = use_hook(|| {
        let (tx, rx) = tokio::sync::watch::channel(false);
        tokio::spawn(async move {
            if let Err(error) = run_discovery_task(rx, discovered_agents).await {
                tracing::error!(%error, "Discovery receive task failed");
            }
        });
        tx
    });
    use_drop(move || {
        let _ = shutdown_tx.send(true);
    });
    use_context_provider(move || discovered_agents);
}
