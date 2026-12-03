mod components;
mod hooks;
use gcs::ros;
mod discovery;
mod routes;
mod views;

use dioxus::prelude::*;
use dioxus::{logger, logger::tracing};

use ros_interfaces::rcl_interfaces::msg::Log;
use routes::Route;
use tokio::sync::watch;

use crate::discovery::{run_discovery_task, DiscoveredAgents};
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
    let discovered_agents = use_signal_sync(DiscoveredAgents::new);

    // spawm the background discovery recv task and discovery manager task
    let shutdown_tx = use_hook(|| {
        let (tx, rx) = watch::channel(false);

        let discovery_recv_rx = rx.clone();
        tokio::spawn(async move {
            if let Err(e) = run_discovery_task(discovery_recv_rx, discovered_agents).await {
                tracing::error!(%e, "Discovery Recv Task Failed");
            }
        });

        tx
    });

    // when App gets dropped, gracefully shutdown the background discovery task
    use_drop(move || {
        let _ = shutdown_tx.send(true);
    });

    // init global state

    // discovered agent state
    use_context_provider(move || discovered_agents);

    // sidebar state
    use_context_provider(|| components::SidebarContext {
        expanded: Signal::new(false), // sidebar is closed by default at launch
    });

    // instantiate global ros node
    let node_handle = use_context_provider(|| {
        let (node_handle, mut node) = RosNode::new(64); // channel depth 64

        tokio::spawn(async move {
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
