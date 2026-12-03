use agent::{AgentHeartbeat, NamespaceId};
use dioxus::prelude::*;
use gcs::discovery::{receive_heartbeats, DiscoveredAgents};
use std::{cell::Cell, io, net::SocketAddr, rc::Rc, time::Duration};
use tokio::{
    net::UdpSocket,
    sync::{oneshot, watch},
    time,
};


/// struct for mimicking an Agent's behavior, mainly the heartbeat for discovery purposes
struct MockAgent {
    socket: UdpSocket,
    heartbeat: AgentHeartbeat,
}

impl MockAgent {
    async fn new(namespace_id: NamespaceId, port: u16) -> io::Result<Self> {
        Ok(Self {
            socket: UdpSocket::bind("127.0.0.1:0").await?,
            heartbeat: AgentHeartbeat { namespace_id, port },
        })
    }

    async fn send_heartbeat(&self, destination: SocketAddr) -> io::Result<()> {
        self.socket
            .send_to(&self.heartbeat.to_bytes(), destination)
            .await?;
        Ok(())
    }
}

// tests discovery service can find two different agents on same host with no issues
#[tokio::test]
async fn discovers_two_agents_on_the_same_host() -> io::Result<()> {
    let (done_tx, done_rx) = oneshot::channel();
    let mut dom = VirtualDom::new_with_props(discovery_test_app, Rc::new(Cell::new(Some(done_tx))));
    dom.rebuild_in_place();
    done_rx.await.expect("discovery test task should finish")
}

fn discovery_test_app(done_tx: Rc<Cell<Option<oneshot::Sender<io::Result<()>>>>>) -> Element {
    let agents = use_signal_sync(DiscoveredAgents::new);
    use_hook(move || {
        let done_tx = done_tx.take().expect("test task should start once");
        tokio::spawn(async move {
            let result = check_two_agent_discovery(agents).await;
            let _ = done_tx.send(result);
        });
    });

    rsx! {}
}

async fn check_two_agent_discovery(
    agents: Signal<DiscoveredAgents, SyncStorage>,
) -> io::Result<()> {
    let receiver = UdpSocket::bind("127.0.0.1:0").await?;
    let destination = receiver.local_addr()?;

    // create mock agents and send heartbeats with ids 12, 34
    let first = MockAgent::new(12, 8766).await?;
    let second = MockAgent::new(34, 8767).await?;
    first.send_heartbeat(destination).await?;
    second.send_heartbeat(destination).await?;

    let (shutdown_tx, shutdown_rx) = watch::channel(false);
    // start discovery task with mock receiver sockets
    let task = tokio::spawn(receive_heartbeats(
        receiver,
        shutdown_rx,
        agents,
        Duration::from_secs(5),
    ));

    // repeatedly check the discovered_agents map to check if both 12 and 34 heartbeat ids have
    // been detected and returns them to 'observed'
    let observed = time::timeout(Duration::from_secs(1), async {
        loop {
            let endpoints = {
                let map = agents.peek();
                map.get(&12)
                    .zip(map.get(&34))
                    .map(|(first, second)| (map.len(), first.endpoint(), second.endpoint()))
            };
            if let Some(endpoints) = endpoints {
                break endpoints;
            }
            time::sleep(Duration::from_millis(1)).await;
        }
    })
    .await;

    // gracefully shutdown discovery service
    let _ = shutdown_tx.send(true);
    let receive_result = task.await; // wait for discovery task to join
    receive_result.expect("discovery task should shut down cleanly")?;

    // assert correct heartbeats were received
    let (count, first, second) = observed.expect("both agents should be discovered");
    assert_eq!(count, 2);
    assert_eq!(first, SocketAddr::from(([127, 0, 0, 1], 8766)));
    assert_eq!(second, SocketAddr::from(([127, 0, 0, 1], 8767)));
    Ok(())
}

// Advance the discovery clock without waiting five real seconds.
#[tokio::test(start_paused = true)]
async fn refreshes_one_agent_and_expires_the_silent_agent() -> io::Result<()> {
    // channel to help with joining the main test task
    let (done_tx, done_rx) = oneshot::channel();
    // creates virtual dom so signals work
    let mut dom = VirtualDom::new_with_props(expiry_test_app, Rc::new(Cell::new(Some(done_tx))));
    dom.rebuild_in_place();
    done_rx.await.expect("expiry test task should finish")
}

fn expiry_test_app(done_tx: Rc<Cell<Option<oneshot::Sender<io::Result<()>>>>>) -> Element {
    let agents = use_signal_sync(DiscoveredAgents::new);
    use_hook(move || {
        let done_tx = done_tx.take().expect("expiry test task should start once");
        tokio::spawn(async move {
            let _ = done_tx.send(check_agent_expiry(agents).await);
        });
    });

    rsx! {}
}

async fn check_agent_expiry(agents: Signal<DiscoveredAgents, SyncStorage>) -> io::Result<()> {
    // create mock receiver and agents
    let receiver = UdpSocket::bind("127.0.0.1:0").await?;
    let destination = receiver.local_addr()?;
    let first = MockAgent::new(12, 8766).await?;
    let second = MockAgent::new(34, 8767).await?;
    first.send_heartbeat(destination).await?;
    second.send_heartbeat(destination).await?;

    let (shutdown_tx, shutdown_rx) = watch::channel(false);
    let receive = receive_heartbeats(
        receiver,
        shutdown_rx,
        agents,
        Duration::from_secs(5),
    );

    let scenario = async {
        let result = async {
            // Wait for the receiver to process both initial beacons before
            // advancing time, so both agents have a recorded expiry deadline.
            wait_for_agents(agents, &[12, 34]).await?;
            time::advance(Duration::from_secs(3)).await;
            first.send_heartbeat(destination).await?;

            // The second agent expires on its original deadline.
            wait_for_agents(agents, &[12]).await?;
            // The first agent expires once its refreshed deadline passes.
            wait_for_agents(agents, &[]).await
        }
        .await;

        // Release the receiver even if waiting for a transition failed.
        let _ = shutdown_tx.send(true);
        result
    };

    let (receive_result, scenario_result) = tokio::join!(receive, scenario);
    receive_result?;
    scenario_result
}

// acts as a custom assertion
/// Waits for the receive task to produce exactly the expected set of agent IDs.
async fn wait_for_agents(
    agents: Signal<DiscoveredAgents, SyncStorage>,
    expected: &[NamespaceId],
) -> io::Result<()> {
    time::timeout(Duration::from_secs(4), async {
        while !agents.peek().keys().copied().eq(expected.iter().copied()) {
            // Let the receive task process datagrams and run its expiry sweep.
            time::sleep(Duration::from_millis(10)).await;
        }
    })
    .await
    .map_err(|_| {
        io::Error::new(
            io::ErrorKind::TimedOut,
            format!("discovery registry did not reach expected IDs {expected:?}"),
        )
    })
}
