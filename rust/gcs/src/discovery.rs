use agent::{AgentHeartbeat, NamespaceId};
use dioxus::logger::tracing;
use dioxus::prelude::*;
use std::collections::BTreeMap;
use std::error::Error;
use std::net::Ipv4Addr;
use std::{io, net::SocketAddr};
use tokio::time::{self, Duration, Instant, MissedTickBehavior};
use tokio::{net::UdpSocket, sync::watch};

const AGENT_DISCOVERY_TIMEOUT: Duration = Duration::from_secs(5);

pub type DiscoveredAgents = BTreeMap<NamespaceId, DiscoveredAgent>;

#[derive(Copy, Clone, Debug)]
pub struct DiscoveredAgent {
    namespace_id: NamespaceId,
    endpoint: SocketAddr,
    last_seen: Instant,
}

impl DiscoveredAgent {
    pub fn endpoint(&self) -> SocketAddr {
        self.endpoint
    }
}

/// defines background discvoery recv main loop
pub async fn run_discovery_task(
    shutdown_rx: watch::Receiver<bool>,
    discovered_agents: Signal<DiscoveredAgents, SyncStorage>,
) -> Result<(), Box<dyn Error>> {
    let host = "0.0.0.0";
    let port: u16 = 18766;
    let discovery_socket = UdpSocket::bind((host, port)).await?;
    tracing::info!("Background discovery socket binded to {host}:{port}");
    discovery_socket.join_multicast_v4(Ipv4Addr::new(239, 255, 42, 99), Ipv4Addr::UNSPECIFIED)?;

    receive_heartbeats(
        discovery_socket,
        shutdown_rx,
        discovered_agents,
        AGENT_DISCOVERY_TIMEOUT,
    )
    .await?;
    Ok(())
}

// this function split allows for mock sockets during unit testing
pub async fn receive_heartbeats(
    discovery_socket: UdpSocket,
    mut shutdown_rx: watch::Receiver<bool>,
    mut discovered_agents: Signal<DiscoveredAgents, SyncStorage>,
    expiry_duration: Duration,
) -> io::Result<()> {
    let mut buf = [0u8; 2048];
    let mut expiry_timer = time::interval(Duration::from_secs(1));
    expiry_timer.set_missed_tick_behavior(MissedTickBehavior::Skip);

    loop {
        tokio::select! {
            _ = shutdown_rx.wait_for(|shutdown| *shutdown) => {
                tracing::info!("Gracefully shuttdown discovery task");
                return Ok(())
            }
            _ = expiry_timer.tick() => {
                let now = Instant::now();
                let is_expired = |agent: &DiscoveredAgent| {
                    now.duration_since(agent.last_seen) >= expiry_duration
                };

                // Only write to the signal when an agent expires, so idle ticks don't notify the UI.
                let has_expired_agents = discovered_agents.peek().values().any(is_expired);

                // acquire write lock only if there are expired agents
                if has_expired_agents {
                    discovered_agents.write().retain(|namespace_id, agent| {
                        if is_expired(agent) {
                            tracing::info!(
                                namespace_id = *namespace_id,
                                endpoint = %agent.endpoint,
                                "Agent discovery expired"
                            );
                            return false;
                        }

                        true
                    });
                }
            }
            result = discovery_socket.recv_from(&mut buf) => {
                let (len, sender) = match result {
                    Ok(received) => received,
                    Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                    Err(error) => return Err(error),
                };

                let Some(heartbeat) = AgentHeartbeat::from_bytes(&buf[..len]) else {
                    tracing::debug!(%sender, len, "Ignoring malformed discovery heartbeat");
                    continue;
                };

                if heartbeat.port == 0 {
                    tracing::debug!(%sender, "Ignoring discovery heartbeat with port zero");
                    continue;
                }

                let discovered_agent = DiscoveredAgent {
                    namespace_id: heartbeat.namespace_id,
                    endpoint: SocketAddr::new(sender.ip(), heartbeat.port),
                    last_seen: Instant::now(),
                };

                let mut agent_map = discovered_agents.write();
                if let Some(agent) = agent_map.get_mut(&discovered_agent.namespace_id) {
                    // if already sent heartbeat, update last_seen field
                    if agent.endpoint == discovered_agent.endpoint {
                        agent.last_seen = discovered_agent.last_seen;
                        continue;
                    }

                    // ID already exists, but from different endpoint
                    tracing::warn!(?discovered_agent, existing_agent = ?agent, "Newly discovered agent ID collides with existing agent ID, skipping");
                } else { // doesn't contain, so insert
                    agent_map.insert(discovered_agent.namespace_id, discovered_agent);
                    tracing::info!(?discovered_agent, "Received discovery heartbeat");
                }
            }
        }
    }
}
