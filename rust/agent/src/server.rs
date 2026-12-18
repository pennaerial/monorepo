use crate::agent_transport::AgentTransport;
use crate::timer::Timer;
use foxglove::websocket::service::{ClientId, Service, ServiceSchema};
use ros_interfaces::{RosMessage, RosService, agent_msgs::msg::AgentState};
use std::error::Error;
use sysinfo;
use tokio::time::Duration;
use transport::Publisher;

pub use crate::deployment::ArchiveDeploymentConfig;

pub struct AgentServer<A: AgentTransport> {
    system: sysinfo::System,
    transport: A,
    state_publisher: A::Publisher<AgentState>,
    state_timer: Timer,
}

impl<A: AgentTransport> AgentServer<A> {
    pub async fn start(namespace_id: u8, transport: A) -> Result<Self, Box<dyn Error>> {
        tracing::info!("Namespace ID: {namespace_id}");
        let system = sysinfo::System::new()?;

        // Publish agent state every 500 ms.
        let state_publisher = transport
            .create_publisher::<AgentState>(&format!("/agent_{namespace_id}/state"))
            .await?;
        let state_timer = Timer::new(Duration::from_millis(500));

        Ok(Self {
            system,
            transport,
            state_publisher,
            state_timer,
        })
    }

    pub async fn spin(&mut self) {
        loop {
            self.state_timer.tick().await;
            if let Err(e) = self.publish_state().await {
                tracing::error!(error = %e, "Failed to publish agent state");
            }
        }
    }

    async fn publish_state(&mut self) -> transport::Result<()> {
        self.system.refresh_cpu_usage();
        self.system.refresh_memory();

        let temperature = read_soc_temperature().await;
        let uptime = sysinfo::System::uptime().ok();

        let msg = AgentState {
            uptime_seconds_valid: uptime.is_some(),
            uptime_seconds: uptime.unwrap_or(0),
            cpu_usage_percent: self.system.global_cpu_usage(),
            ram_total_bytes: self.system.total_memory(),
            ram_available_bytes: self.system.available_memory(),

            soc_temperature_valid: temperature.is_some(),
            soc_temperature_celsius: temperature.unwrap_or(0.0),

            // TODO: invalidate when on dev machine, use vgencmd on pi hardware
            undervoltage_status_valid: true,
            undervoltage_since_boot: false,
            undervoltage_active: false,
        };
        self.state_publisher.publish_async(msg).await
    }

    pub async fn stop(self) -> transport::Result<()> {
        drop(self.state_publisher);
        self.transport.stop().await
    }
}

/// Decodes each Foxglove request, passes it and the caller's connection ID to the handler,
/// and encodes the reply. The handler runs on a separate thread so it can do file I/O.
pub(crate) fn ros_service<S: RosService>(
    name: &str,
    handler: impl Fn(ClientId, S::Request) -> Result<S::Response, String> + Send + Sync + 'static,
) -> Service {
    Service::builder(name, ServiceSchema::new(S::TYPE_NAME)).blocking_handler_fn(move |request| {
        let decoded =
            S::Request::deserialize(request.payload()).map_err(|error| error.to_string())?;
        handler(request.client_id(), decoded)?
            .serialize()
            .map_err(|error| error.to_string())
    })
}

async fn read_soc_temperature() -> Option<f32> {
    let text = tokio::fs::read_to_string("/sys/class/thermal/thermal_zone0/temp")
        .await
        .ok()?;
    let millidegrees = text.trim().parse::<i32>().ok()?;
    Some(millidegrees as f32 / 1000.0)
}
