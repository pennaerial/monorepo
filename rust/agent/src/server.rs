use foxglove::{
    ChannelBuilder, Context, FoxgloveError, RawChannel, Schema, WebSocketServerHandle,
    websocket::service::{Request, Service, ServiceSchema},
};

use crate::timer::Timer;
use crate::{config::AgentConfig, deployment, heartbeat::AgentHeartbeat};
use cdr;
use pennair_protocol::{FOXGLOVE_FILE_CHUNK_ENCODING, FOXGLOVE_JSON_ENCODING};
use ros_interfaces::{RosMessage, RosService, agent_msgs::msg::AgentState};
use std::error::Error;
use std::marker::PhantomData;
use std::sync::Arc;
use sysinfo;
use tokio::{io, net::UdpSocket, time::Duration};

pub struct RosChannel<T> {
    raw_channel: Arc<RawChannel>,
    message_type: PhantomData<T>,
}

impl<T: RosMessage> RosChannel<T> {
    pub fn new(context: &Arc<Context>, topic: &str) -> Result<Self, FoxgloveError> {
        let raw_channel = ChannelBuilder::new(topic)
            .context(context)
            .message_encoding("cdr")
            .schema(Schema::new(T::TYPE_NAME, "ros2msg", &b""[..]))
            .build_raw()?;

        Ok(Self {
            raw_channel,
            message_type: PhantomData,
        })
    }
    pub fn publish(&self, msg: T) -> Result<(), cdr::Error> {
        let bytes = msg.serialize()?;
        self.raw_channel.log(&bytes);
        Ok(())
    }
}

pub struct AgentServer {
    // ID of which PI/vehicle this agent is controlling
    namespace_id: u8, // can add to config
    port: u16,
    system: sysinfo::System,
    server: WebSocketServerHandle,
    _context: Arc<Context>,
    state_channel: RosChannel<AgentState>,
    state_timer: Timer,
    discovery_heartbeat_timer: Timer,
    heartbeat_socket: UdpSocket,
}

impl AgentServer {
    // starts websocket and registers the channels and services
    pub async fn start(
        namespace_id: u8,
        host: impl Into<String>, // can be moved into config
        port: u16,               // can be moved into config
        deployment_config: Option<AgentConfig>,
    ) -> Result<Self, Box<dyn Error>> {
        let host: String = host.into();
        let context = foxglove::Context::new();
        let mut server = context
            .websocket_server()
            .bind(host.clone(), port)
            .capabilities([foxglove::websocket::Capability::Services]);
        if let Some(config) = deployment_config {
            server = server
                .supported_encodings(["cdr", FOXGLOVE_JSON_ENCODING, FOXGLOVE_FILE_CHUNK_ENCODING])
                .services(deployment::create_services(config)?);
        } else {
            server = server.supported_encodings(["cdr"]);
        }
        let server = server.start().await?;
        let port = server.port();
        tracing::info!("Pi agent listening on {host}:{port}");
        tracing::info!("Namespace ID: {namespace_id}");
        let system = sysinfo::System::new()?;

        // run discovery heartbeat ping every 1 second
        let discovery_heartbeat_timer = Timer::new(Duration::from_secs(1));
        // Bind locally; bind to any available port bc we are not listening.
        let heartbeat_socket = UdpSocket::bind("0.0.0.0:0").await?;
        heartbeat_socket.set_multicast_ttl_v4(1)?; // keeps multicast within local network only
        heartbeat_socket.connect("239.255.42.99:18766").await?;

        // create channels and services
        let state_channel =
            RosChannel::<AgentState>::new(&context, &format!("/agent_{namespace_id}/state"))?;
        let state_timer = Timer::new(Duration::from_millis(500));

        Ok(Self {
            namespace_id,
            port,
            system,
            server,
            _context: context,
            state_channel,
            state_timer,
            discovery_heartbeat_timer,
            heartbeat_socket,
        })
    }

    /// generic method that bridges our RosService types to FoxgloveServer's Service builder
    pub fn add_ros_service<S: RosService>(
        server: &WebSocketServerHandle,
        service_name: &str,
        callback: impl Fn(S::Request) -> S::Response + Send + Sync + 'static,
    ) -> Result<(), FoxgloveError> {
        // derive schema name from associated TYPE_NAME
        let schema = ServiceSchema::new(S::TYPE_NAME);
        let service = Service::builder(service_name, schema).handler_fn(
            // Under the hook, Ok() sends a ServiceCallResponse
            // Err() sends a ServiceCallFailure
            move |request: Request| -> Result<Vec<u8>, Box<dyn Error + Send + Sync>> {
                let request = S::Request::deserialize(request.payload())?;
                let response = callback(request);
                Ok(response.serialize()?)
            },
        );
        server.add_services([service])?;
        Ok(())
    }

    // run timers and on message callbacks
    pub async fn spin(&mut self) {
        loop {
            tokio::select! {
                _ = self.state_timer.tick() => {
                    if let Err(e) = self.publish_state().await {
                        tracing::error!(error = %e, "Failed to publish agent state");
                    }
                },
                _ = self.discovery_heartbeat_timer.tick() => {
                    if let Err(e) = self.send_discovery_heartbeat().await {
                        tracing::error!(error = %e, "Failed to send heartbeat packet");
                    }
                },
            }
        }
    }

    async fn publish_state(&mut self) -> Result<(), cdr::Error> {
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
        self.state_channel.publish(msg)?;
        // tracing::debug!(namespace_id = self.namespace_id, "Published agent state");
        Ok(())
    }

    async fn send_discovery_heartbeat(&mut self) -> io::Result<()> {
        let heartbeat_msg = AgentHeartbeat {
            namespace_id: self.namespace_id,
            port: self.port,
        };

        self.heartbeat_socket
            .send(&heartbeat_msg.to_bytes())
            .await?;
        tracing::debug!(?heartbeat_msg, "Sent discovery heartbeat");
        Ok(())
    }

    pub async fn stop(self) {
        self.server.stop().wait().await;
    }

    pub fn port(&self) -> u16 {
        self.port
    }
}

async fn read_soc_temperature() -> Option<f32> {
    let text = tokio::fs::read_to_string("/sys/class/thermal/thermal_zone0/temp")
        .await
        .ok()?;
    let millidegrees = text.trim().parse::<i32>().ok()?;
    Some(millidegrees as f32 / 1000.0)
}
