use foxglove::{
    ChannelBuilder, Context, FoxgloveError, RawChannel, Schema, WebSocketServerHandle,
    websocket::service::{Request, Service, ServiceSchema},
};

use crate::timer::Timer;
use cdr;
use ros_interfaces::{RosMessage, RosService, agent_msgs::msg::AgentState};
use std::error::Error;
use std::marker::PhantomData;
use std::sync::Arc;
use sysinfo;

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
    namespace: String, // can add to config
    system: sysinfo::System,
    server: WebSocketServerHandle,
    context: Arc<Context>,
    state_channel: RosChannel<AgentState>,
    state_timer: Timer,
}

impl AgentServer {
    // starts websocket and registers the channels and services
    pub async fn start(
        namespace: impl Into<String>,
        host: impl Into<String>, // can be moved into config
        port: u16,               // can be moved into config
    ) -> Result<Self, Box<dyn Error>> {
        let namespace: String = namespace.into().trim().trim_matches('/').to_owned();
        let context = foxglove::Context::new();
        let server = foxglove::WebSocketServer::new()
            .context(&context)
            .bind(host, port)
            .capabilities([foxglove::websocket::Capability::Services])
            .supported_encodings(["cdr"])
            .start()
            .await?;
        let system = sysinfo::System::new()?;

        // create channels and services
        let state_channel =
            RosChannel::<AgentState>::new(&context, &format!("/{namespace}/agent/state"))?;
        let state_timer = Timer::new(tokio::time::Duration::from_millis(500));

        Ok(Self {
            namespace,
            system,
            server,
            context,
            state_channel,
            state_timer,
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
                // other branches go down here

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

            // TODO
            undervoltage_status_valid: true,
            undervoltage_since_boot: false,
            undervoltage_active: false,
        };
        self.state_channel.publish(msg)
    }

    pub async fn stop(self) {
        self.server.stop().wait().await;
    }
}

async fn read_soc_temperature() -> Option<f32> {
    let text = tokio::fs::read_to_string("/sys/class/thermal/thermal_zone0/temp")
        .await
        .ok()?;
    let millidegrees = text.trim().parse::<i32>().ok()?;
    Some(millidegrees as f32 / 1000.0)
}
