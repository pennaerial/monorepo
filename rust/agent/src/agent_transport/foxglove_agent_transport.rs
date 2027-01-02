use foxglove::{
    ChannelBuilder, Context, RawChannel, Schema, WebSocketServerHandle,
    websocket::service::{Request, Service, ServiceSchema},
};
use ros_interfaces::{RosMessage, RosService};
use std::marker::PhantomData;
use std::sync::Arc;
use tokio::{net::UdpSocket, task::JoinSet, time::Duration};
use transport;

use crate::agent_transport::AgentTransport;
use crate::heartbeat::AgentHeartbeat;
use crate::timer::Timer;

pub struct FoxgloveConfig {
    pub host: String,
    pub port: u16,
}

pub struct FoxgloveAgentTransport {
    namespace: String,
    server: Arc<WebSocketServerHandle>,
    _context: Arc<Context>,
    discovery: JoinSet<()>,
}

impl FoxgloveAgentTransport {
    pub fn port(&self) -> u16 {
        self.server.port()
    }

    pub async fn connect(config: FoxgloveConfig, namespace_id: u8) -> transport::Result<Self> {
        let FoxgloveConfig { host, port } = config;
        let socket = UdpSocket::bind("0.0.0.0:0").await?;
        socket.set_multicast_ttl_v4(1)?;
        socket.connect("239.255.42.99:18766").await?;

        let context = foxglove::Context::new();
        let server = foxglove::WebSocketServer::new()
            .context(&context)
            .bind(host.clone(), port)
            .capabilities([foxglove::websocket::Capability::Services])
            .supported_encodings(["cdr"])
            .start()
            .await
            .map_err(transport::Error::backend)?;
        tracing::info!("Foxglove server listening on {host}:{}", server.port());

        let heartbeat = AgentHeartbeat {
            namespace_id,
            port: server.port(),
        };
        let mut discovery = JoinSet::new();
        discovery.spawn(async move {
            let mut timer = Timer::new(Duration::from_secs(1));
            let packet = heartbeat.to_bytes();
            loop {
                timer.tick().await;
                match socket.send(&packet).await {
                    Ok(_) => tracing::trace!(?heartbeat, "Sent discovery heartbeat"),
                    Err(e) => tracing::error!(error = %e, "Failed to send heartbeat packet"),
                }
            }
        });

        Ok(Self {
            namespace: format!("/agent_{namespace_id}"),
            server: Arc::new(server),
            _context: context,
            discovery,
        })
    }
}

impl AgentTransport for FoxgloveAgentTransport {
    type Publisher<T: RosMessage> = FoxglovePublisher<T>;
    type Service<T: RosService> = FoxgloveService<T>;

    fn namespace(&self) -> &str {
        &self.namespace
    }

    async fn stop(mut self) -> transport::Result<()> {
        self.discovery.shutdown().await;
        let server = Arc::try_unwrap(self.server)
            .map_err(|_| transport::Error::backend("Foxglove service handles are still active"))?;
        server.stop().wait().await;
        Ok(())
    }

    async fn create_publisher<T: RosMessage>(
        &self,
        topic: &str,
    ) -> transport::Result<Self::Publisher<T>> {
        let topic = self.resolve_name(topic);
        let raw_channel = ChannelBuilder::new(topic.as_str())
            .context(&self._context)
            .message_encoding("cdr")
            .schema(Schema::new(T::TYPE_NAME, "ros2msg", &b""[..]))
            .build_raw()
            .map_err(transport::Error::backend)?;

        tracing::debug!(%topic, type_name = T::TYPE_NAME, "Publisher registered");

        Ok(FoxglovePublisher {
            raw_channel,
            message_type: PhantomData,
        })
    }

    async fn create_service<T: RosService>(
        &self,
        service: &str,
        callback: impl super::ServiceCallback<T>,
    ) -> transport::Result<Self::Service<T>> {
        let service = self.resolve_name(service);
        let schema = ServiceSchema::new(T::TYPE_NAME);
        let callback = Arc::new(callback);
        let service_server =
            Service::builder(service.as_str(), schema).async_handler_fn(move |request: Request| {
                let callback = Arc::clone(&callback);
                async move {
                    let request = T::Request::deserialize(request.payload())?;
                    callback(request).await.serialize()
                }
            });

        self.server
            .add_services([service_server])
            .map_err(transport::Error::backend)?;

        tracing::debug!(%service, type_name = T::TYPE_NAME, "Service registered");

        Ok(FoxgloveService {
            server: Arc::clone(&self.server),
            name: service,
            message_type: PhantomData,
        })
    }
}

pub struct FoxglovePublisher<T: RosMessage> {
    raw_channel: Arc<RawChannel>,
    message_type: PhantomData<fn() -> T>,
}

impl<T: RosMessage> transport::Publisher<T> for FoxglovePublisher<T> {
    async fn publish_async(&self, msg: T) -> transport::Result<()> {
        let bytes = msg.serialize()?;
        self.raw_channel.log(&bytes);
        Ok(())
    }
}

pub struct FoxgloveService<T: RosService> {
    server: Arc<WebSocketServerHandle>,
    name: String,
    message_type: PhantomData<fn() -> T>,
}

impl<T: RosService> transport::Service for FoxgloveService<T> {
    async fn stop(self) -> transport::Result<()> {
        drop(self);
        Ok(())
    }
}

impl<T: RosService> Drop for FoxgloveService<T> {
    fn drop(&mut self) {
        self.server.remove_services([&self.name]);
    }
}
