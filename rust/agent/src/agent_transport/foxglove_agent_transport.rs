use foxglove::{
    ChannelBuilder, Context, RawChannel, Schema, WebSocketServerHandle,
    websocket::service::{Request, Service, ServiceSchema},
};

use ros_interfaces::{RosMessage, RosService};
use transport;

use std::marker::PhantomData;
use std::sync::Arc;

use crate::agent_transport::AgentTransport;

pub struct FoxgloveAgentTransport {
    server: Arc<WebSocketServerHandle>,
    _context: Arc<Context>,
}

impl FoxgloveAgentTransport {
    pub async fn new(host: impl Into<String>, port: u16) -> transport::Result<Self> {
        let host: String = host.into();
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

        Ok(Self {
            server: Arc::new(server),
            _context: context,
        })
    }

    pub fn port(&self) -> u16 {
        self.server.port()
    }
}

impl AgentTransport for FoxgloveAgentTransport {
    type Publisher<T: RosMessage> = FoxglovePublisher<T>;
    type Service<T: RosService> = FoxgloveService<T>;

    async fn stop(self) -> transport::Result<()> {
        let server = Arc::try_unwrap(self.server)
            .map_err(|_| transport::Error::backend("Foxglove service handles are still active"))?;
        server.stop().wait().await;
        Ok(())
    }

    async fn create_publisher<T: RosMessage>(
        &self,
        topic: &str,
    ) -> transport::Result<Self::Publisher<T>> {
        let raw_channel = ChannelBuilder::new(topic)
            .context(&self._context)
            .message_encoding("cdr")
            .schema(Schema::new(T::TYPE_NAME, "ros2msg", &b""[..]))
            .build_raw()
            .map_err(transport::Error::backend)?;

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
        let schema = ServiceSchema::new(T::TYPE_NAME);
        let service_server =
            Service::builder(service, schema).handler_fn(move |request: Request| {
                let request = T::Request::deserialize(request.payload())?;
                callback(request).serialize()
            });

        self.server
            .add_services([service_server])
            .map_err(transport::Error::backend)?;

        Ok(FoxgloveService {
            server: Arc::clone(&self.server),
            name: service.to_owned(),
            message_type: PhantomData,
        })
    }
}

pub struct FoxglovePublisher<T: RosMessage> {
    raw_channel: Arc<RawChannel>,
    message_type: PhantomData<fn() -> T>,
}

impl<T: RosMessage> FoxglovePublisher<T> {
    pub fn new(context: &Arc<Context>, topic: &str) -> transport::Result<Self> {
        let raw_channel = ChannelBuilder::new(topic)
            .context(context)
            .message_encoding("cdr")
            .schema(Schema::new(T::TYPE_NAME, "ros2msg", &b""[..]))
            .build_raw()
            .map_err(transport::Error::backend)?;

        Ok(Self {
            raw_channel,
            message_type: PhantomData,
        })
    }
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
