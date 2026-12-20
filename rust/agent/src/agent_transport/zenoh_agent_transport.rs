use transport::zenoh_transport;

use crate::agent_transport::{AgentTransport, ServiceCallback};

pub struct ZenohAgentTransport {
    namespace: String,
    session: zenoh::Session,
}

impl ZenohAgentTransport {
    pub async fn connect(config: zenoh::Config, namespace_id: u8) -> transport::Result<Self> {
        let session = zenoh::open(config).await?;
        Ok(Self {
            namespace: format!("agent_{namespace_id}"),
            session,
        })
    }
}

impl AgentTransport for ZenohAgentTransport {
    type Publisher<T: ros_interfaces::RosMessage> = zenoh_transport::ZenohPublisher<T>;
    type Service<T: ros_interfaces::RosService> = zenoh_transport::ZenohQueryable<T>;

    fn namespace(&self) -> &str {
        &self.namespace
    }

    async fn stop(self) -> transport::Result<()> {
        self.session.close().await?;
        Ok(())
    }

    async fn create_publisher<T: ros_interfaces::RosMessage>(
        &self,
        topic: &str,
    ) -> transport::Result<Self::Publisher<T>> {
        let topic = self.resolve_name(topic);
        let publisher = zenoh_transport::create_publisher(&self.session, &topic).await?;
        tracing::debug!(%topic, type_name = T::TYPE_NAME, "Publisher registered");
        Ok(publisher)
    }

    async fn create_service<T: ros_interfaces::RosService>(
        &self,
        service: &str,
        callback: impl ServiceCallback<T>,
    ) -> transport::Result<Self::Service<T>> {
        let service = self.resolve_name(service);
        let queryable =
            zenoh_transport::create_queryable_async::<T>(&self.session, &service, callback).await?;
        tracing::debug!(%service, type_name = T::TYPE_NAME, "Service registered");
        Ok(queryable)
    }
}
