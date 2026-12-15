use transport::zenoh_transport;

use crate::agent_transport::{AgentTransport, ServiceCallback};

pub struct ZenohAgentTransport {
    session: zenoh::Session,
}

impl ZenohAgentTransport {
    pub async fn connect_peer(config: Option<zenoh::Config>) -> transport::Result<Self> {
        let session = zenoh_transport::open_peer(config).await?;

        let transport = Self { session };
        Ok(transport)
    }
}

impl AgentTransport for ZenohAgentTransport {
    type Publisher<T: ros_interfaces::RosMessage> = zenoh_transport::ZenohPublisher<T>;
    type Service<T: ros_interfaces::RosService> = zenoh_transport::ZenohQueryable<T>;

    async fn stop(self) -> transport::Result<()> {
        self.session.close().await?;
        Ok(())
    }

    async fn create_publisher<T: ros_interfaces::RosMessage>(
        &self,
        topic: &str,
    ) -> transport::Result<Self::Publisher<T>> {
        Ok(zenoh_transport::create_publisher(&self.session, topic).await?)
    }

    async fn create_service<T: ros_interfaces::RosService>(
        &self,
        service: &str,
        callback: impl ServiceCallback<T>,
    ) -> transport::Result<Self::Service<T>> {
        Ok(zenoh_transport::create_queryable::<T>(&self.session, service, callback).await?)
    }
}
