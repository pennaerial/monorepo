mod foxglove_agent_transport;
mod zenoh_agent_transport;

pub use foxglove_agent_transport::{FoxgloveAgentTransport, FoxgloveConfig};
pub use zenoh_agent_transport::ZenohAgentTransport;

use ros_interfaces::{RosMessage, RosService};
use transport;

pub enum TransportConfig {
    Foxglove(FoxgloveConfig),
    Zenoh(zenoh::Config),
}

pub use transport::ServiceCallback;

pub trait AgentTransport {
    type Publisher<T: RosMessage>: transport::Publisher<T>;
    type Service<T: RosService>: transport::Service;

    /// Shut down the transport after releasing its service handles.
    fn stop(self) -> impl Future<Output = transport::Result<()>> + Send;

    /// create agent transport specific publisher
    fn create_publisher<T: RosMessage>(
        &self,
        topic: &str,
    ) -> impl Future<Output = transport::Result<Self::Publisher<T>>> + Send;

    /// create agent transport specific service server
    fn create_service<T: RosService>(
        &self,
        service: &str,
        callback: impl ServiceCallback<T>,
    ) -> impl Future<Output = transport::Result<Self::Service<T>>> + Send;
}
