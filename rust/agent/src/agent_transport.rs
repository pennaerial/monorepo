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

// allows for cleaner syntax, such as impl ServiceCallback<T>
pub trait ServiceCallback<T: RosService>:
    Fn(T::Request) -> T::Response + Send + Sync + 'static
{
}

// implement the ServiceCallback trait for all F
impl<S, F> ServiceCallback<S> for F
where
    S: RosService,                                            // ROS service type
    F: Fn(S::Request) -> S::Response + Send + Sync + 'static, // any callable closure
{
}

pub trait AgentTransport {
    type Publisher<T: RosMessage>: transport::Publisher<T>;
    type Service<T: RosService>: transport::Service;

    /// Shut down the transport after releasing its service handles.
    async fn stop(self) -> transport::Result<()>;

    /// create agent transport specific publisher
    async fn create_publisher<T: RosMessage>(
        &self,
        topic: &str,
    ) -> transport::Result<Self::Publisher<T>>;

    /// create agent transport specific service server
    async fn create_service<T: RosService>(
        &self,
        service: &str,
        callback: impl ServiceCallback<T>,
    ) -> transport::Result<Self::Service<T>>;
}
