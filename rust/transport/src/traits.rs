use ros_interfaces::{RosMessage, RosService};
use crate::Result;

pub trait Publisher<T: RosMessage>: Send + Sync {
    /// send a message asynchronously to topic
    fn publish_async(&self, msg: T) -> impl Future<Output = Result<()>>;
}

pub trait Subscriber<T: RosMessage> {
    /// waits for new message published onto topic
    fn recv_async(&self) -> impl Future<Output = Result<T>>;
}

pub trait Client<T: RosService> {
    /// sends request to service server and returns a future Response
    fn send_req_async(&self, req: T::Request) -> impl Future<Output = Result<T::Response>> + Send;
}

/// Owns a running service. Dropping the handle initiates shutdown.
pub trait Service: Send + Sync {
    /// Stop accepting requests without guaranteeing completion of in-flight calls.
    fn stop(self) -> impl Future<Output = Result<()>> + Send;
}
