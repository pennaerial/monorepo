use crate::Result;
use ros_interfaces::{RosMessage, RosService};

pub trait ServiceCallback<T: RosService>:
    Fn(T::Request) -> Self::Fut + Send + Sync + 'static
{
    type Fut: Future<Output = T::Response> + Send + 'static;
}

impl<S, F, Fut> ServiceCallback<S> for F
where
    S: RosService,
    F: Fn(S::Request) -> Fut + Send + Sync + 'static,
    Fut: Future<Output = S::Response> + Send + 'static,
{
    type Fut = Fut;
}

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
