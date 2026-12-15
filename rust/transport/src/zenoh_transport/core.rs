use ros_interfaces::{RosMessage, RosService};
use std::marker::PhantomData;
use std::time::Duration;
use tokio::task::JoinHandle;
use zenoh::{
    Session,
    handlers::FifoChannelHandler,
    pubsub::{Publisher, Subscriber},
    query::{Querier, Query, Queryable},
    sample::Sample,
};

fn require_concrete_key(key: &str) -> zenoh::Result<()> {
    if key.contains('*') {
        return Err(
            format!("typed ROS operations require a concrete Zenoh key, got `{key}`").into(),
        );
    }
    Ok(())
}

pub async fn create_publisher<T: RosMessage>(
    session: &Session,
    topic: &str,
) -> zenoh::Result<ZenohPublisher<T>> {
    require_concrete_key(topic)?;
    let publisher = session.declare_publisher(topic.to_owned()).await?;
    Ok(ZenohPublisher::new(publisher))
}

pub async fn create_subscriber<T: RosMessage>(
    session: &Session,
    topic: &str,
) -> zenoh::Result<ZenohSubscriber<T>> {
    require_concrete_key(topic)?;
    let subscriber = session.declare_subscriber(topic.to_owned()).await?;
    Ok(ZenohSubscriber::new(subscriber))
}

/// equivalent to "ROS" service client
pub async fn create_querier<S: RosService>(
    session: &Session,
    service: &str,
    timeout: Option<Duration>,
) -> zenoh::Result<ZenohQuerier<S>> {
    require_concrete_key(service)?;
    let mut builder = session.declare_querier(service.to_owned());

    if let Some(timeout) = timeout {
        builder = builder.timeout(timeout);
    }

    let querier = builder.await?;
    Ok(ZenohQuerier::new(querier))
}

pub async fn create_queryable<S: RosService>(
    session: &Session,
    service: &str,
    callback: impl Fn(S::Request) -> S::Response + Send + Sync + 'static,
) -> zenoh::Result<ZenohQueryable<S>> {
    require_concrete_key(service)?;
    let queryable = session.declare_queryable(service.to_owned()).await?;
    Ok(ZenohQueryable::new(queryable, Box::new(callback)))
}

/// Struct that adapts zenoh publishers to generated ros interfaces
pub struct ZenohPublisher<T: RosMessage> {
    publisher: Publisher<'static>,
    _marker: PhantomData<fn() -> T>, // allows for Sync
}

impl<T: RosMessage> ZenohPublisher<T> {
    fn new(publisher: Publisher<'static>) -> Self {
        ZenohPublisher {
            publisher,
            _marker: PhantomData,
        }
    }
}

impl<T: RosMessage> crate::Publisher<T> for ZenohPublisher<T> {
    async fn publish_async(&self, message: T) -> crate::Result<()> {
        let bytes = message.serialize()?;
        self.publisher.put(bytes).await?;
        Ok(())
    }
}

/// Struct that adapts zenoh subscribers to generated ros interfaces
pub struct ZenohSubscriber<T: RosMessage> {
    subscriber: Subscriber<FifoChannelHandler<Sample>>,
    _marker: PhantomData<fn() -> T>,
}

impl<T: RosMessage> ZenohSubscriber<T> {
    fn new(subscriber: Subscriber<FifoChannelHandler<Sample>>) -> Self {
        ZenohSubscriber {
            subscriber,
            _marker: PhantomData,
        }
    }
}

impl<T: RosMessage> crate::Subscriber<T> for ZenohSubscriber<T> {
    async fn recv_async(&self) -> crate::Result<T> {
        let sample = self.subscriber.recv_async().await?;
        let bytes = sample.payload().to_bytes();
        Ok(T::deserialize(bytes.as_ref())?)
    }
}

/// Struct that adapts zenoh querier to ros interface service clients
pub struct ZenohQuerier<T: RosService> {
    querier: Querier<'static>,
    _marker: PhantomData<fn() -> T>,
}

impl<T: RosService> ZenohQuerier<T> {
    fn new(querier: Querier<'static>) -> Self {
        ZenohQuerier {
            querier,
            _marker: PhantomData,
        }
    }
}

impl<T: RosService> crate::Client<T> for ZenohQuerier<T> {
    async fn send_req_async(&self, req: T::Request) -> crate::Result<T::Response> {
        let bytes = req.serialize()?;
        let reply_recv = self.querier.get().payload(bytes).await?;

        // to maintain single request single response architecture, return just one response to
        // caller
        let reply = reply_recv.recv_async().await?;
        let sample = reply.into_result().map_err(crate::Error::request_failed)?;

        Ok(T::Response::deserialize(
            sample.payload().to_bytes().as_ref(),
        )?)
    }
}

/// Struct that adapts a zenoh queryable to ros interface service servers
pub struct ZenohQueryable<T: RosService> {
    task: JoinHandle<crate::Result<()>>,
    _marker: PhantomData<fn() -> T>,
}

impl<T: RosService> ZenohQueryable<T> {
    fn new(
        queryable: Queryable<FifoChannelHandler<Query>>,
        callback: Box<dyn Fn(T::Request) -> T::Response + Send + Sync>,
    ) -> Self {
        let task = tokio::spawn(async move {
            loop {
                match Self::handle_next(&queryable, callback.as_ref()).await {
                    Ok(()) => {}
                    Err(crate::Error::Codec(_) | crate::Error::InvalidRequest(_)) => continue,
                    Err(e) => return Err(e),
                }
            }
        });

        Self {
            task,
            _marker: PhantomData,
        }
    }

    async fn handle_next(
        queryable: &Queryable<FifoChannelHandler<Query>>,
        callback: &(dyn Fn(T::Request) -> T::Response + Send + Sync),
    ) -> crate::Result<()> {
        let query = queryable.recv_async().await?;
        let payload = query
            .payload()
            .ok_or_else(|| crate::Error::invalid_request("Missing request payload"))?;
        let request = T::Request::deserialize(&payload.to_bytes())?;
        let response = (callback)(request);
        let response_bytes = response.serialize()?;

        query.reply(queryable.key_expr(), response_bytes).await?;
        Ok(())
    }
}

impl<T: RosService> crate::Service for ZenohQueryable<T> {
    async fn stop(mut self) -> crate::Result<()> {
        self.task.abort();

        match (&mut self.task).await {
            Ok(result) => result,
            Err(e) if e.is_cancelled() => Ok(()),
            Err(e) => Err(crate::Error::backend(e)),
        }
    }
}

impl<T: RosService> Drop for ZenohQueryable<T> {
    fn drop(&mut self) {
        self.task.abort();
    }
}
