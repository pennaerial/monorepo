use ros_interfaces::{RosMessage, RosService};
use std::marker::PhantomData;
use std::time::Duration;
use zenoh::{
    Session,
    config::Config,
    handlers::FifoChannelHandler,
    pubsub::{Publisher, Subscriber},
    query::{Querier, Query, Queryable},
    sample::Sample,
};

pub async fn open_peer(config: Option<Config>) -> zenoh::Result<zenoh::Session> {
    let mut config = config.unwrap_or_default();
    config.insert_json5("mode", "\"peer\"")?;
    zenoh::open(config).await
}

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
    callback: Box<dyn Fn(S::Request) -> S::Response + Send + Sync>,
) -> zenoh::Result<ZenohQueryable<S>> {
    require_concrete_key(service)?;
    let queryable = session.declare_queryable(service.to_owned()).await?;
    Ok(ZenohQueryable::new(queryable, callback))
}

/// Struct that adapts zenoh publishers to generated ros interfaces
pub struct ZenohPublisher<T: RosMessage> {
    publisher: Publisher<'static>,
    _marker: PhantomData<T>,
}

impl<T: RosMessage> ZenohPublisher<T> {
    fn new(publisher: Publisher<'static>) -> Self {
        ZenohPublisher {
            publisher,
            _marker: PhantomData,
        }
    }

    pub async fn publish(&self, message: T) -> zenoh::Result<()> {
        let bytes = message.serialize()?;
        self.publisher.put(bytes).await
    }
}

/// Struct that adapts zenoh subscribers to generated ros interfaces
pub struct ZenohSubscriber<T: RosMessage> {
    subscriber: Subscriber<FifoChannelHandler<Sample>>,
    _marker: PhantomData<T>,
}

impl<T: RosMessage> ZenohSubscriber<T> {
    fn new(subscriber: Subscriber<FifoChannelHandler<Sample>>) -> Self {
        ZenohSubscriber {
            subscriber,
            _marker: PhantomData,
        }
    }

    /// waits for next message and tries to deserialize it
    pub async fn recv(&self) -> zenoh::Result<T> {
        let sample = self.subscriber.recv_async().await?;
        let bytes = sample.payload().to_bytes();
        Ok(
            T::deserialize(bytes.as_ref()).map_err(|source| SubscriberDecodeError {
                key: sample.key_expr().to_string(),
                expected_type: T::TYPE_NAME,
                payload_len: bytes.len(),
                source: source.into(),
            })?,
        )
    }
}

#[derive(Debug)]
struct SubscriberDecodeError {
    key: String,
    expected_type: &'static str,
    payload_len: usize,
    source: zenoh::Error,
}

impl std::fmt::Display for SubscriberDecodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "failed to decode {} CDR bytes on `{}` as `{}`: {}",
            self.payload_len, self.key, self.expected_type, self.source
        )
    }
}

impl std::error::Error for SubscriberDecodeError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        Some(self.source.as_ref())
    }
}

/// Struct that adapts zenoh querier to ros interface service clients
pub struct ZenohQuerier<S: RosService> {
    querier: Querier<'static>,
    _marker: PhantomData<S>,
}

impl<S: RosService> ZenohQuerier<S> {
    fn new(querier: Querier<'static>) -> Self {
        ZenohQuerier {
            querier,
            _marker: PhantomData,
        }
    }

    pub async fn send_request(&self, req: S::Request) -> zenoh::Result<S::Response> {
        let bytes = req.serialize()?;
        let reply_recv = self.querier.get().payload(bytes).await?;

        // to maintain single request single response architecture, return just one response to
        // caller
        let reply = reply_recv.recv_async().await?;
        let sample = reply.into_result()?;

        Ok(S::Response::deserialize(
            sample.payload().to_bytes().as_ref(),
        )?)
    }
}

/// Struct that adapts a zenoh queryable to ros interface service servers
pub struct ZenohQueryable<S: RosService> {
    queryable: Queryable<FifoChannelHandler<Query>>,
    callback: Box<dyn Fn(S::Request) -> S::Response + Send + Sync>,
    _marker: PhantomData<S>,
}

impl<S: RosService> ZenohQueryable<S> {
    fn new(
        queryable: Queryable<FifoChannelHandler<Query>>,
        callback: Box<dyn Fn(S::Request) -> S::Response + Send + Sync>,
    ) -> Self {
        ZenohQueryable {
            queryable,
            callback,
            _marker: PhantomData,
        }
    }

    /// waits for next query, runs service callback, and returns S::Response to original query
    pub async fn handle_next(&self) -> zenoh::Result<()> {
        let query = self.queryable.recv_async().await?;
        let payload = query.payload().ok_or("Missing request payload")?;
        let request = S::Request::deserialize(&payload.to_bytes())?;
        let response = (self.callback)(request);
        let response_bytes = response.serialize()?;

        query
            .reply(self.queryable.key_expr(), response_bytes)
            .await?;
        Ok(())
    }
}
