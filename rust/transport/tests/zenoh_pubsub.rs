use std::io;
use std::time::Duration;

use ros_interfaces::std_msgs::msg::{Float64, Int32};
use tokio::time::timeout;
use transport::zenoh_transport::{create_publisher, create_subscriber, open_peer};

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn publisher_and_subscriber_round_trip_ros_message() -> zenoh::Result<()> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    let session = open_peer(Some(config)).await?;

    let key = "tests/zenoh_transport/int32";
    let subscriber = create_subscriber::<Int32>(&session, key).await?;
    let publisher = create_publisher::<Int32>(&session, key).await?;

    publisher.publish(Int32 { data: -42 }).await?;
    let received = timeout(Duration::from_secs(5), subscriber.recv())
        .await
        .expect("timed out waiting for the published ROS message")?;

    assert_eq!(received, Int32 { data: -42 });
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn subscriber_rejects_payload_too_short_for_its_ros_type() -> zenoh::Result<()> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    let session = open_peer(Some(config)).await?;

    let key = "tests/zenoh_transport/type_mismatch";
    let subscriber = create_subscriber::<Float64>(&session, key).await?;
    let publisher = create_publisher::<Int32>(&session, key).await?;

    publisher.publish(Int32 { data: -42 }).await?;
    let error = timeout(Duration::from_secs(5), subscriber.recv())
        .await
        .expect("timed out waiting for the published ROS message")
        .expect_err("an Int32 payload is too short to decode as Float64");
    let diagnostic = error.to_string();
    assert!(
        diagnostic.starts_with(&format!(
            "failed to decode 8 CDR bytes on `{key}` as `std_msgs/msg/Float64`:"
        )),
        "{diagnostic}"
    );
    let io_error = error
        .source()
        .and_then(|source| source.source())
        .and_then(|source| source.downcast_ref::<io::Error>());
    assert_eq!(
        io_error.map(io::Error::kind),
        Some(io::ErrorKind::UnexpectedEof)
    );
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn typed_pubsub_rejects_wildcard_keys() -> zenoh::Result<()> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    let session = open_peer(Some(config)).await?;

    for key in ["agents/*/state", "agents/**", "agents/uav$*/state"] {
        let publisher = create_publisher::<Int32>(&session, key).await.err();
        let subscriber = create_subscriber::<Int32>(&session, key).await.err();
        let expected = format!("typed ROS operations require a concrete Zenoh key, got `{key}`");

        for (factory, error) in [("publisher", publisher), ("subscriber", subscriber)] {
            assert_eq!(
                error.map(|err| err.to_string()).as_deref(),
                Some(expected.as_str()),
                "{factory} with `{key}`"
            );
        }
    }
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn subscriber_recovers_after_a_malformed_sample() -> zenoh::Result<()> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    let session = open_peer(Some(config)).await?;
    let key = "tests/zenoh_transport/malformed_sample";
    let subscriber = create_subscriber::<Int32>(&session, key).await?;
    let publisher = create_publisher::<Int32>(&session, key).await?;

    session.put(key, vec![0_u8, 1, 0, 0]).await?;
    let error = timeout(Duration::from_secs(5), subscriber.recv())
        .await
        .expect("timed out waiting for the malformed sample")
        .expect_err("a CDR header alone should not decode as Int32");
    let io_error = error
        .source()
        .and_then(|source| source.source())
        .and_then(|source| source.downcast_ref::<io::Error>());
    assert_eq!(
        io_error.map(io::Error::kind),
        Some(io::ErrorKind::UnexpectedEof)
    );

    publisher.publish(Int32 { data: 42 }).await?;
    let received = timeout(Duration::from_secs(5), subscriber.recv())
        .await
        .expect("timed out waiting for the valid sample")?;
    assert_eq!(received, Int32 { data: 42 });
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn concrete_subscriptions_receive_only_their_own_keys() -> zenoh::Result<()> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    let session = open_peer(Some(config)).await?;
    let first_key = "agents/1/state";
    let second_key = "agents/2/state";
    let first_subscriber = create_subscriber::<Int32>(&session, first_key).await?;
    let second_subscriber = create_subscriber::<Int32>(&session, second_key).await?;
    let first_publisher = create_publisher::<Int32>(&session, first_key).await?;
    let second_publisher = create_publisher::<Int32>(&session, second_key).await?;

    timeout(Duration::from_secs(5), async {
        for sequence in [1, 2] {
            first_publisher.publish(Int32 { data: sequence }).await?;
            second_publisher.publish(Int32 { data: -sequence }).await?;
        }
        for sequence in [1, 2] {
            assert_eq!(first_subscriber.recv().await?, Int32 { data: sequence });
            assert_eq!(second_subscriber.recv().await?, Int32 { data: -sequence });
        }
        Ok(())
    })
    .await
    .expect("timed out waiting for samples on both concrete keys")
}
