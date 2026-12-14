use std::io;
use std::sync::{
    Arc,
    atomic::{AtomicUsize, Ordering},
};
use std::time::Duration;

use ros_interfaces::example_interfaces::srv::{
    AddTwoInts, AddTwoInts_Request, AddTwoInts_Response,
};
use ros_interfaces::std_srvs::srv::Trigger;
use tokio::time::timeout;
use transport::zenoh_transport::{create_querier, create_queryable, open_peer};

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn typed_service_factories_reject_wildcard_keys() -> zenoh::Result<()> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    let session = open_peer(Some(config)).await?;

    for key in ["agents/*/trigger", "agents/**", "agents/uav$*/trigger"] {
        let querier = create_querier::<Trigger>(&session, key, None).await.err();
        let queryable = create_queryable::<Trigger>(
            &session,
            key,
            Box::new(|_| unreachable!("wildcard queryable should not receive requests")),
        )
        .await
        .err();
        let expected = format!("typed ROS operations require a concrete Zenoh key, got `{key}`");

        for (factory, error) in [("querier", querier), ("queryable", queryable)] {
            let diagnostic = error.map(|err| err.to_string());
            assert_eq!(
                diagnostic.as_deref(),
                Some(expected.as_str()),
                "{factory} with `{key}`"
            );
        }
    }
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn add_two_ints_round_trips_request_and_response() -> zenoh::Result<()> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    let session = open_peer(Some(config)).await?;

    let key = "tests/zenoh_transport/add_two_ints";
    let queryable = create_queryable::<AddTwoInts>(
        &session,
        key,
        Box::new(|request| AddTwoInts_Response {
            sum: request.a + request.b,
        }),
    )
    .await?;
    let querier = create_querier::<AddTwoInts>(&session, key, None).await?;

    let request = AddTwoInts_Request { a: 2, b: 3 };
    let ((), response) = timeout(Duration::from_secs(5), async {
        tokio::try_join!(queryable.handle_next(), querier.send_request(request))
    })
    .await
    .expect("timed out waiting for the AddTwoInts round trip")?;

    assert_eq!(response, AddTwoInts_Response { sum: 5 });
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn service_request_returns_error_when_no_server_is_available() -> zenoh::Result<()> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    let session = open_peer(Some(config)).await?;

    let key = "tests/zenoh_transport/no_server";
    let querier = create_querier::<AddTwoInts>(&session, key, None).await?;
    let request = AddTwoInts_Request { a: 2, b: 3 };

    timeout(Duration::from_secs(1), querier.send_request(request))
        .await
        .expect("request with no server should finish without timing out")
        .expect_err("request with no server should return an error");
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn queryable_recovers_after_a_malformed_request() -> zenoh::Result<()> {
    let session = open_isolated_session().await?;
    let key = "tests/zenoh_transport/malformed_request";
    let callback_count = Arc::new(AtomicUsize::new(0));
    let handler_count = Arc::clone(&callback_count);
    let queryable = create_queryable::<AddTwoInts>(
        &session,
        key,
        Box::new(move |request| {
            handler_count.fetch_add(1, Ordering::Relaxed);
            AddTwoInts_Response {
                sum: request.a + request.b,
            }
        }),
    )
    .await?;

    let _replies = session.get(key).payload(CDR_HEADER_ONLY.to_vec()).await?;
    let error = timeout(Duration::from_secs(5), queryable.handle_next())
        .await
        .expect("timed out waiting for the malformed request")
        .expect_err("the queryable should reject a request with no CDR body");
    assert_unexpected_eof(&error);
    assert_eq!(callback_count.load(Ordering::Relaxed), 0);

    let querier = create_querier::<AddTwoInts>(&session, key, None).await?;
    let request = AddTwoInts_Request { a: 2, b: 3 };
    let ((), response) = timeout(Duration::from_secs(5), async {
        tokio::try_join!(queryable.handle_next(), querier.send_request(request))
    })
    .await
    .expect("timed out waiting for the valid request and reply")?;

    assert_eq!(response, AddTwoInts_Response { sum: 5 });
    assert_eq!(callback_count.load(Ordering::Relaxed), 1);
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn querier_rejects_a_malformed_response() -> zenoh::Result<()> {
    let session = open_isolated_session().await?;
    let key = "tests/zenoh_transport/malformed_response";
    let raw_queryable = session.declare_queryable(key).await?;
    let querier = create_querier::<AddTwoInts>(&session, key, None).await?;
    let request = AddTwoInts_Request { a: 2, b: 3 };

    let (reply_result, response_result) = timeout(Duration::from_secs(5), async {
        let reply = async {
            let query = raw_queryable.recv_async().await?;
            query.reply(key, CDR_HEADER_ONLY.to_vec()).await
        };
        tokio::join!(reply, querier.send_request(request))
    })
    .await
    .expect("timed out waiting for the malformed response");

    reply_result?;
    let error = response_result.expect_err("the querier should reject a response with no CDR body");
    assert_unexpected_eof(&error);
    Ok(())
}

#[tokio::test(flavor = "multi_thread", worker_threads = 1)]
async fn service_request_times_out_when_server_does_not_reply() -> zenoh::Result<()> {
    let session = open_isolated_session().await?;
    let key = "tests/zenoh_transport/unanswered_request";
    let raw_queryable = session.declare_queryable(key).await?;
    let querier =
        create_querier::<AddTwoInts>(&session, key, Some(Duration::from_millis(100))).await?;
    let request = AddTwoInts_Request { a: 2, b: 3 };

    // join! retains the received query until the client finishes waiting.
    let (received, response) = timeout(Duration::from_secs(5), async {
        tokio::join!(raw_queryable.recv_async(), querier.send_request(request))
    })
    .await
    .expect("Zenoh did not finish the request within the test deadline");
    let _unanswered_query = received?;

    let error = response.expect_err("the unanswered request should time out");
    let reply_error = error
        .downcast_ref::<zenoh::query::ReplyError>()
        .expect("Zenoh should return a timeout reply error");
    assert_eq!(reply_error.payload().to_bytes().as_ref(), b"Timeout");
    Ok(())
}

const CDR_HEADER_ONLY: [u8; 4] = [0, 1, 0, 0];

async fn open_isolated_session() -> zenoh::Result<zenoh::Session> {
    let mut config = zenoh::Config::default();
    config.insert_json5("scouting/multicast/enabled", "false")?;
    config.insert_json5("listen/endpoints", "[]")?;
    open_peer(Some(config)).await
}

fn assert_unexpected_eof(error: &zenoh::Error) {
    let source = error
        .source()
        .and_then(|source| source.downcast_ref::<io::Error>());
    assert_eq!(
        source.map(io::Error::kind),
        Some(io::ErrorKind::UnexpectedEof)
    );
}
