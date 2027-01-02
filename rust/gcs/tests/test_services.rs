mod testutils;

use gcs::ros::{NodeError, RosNode};
use ros_interfaces::example_interfaces::srv::{
    AddTwoInts, AddTwoInts_Request, AddTwoInts_Response,
};
use testutils::RosInterfaceServer;
use tokio::time::{timeout, Duration};

#[tokio::test]
async fn service_adds_two_ints() {
    let server = RosInterfaceServer::start().await.unwrap(); // create mock server

    // Add AddTwoInts service server, with expected (2, 3) request input
    server
        .add_ros_service::<AddTwoInts>("/add_two_ints", |request| {
            assert_eq!((request.a, request.b), (2, 3));
            AddTwoInts_Response {
                sum: request.a + request.b,
            }
        })
        .unwrap();

    // create RosNode and pin in task
    let (handle, mut node) = RosNode::new(64);
    let task = tokio::spawn(async move { node.spin().await });

    // bound follow async block for 2 seconds
    timeout(Duration::from_secs(2), async {
        handle.connect(&server.url()).await.unwrap();
        let request = AddTwoInts_Request { a: 2, b: 3 };
        let response = loop {
            match handle
                .call_service::<AddTwoInts>("/add_two_ints", &request, Duration::from_secs(1))
                .await
            {
                // Connection can finish before the node processes the advertisement.
                Err(NodeError::ServiceNotAdvertised(_)) => tokio::task::yield_now().await,
                result => break result.unwrap(),
            }
        };
        assert_eq!(response.sum, 5);

        let response = handle
            .call_service_by_type::<AddTwoInts>(&request, Duration::from_secs(1))
            .await
            .unwrap();
        assert_eq!(response.sum, 5);

        server
            .add_ros_service::<AddTwoInts>("/other_add_two_ints", |request| AddTwoInts_Response {
                sum: request.a + request.b,
            })
            .unwrap();
        loop {
            match handle
                .call_service::<AddTwoInts>("/other_add_two_ints", &request, Duration::from_secs(1))
                .await
            {
                Err(NodeError::ServiceNotAdvertised(_)) => tokio::task::yield_now().await,
                result => {
                    assert_eq!(result.unwrap().sum, 5);
                    break;
                }
            }
        }
        assert!(matches!(
            handle
                .call_service_by_type::<AddTwoInts>(&request, Duration::from_secs(1))
                .await,
            Err(NodeError::AmbiguousServiceType(_))
        ));
    })
    .await
    .expect("service call timed out");

    // shutdown safely
    // Close the command channel and wait for the node to exit.
    drop(handle);
    timeout(Duration::from_secs(2), task)
        .await
        .expect("node shutdown timed out")
        .unwrap()
        .unwrap();
    server.stop().await;
}

#[tokio::test]
async fn peer_disconnect_fails_in_flight_service_call() {
    use std::sync::Arc;
    use tokio::sync::Notify;

    // The test deadline is shorter than the service call's own deadline.
    timeout(Duration::from_secs(5), async {
        let server = RosInterfaceServer::start().await.unwrap();
        let request_received = Arc::new(Notify::new());
        let release_response = Arc::new(Notify::new());

        // Signal when the request arrives and hold the response until shutdown.
        server
            .add_ros_service_async::<AddTwoInts, _>("/add_two_ints", {
                let request_received = Arc::clone(&request_received);
                let release_response = Arc::clone(&release_response);
                move |request| {
                    let request_received = Arc::clone(&request_received);
                    let release_response = Arc::clone(&release_response);
                    async move {
                        request_received.notify_one();
                        release_response.notified().await;
                        AddTwoInts_Response {
                            sum: request.a + request.b,
                        }
                    }
                }
            })
            .unwrap();

        let (handle, mut node) = RosNode::new(64);
        let task = tokio::spawn(async move { node.spin().await });
        handle.connect(&server.url()).await.unwrap();

        // Retry until the node has processed the service advertisement.
        let call = async {
            let request = AddTwoInts_Request { a: 2, b: 3 };
            loop {
                match handle
                    .call_service::<AddTwoInts>("/add_two_ints", &request, Duration::from_secs(30))
                    .await
                {
                    Err(NodeError::ServiceNotAdvertised(_)) => tokio::task::yield_now().await,
                    result => break result,
                }
            }
        };

        // Stop the bridge only after the service handler confirms the call is in flight.
        let shutdown = async {
            request_received.notified().await;
            server.stop().await;
            release_response.notify_one();
        };
        let (result, ()) = tokio::join!(call, shutdown);
        assert!(matches!(result, Err(NodeError::Disconnected)), "{result:?}");

        drop(handle);
        task.await.unwrap().unwrap();
    })
    .await
    .expect("peer disconnect did not resolve the in-flight service call");
}
