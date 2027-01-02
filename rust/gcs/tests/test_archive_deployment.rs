use agent::agent_transport::{FoxgloveAgentTransport, FoxgloveConfig};
use agent::server::{AgentServer, ArchiveDeploymentConfig};
use bytes::Bytes;
use gcs::{deployment::upload_archive, ros::RosNode};
use ros_interfaces::agent_msgs::msg::AgentState;
use ros_interfaces::deployment_interfaces::srv::{BeginArchiveUpload, BeginArchiveUpload_Request};
use ros_interfaces::upload_interfaces::srv::{UploadChunk, UploadChunk_Request};
use std::{fs, path::Path, process::Command, time::Duration};
use tokio::{sync::oneshot, time::timeout};

#[tokio::test]
async fn sends_one_bundle_to_the_real_pi_installer() {
    let temp = tempfile::tempdir().unwrap();
    let source = temp.path().join("source");
    let root = temp.path().join("pi");
    fs::create_dir_all(source.join("install")).unwrap();
    fs::write(source.join("install/setup.bash"), "# test workspace\n").unwrap();
    let chunk_size = UploadChunk_Request::MAX_CHUNK_SIZE as usize;
    let expected: Vec<u8> = (0..chunk_size + 128 * 1024)
        .scan(12345_u32, |state, _| {
            *state ^= *state << 13;
            *state ^= *state >> 17;
            *state ^= *state << 5;
            Some(*state as u8)
        })
        .collect();
    fs::write(source.join("install/payload.bin"), &expected).unwrap();
    let archive = temp.path().join("fixture.tar.gz");
    assert!(Command::new("tar")
        .env("LC_ALL", "C")
        .args(["-czf"])
        .arg(&archive)
        .args(["-C"])
        .arg(&source)
        .arg(".")
        .status()
        .unwrap()
        .success());
    let bundle = Bytes::from(fs::read(&archive).unwrap());
    assert!(bundle.len() > chunk_size);

    let installer = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../ros_ws/scripts/deploy.sh");
    let config = ArchiveDeploymentConfig::new(root.clone(), installer).unwrap();
    let transport = FoxgloveAgentTransport::connect(
        FoxgloveConfig {
            host: "127.0.0.1".into(),
            port: 0,
        },
        12,
    )
    .await
    .unwrap();
    let url = format!("ws://127.0.0.1:{}", transport.port());
    let mut server = AgentServer::start(transport, config).await.unwrap();
    let (stop, stopped) = oneshot::channel();
    let server_task = tokio::spawn(async move {
        tokio::select! { _ = server.spin() => {}, _ = stopped => {} };
        server.stop().await.unwrap();
    });
    let (node, mut driver) = RosNode::new(16);
    let driver_task = tokio::spawn(async move { driver.spin().await });
    node.connect(&url).await.unwrap();
    let (send_telemetry, mut telemetry) = tokio::sync::mpsc::unbounded_channel();
    let subscription = timeout(Duration::from_secs(5), async {
        let subscription = node
            .create_subscription::<AgentState>("/agent_12/state", 4, move |value| {
                let _ = send_telemetry.send(value);
            })
            .await
            .unwrap();
        telemetry.recv().await.unwrap();
        subscription
    })
    .await
    .unwrap();

    let call_timeout = Duration::from_secs(2);
    let first_chunk = UploadChunk_Request {
        upload_token: [0; 32],
        chunk_offset: 0,
        chunk_bytes: vec![0],
    };
    let response = node
        .call_service_by_type::<UploadChunk>(&first_chunk, call_timeout)
        .await
        .unwrap();
    assert!(!response.success);
    assert!(response.message.contains("Invalid or expired upload token"));

    let response = node
        .call_service_by_type::<BeginArchiveUpload>(
            &BeginArchiveUpload_Request {
                filename: "fixture.tar.gz".into(),
                archive_size_bytes: BeginArchiveUpload_Request::MAX_ARCHIVE_SIZE + 1,
            },
            call_timeout,
        )
        .await
        .unwrap();
    assert!(!response.success);
    assert!(response.message.contains("256 MiB"));
    assert!(!root.exists());

    let read_bundle = async |range: std::ops::Range<u64>| {
        Ok(bundle.slice(range.start as usize..range.end as usize))
    };
    let mut progress = Vec::new();
    upload_archive(
        &node,
        "fixture.tar.gz",
        bundle.len() as u64,
        read_bundle,
        |received| progress.push(received),
    )
    .await
    .unwrap();
    assert_eq!(progress, [chunk_size as u64, bundle.len() as u64]);
    let active = fs::read_link(root.join("current")).unwrap();
    assert_eq!(
        fs::read(active.join("install/payload.bin")).unwrap(),
        expected
    );

    let invalid = Bytes::from_static(b"not a deployment archive");
    assert!(upload_archive(
        &node,
        "bad.tar.gz",
        invalid.len() as u64,
        async |_| Ok(invalid.clone()),
        |_| {},
    )
    .await
    .unwrap_err()
    .contains("Pi installer failed"));
    assert_eq!(fs::read_link(root.join("current")).unwrap(), active);
    assert!(fs::read_dir(root.join(".incoming"))
        .unwrap()
        .next()
        .is_none());

    drop(subscription);
    drop(node);
    timeout(Duration::from_secs(2), driver_task)
        .await
        .unwrap()
        .unwrap()
        .unwrap();
    stop.send(()).unwrap();
    server_task.await.unwrap();
}
