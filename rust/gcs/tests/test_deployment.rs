use agent::{config::AgentConfig, server::AgentServer};
use gcs::{
    deployment::{BrowserDeployment, DeploymentClient, DeploymentProgress},
    ros::{NodeError, RosNode},
};
use pennair_protocol::{MAX_FILE_CHUNK_SIZE, SERVICE_HEALTH};
use ros_interfaces::{agent_msgs::msg::AgentState, pennair_deployment_interfaces::srv};
use std::{fs, path::PathBuf, time::Duration};
use tokio::sync::{mpsc, oneshot};
use tokio::time::timeout;

const TOKEN: &str = "foxglove-deployment-test-token-0123456789";

fn unique_test_root() -> PathBuf {
    std::env::temp_dir().join(format!(
        "pennair-foxglove-deployment-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ))
}

#[tokio::test]
async fn gcs_deploys_through_foxglove_services() {
    let root = unique_test_root();
    let config = AgentConfig {
        agent_name: "air-test".into(),
        token: TOKEN.into(),
        deployment_root: root.clone(),
        build_shell: PathBuf::from("/bin/bash"),
        ros_setup: PathBuf::from("/dev/null"),
        colcon: PathBuf::from("/usr/bin/true"),
        sudo: PathBuf::from("/usr/bin/true"),
        systemctl: PathBuf::from("/usr/bin/true"),
        service_name: "pennair-autonomy.service".into(),
    };
    let mut server = AgentServer::start(12, "127.0.0.1", 0, Some(config))
        .await
        .unwrap();
    let url = format!("ws://127.0.0.1:{}", server.port());
    let (stop_sender, stop_receiver) = oneshot::channel();
    let server_task = tokio::spawn(async move {
        tokio::select! {
            _ = server.spin() => {}
            _ = stop_receiver => {}
        }
        server.stop().await;
    });

    let (node_handle, mut node) = RosNode::new(64);
    let node_task = tokio::spawn(async move { node.spin().await });
    node_handle.connect(&url).await.unwrap();
    assert!(matches!(
        node_handle.connect("ws://127.0.0.1:1").await,
        Err(gcs::ros::NodeError::AlreadyConnected(current_url)) if current_url == url
    ));

    let (telemetry_sender, mut telemetry_receiver) = mpsc::unbounded_channel();
    let telemetry_subscription = timeout(Duration::from_secs(5), async {
        let subscription = node_handle
            .create_subscription::<AgentState>("/agent_12/state", 10, move |message| {
                let _ = telemetry_sender.send(message);
            })
            .await
            .unwrap();
        let telemetry = telemetry_receiver
            .recv()
            .await
            .expect("telemetry channel closed");
        assert!(telemetry.ram_available_bytes <= telemetry.ram_total_bytes);
        subscription
    })
    .await
    .expect("agent telemetry timed out");

    let unauthenticated = node_handle
        .call_service::<srv::Health>(
            SERVICE_HEALTH,
            &srv::Health_Request {
                structure_needs_at_least_one_member: 0,
            },
            Duration::from_secs(2),
        )
        .await;
    assert!(matches!(
        unauthenticated,
        Err(NodeError::ServiceCallFailed(ref message)) if message.contains("authentication_required")
    ));

    let monorepo_config = br#"[deploy]
paths = ["monorepo.toml", "ros_ws/src/package"]
"#;
    let binary_contents: Vec<u8> = (0..MAX_FILE_CHUNK_SIZE + 17)
        .map(|i| (i % 251) as u8)
        .collect();
    let mut deployment = BrowserDeployment::from_named_files(
        vec![
            ("repo/monorepo.toml".into(), monorepo_config.to_vec()),
            ("repo/ros_ws/src/package/a.txt".into(), b"alpha".to_vec()),
            (
                "repo/ros_ws/src/package/b.bin".into(),
                binary_contents.clone(),
            ),
        ],
        true,
    )
    .unwrap();
    let deployment_id = deployment.manifest.deployment_id.clone();

    let mut client = DeploymentClient::authenticate(node_handle.clone(), TOKEN.into())
        .await
        .unwrap();
    let (agent_name, _) = client.health().await.unwrap();
    assert_eq!(agent_name, "air-test");

    let mut first_progress = Vec::new();
    client
        .deploy(&mut deployment, |progress| first_progress.push(progress))
        .await
        .unwrap();
    assert!(matches!(
        first_progress.first(),
        Some(DeploymentProgress::Prepared {
            files: 3,
            required: 3
        })
    ));
    assert!(matches!(
        first_progress.last(),
        Some(DeploymentProgress::Complete { deployment_id: id }) if id == &deployment_id
    ));
    assert_eq!(
        fs::read(root.join("ros_ws/src/package/a.txt")).unwrap(),
        b"alpha"
    );
    assert_eq!(
        fs::read(root.join("ros_ws/src/package/b.bin")).unwrap(),
        binary_contents
    );
    assert_eq!(
        fs::read_to_string(root.join(".pennair/built"))
            .unwrap()
            .trim(),
        deployment_id
    );

    let mut repeat_progress = Vec::new();
    client
        .deploy(&mut deployment, |progress| repeat_progress.push(progress))
        .await
        .unwrap();
    assert!(matches!(
        repeat_progress.first(),
        Some(DeploymentProgress::Prepared { required: 0, .. })
    ));

    drop(telemetry_subscription);
    drop(client);
    drop(node_handle);
    timeout(Duration::from_secs(2), node_task)
        .await
        .expect("node shutdown timed out")
        .unwrap()
        .unwrap();
    stop_sender.send(()).unwrap();
    server_task.await.unwrap();
    fs::remove_dir_all(root).unwrap();
}
