use crate::agent_transport::AgentTransport;
use crate::deployment::archive_upload_callback;
use crate::timer::Timer;
use crate::upload::UploadManager;
use ros_interfaces::agent_msgs::msg::AgentState;
use ros_interfaces::deployment_interfaces::srv::BeginArchiveUpload;
use ros_interfaces::upload_interfaces::srv::UploadChunk;
use std::error::Error;
use sysinfo;
use tokio::time::Duration;
use transport::Publisher;

pub use crate::deployment::ArchiveDeploymentConfig;

pub struct AgentServer<A: AgentTransport> {
    system: sysinfo::System,
    transport: A,
    state_publisher: A::Publisher<AgentState>,
    state_timer: Timer,
    _begin_deployment_service: A::Service<BeginArchiveUpload>,
    _deployment_upload_service: A::Service<UploadChunk>,
    uploads: UploadManager,
    upload_cleanup_timer: Timer,
}

impl<A: AgentTransport> AgentServer<A> {
    pub async fn start(transport: A) -> Result<Self, Box<dyn Error>> {
        tracing::info!(namespace = transport.namespace(), "Starting agent");
        let system = sysinfo::System::new()?;

        // Publish agent state every 500 ms.
        let state_publisher = transport.create_publisher::<AgentState>("state").await?;

        let uploads = UploadManager::default();
        let archive_config = ArchiveDeploymentConfig::from_env()?;
        let begin_deployment_service = {
            let uploads = uploads.clone();

            transport
                .create_service("begin_archive_deployment", move |request| {
                    archive_upload_callback(request, uploads.clone(), archive_config.clone())
                })
                .await?
        };

        let deployment_upload_service = {
            let uploads = uploads.clone();
            transport
                .create_service("upload_archive", move |request| {
                    uploads.clone().upload_chunk_callback(request)
                })
                .await?
        };

        let state_timer = Timer::new(Duration::from_millis(500));
        let upload_cleanup_timer = Timer::new(Duration::from_secs(3));

        Ok(Self {
            system,
            transport,
            state_publisher,
            _begin_deployment_service: begin_deployment_service,
            _deployment_upload_service: deployment_upload_service,
            state_timer,
            uploads,
            upload_cleanup_timer,
        })
    }

    pub async fn spin(&mut self) {
        loop {
            tokio::select! {
                _ = self.state_timer.tick() => {
                    if let Err(e) = self.publish_state().await {
                        tracing::error!(error = %e, "Failed to publish agent state");
                    }
                },
                // periodically clean up file upload state
                _ = self.upload_cleanup_timer.tick() => {
                    self.uploads.discard_idle_upload();
                }
            }
        }
    }

    async fn publish_state(&mut self) -> transport::Result<()> {
        self.system.refresh_cpu_usage();
        self.system.refresh_memory();

        let temperature = read_soc_temperature().await;
        let uptime = sysinfo::System::uptime().ok();

        let msg = AgentState {
            uptime_seconds_valid: uptime.is_some(),
            uptime_seconds: uptime.unwrap_or(0),
            cpu_usage_percent: self.system.global_cpu_usage(),
            ram_total_bytes: self.system.total_memory(),
            ram_available_bytes: self.system.available_memory(),

            soc_temperature_valid: temperature.is_some(),
            soc_temperature_celsius: temperature.unwrap_or(0.0),

            // TODO: invalidate when on dev machine, use vgencmd on pi hardware
            undervoltage_status_valid: true,
            undervoltage_since_boot: false,
            undervoltage_active: false,
        };
        self.state_publisher.publish_async(msg).await
    }

    pub async fn stop(self) -> transport::Result<()> {
        drop(self._begin_deployment_service);
        drop(self._deployment_upload_service);
        drop(self.state_publisher);
        self.transport.stop().await
    }
}

async fn read_soc_temperature() -> Option<f32> {
    let text = tokio::fs::read_to_string("/sys/class/thermal/thermal_zone0/temp")
        .await
        .ok()?;
    let millidegrees = text.trim().parse::<i32>().ok()?;
    Some(millidegrees as f32 / 1000.0)
}
