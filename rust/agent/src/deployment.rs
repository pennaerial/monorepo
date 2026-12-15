use crate::{server::ros_service, upload::UploadManager};
use foxglove::websocket::service::Service;
use ros_interfaces::deployment_interfaces::srv::{
    BeginArchiveUpload, BeginArchiveUpload_Request, BeginArchiveUpload_Response,
};
use std::{
    env,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::Arc,
};

pub struct ArchiveDeploymentConfig {
    deploy_root: PathBuf,
    installer: PathBuf,
}

impl ArchiveDeploymentConfig {
    /// Validates the installer path before the agent accepts uploads.
    pub fn new(deploy_root: PathBuf, installer: PathBuf) -> Result<Self, String> {
        let installer = installer
            .canonicalize()
            .map_err(|error| format!("Find Pi installer {}: {error}", installer.display()))?;
        if !installer.is_file() {
            return Err("Pi installer must point to deploy.sh.".into());
        }

        // can skip deploy_root validation because UploadManager handles creating necessary
        // directories

        Ok(Self {
            deploy_root,
            installer,
        })
    }

    /// Enables uploads when the default installer is present or an installer is configured.
    pub fn from_env() -> Result<Option<Self>, Box<dyn std::error::Error>> {
        let home = env::var_os("HOME").map(PathBuf::from);
        let installer = match env::var_os("AGENT_INSTALLER") {
            Some(path) => PathBuf::from(path),
            None => {
                let Some(default_path) = home
                    .as_ref()
                    .map(|home| home.join("monorepo/ros_ws/scripts/deploy.sh"))
                else {
                    tracing::info!("Archive deployment disabled (no HOME or AGENT_INSTALLER)");
                    return Ok(None);
                };
                if !default_path.is_file() {
                    tracing::info!(
                        path = %default_path.display(),
                        "Archive deployment disabled (default installer unavailable)"
                    );
                    return Ok(None);
                }
                default_path
            }
        };
        let root = env::var_os("AGENT_DEPLOY_ROOT")
            .map(PathBuf::from)
            .or_else(|| home.map(|home| home.join("pennair-deploy")))
            .ok_or("Set HOME or AGENT_DEPLOY_ROOT to locate the deployment directory.")?;
        Ok(Some(Self::new(root, installer)?))
    }
}

/// Validates deployment metadata and tells the shared uploader how to install the file.
pub(crate) fn begin_archive_upload_service(
    name: &str,
    uploads: UploadManager,
    config: ArchiveDeploymentConfig,
) -> Service {
    tracing::info!(
        installer = %config.installer.display(),
        deploy_root = %config.deploy_root.display(),
        "Archive deployment configured"
    );
    let config = Arc::new(config);
    ros_service::<BeginArchiveUpload>(name, move |client_id, request| {
        let connection_id = u32::from(client_id);

        // validatte deployment metadata
        if request.filename.len() > 128 || !request.filename.ends_with(".tar.gz") {
            tracing::warn!(connection_id, "Invalid archive filename");
            return Err("Choose a .tar.gz bundle with a valid filename.".into());
        }
        if request.archive_size_bytes == 0
            || request.archive_size_bytes > BeginArchiveUpload_Request::MAX_ARCHIVE_SIZE
        {
            tracing::warn!(
                connection_id,
                size_bytes = request.archive_size_bytes,
                "Invalid archive size"
            );
            return Err("Choose a bundle between 1 byte and 256 MiB.".into());
        }

        // moved into completion closure later
        let install_config = Arc::clone(&config);

        // try starting new file upload with UploadManager
        let max_chunk_bytes = uploads.begin(
            connection_id,
            &config.deploy_root.join(".incoming"),
            &request.filename,
            request.archive_size_bytes,
            move |path| install_archive(&install_config, path),
        )?;
        Ok(BeginArchiveUpload_Response { max_chunk_bytes })
    })
}

/// Runs the install archive script (deploy.sh)
fn install_archive(config: &ArchiveDeploymentConfig, archive: &Path) -> Result<(), String> {
    // Allow three minutes for installation and ten seconds for graceful shutdown.
    let installer_output = Command::new("timeout")
        .arg("--kill-after=10s")
        .arg("3m")
        .arg("bash")
        .arg(&config.installer)
        .arg("--archive")
        .arg(archive)
        .env("DEPLOY_ROOT", &config.deploy_root)
        .stdout(Stdio::inherit())
        .output()
        .map_err(|error| format!("Run Pi installer: {error}"))?;

    if installer_output.status.code() == Some(124) {
        return Err("Pi installer timed out after 3 minutes.".into());
    }

    if !installer_output.status.success() {
        let stderr = String::from_utf8_lossy(&installer_output.stderr);
        let detail = stderr.chars().take(1024).collect::<String>();
        return Err(format!(
            "Pi installer failed ({}): {}",
            installer_output.status,
            detail.trim()
        ));
    }
    Ok(())
}
