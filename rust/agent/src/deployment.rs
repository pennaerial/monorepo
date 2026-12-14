use crate::{server::ros_service, upload::FileUploads};
use foxglove::websocket::service::Service;
use ros_interfaces::pennair_deployment_interfaces::srv::{
    BeginArchiveUpload, BeginArchiveUpload_Request, BeginArchiveUpload_Response,
};
use std::{
    env,
    path::{Path, PathBuf},
    process::Command,
    sync::Arc,
};

pub struct ArchiveDeploymentConfig {
    deploy_root: PathBuf,
    installer: PathBuf,
}

impl ArchiveDeploymentConfig {
    /// Resolves the installer path before the agent accepts uploads.
    pub fn new(deploy_root: PathBuf, installer: PathBuf) -> Result<Self, String> {
        let installer = installer
            .canonicalize()
            .map_err(|error| format!("Find Pi installer {}: {error}", installer.display()))?;
        if !installer.is_file() {
            return Err("Pi installer must point to deploy.sh.".into());
        }
        Ok(Self {
            deploy_root,
            installer,
        })
    }

    /// Enables uploads when the default installer is present or an installer is configured.
    pub fn from_env() -> Result<Option<Self>, Box<dyn std::error::Error>> {
        let home = env::var_os("HOME").map(PathBuf::from);
        let installer = match env::var_os("PENNAIR_AGENT_INSTALLER") {
            Some(path) => PathBuf::from(path),
            None => {
                let Some(default_path) = home
                    .as_ref()
                    .map(|home| home.join("monorepo/ros_ws/scripts/deploy.sh"))
                else {
                    return Ok(None);
                };
                if !default_path.is_file() {
                    return Ok(None);
                }
                default_path
            }
        };
        let root = env::var_os("PENNAIR_AGENT_ROOT")
            .map(PathBuf::from)
            .or_else(|| home.map(|home| home.join("pennair-deploy")))
            .ok_or("Set HOME or PENNAIR_AGENT_ROOT to locate the deployment directory.")?;
        Ok(Some(Self::new(root, installer)?))
    }
}

/// Validates deployment metadata and tells the shared uploader how to install the file.
pub(crate) fn begin_archive_upload_service(
    name: &str,
    uploads: FileUploads,
    config: ArchiveDeploymentConfig,
) -> Service {
    let config = Arc::new(config);
    ros_service::<BeginArchiveUpload>(name, move |client_id, request| {
        if request.filename.len() > 128 || !request.filename.ends_with(".tar.gz") {
            return Err("Choose a .tar.gz bundle with a valid filename.".into());
        }
        if request.archive_size_bytes == 0
            || request.archive_size_bytes > BeginArchiveUpload_Request::MAX_ARCHIVE_SIZE
        {
            return Err("Choose a bundle between 1 byte and 256 MiB.".into());
        }

        let install_config = Arc::clone(&config);
        let max_chunk_bytes = uploads.begin(
            client_id.into(),
            &config.deploy_root.join(".incoming"),
            &request.filename,
            request.archive_size_bytes,
            move |path| install_archive(&install_config, path),
        )?;
        Ok(BeginArchiveUpload_Response { max_chunk_bytes })
    })
}

fn install_archive(config: &ArchiveDeploymentConfig, archive: &Path) -> Result<(), String> {
    let installer_output = Command::new("bash")
        .arg(&config.installer)
        .arg("--archive")
        .arg(archive)
        .env("DEPLOY_ROOT", &config.deploy_root)
        .output()
        .map_err(|error| format!("Run Pi installer: {error}"))?;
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
