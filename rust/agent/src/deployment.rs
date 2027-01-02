use crate::upload::UploadManager;
use ros_interfaces::deployment_interfaces::srv::{
    BeginArchiveUpload_Request, BeginArchiveUpload_Response,
};
use std::{
    env,
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::Arc,
};

#[derive(Debug, Clone)]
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

    /// Loads and validates the archive deployment configuration.
    pub fn from_env() -> Result<Self, String> {
        let home = env::var_os("HOME").map(PathBuf::from);
        let installer = env::var_os("AGENT_INSTALLER")
            .map(PathBuf::from)
            .or_else(|| {
                home.as_ref()
                    .map(|home| home.join("monorepo/ros_ws/scripts/deploy.sh"))
            })
            .ok_or("Set HOME or AGENT_INSTALLER to locate the deployment installer.")?;

        let root = env::var_os("AGENT_DEPLOY_ROOT")
            .map(PathBuf::from)
            .or_else(|| home.map(|home| home.join("pennair-deploy")))
            .ok_or("Set HOME or AGENT_DEPLOY_ROOT to locate the deployment directory.")?;

        Self::new(root, installer)
    }
}

fn archive_failure(
    request: &BeginArchiveUpload_Request,
    message: impl Into<String>,
) -> BeginArchiveUpload_Response {
    let message = message.into();
    tracing::warn!(
        filename = ?request.filename,
        size_bytes = request.archive_size_bytes,
        reason = %message,
        "Archive upload rejected"
    );

    BeginArchiveUpload_Response {
        success: false,
        message,
        upload_token: [0; 32],
        max_chunk_bytes: 0,
    }
}

/// Validates deployment metadata and tells the shared uploader how to install the file.
pub(crate) async fn archive_upload_callback(
    request: BeginArchiveUpload_Request,
    uploads: UploadManager,
    config: ArchiveDeploymentConfig,
) -> BeginArchiveUpload_Response {
    tracing::info!(
        installer = %config.installer.display(),
        deploy_root = %config.deploy_root.display(),
        "Archive deployment configured"
    );
    let config = Arc::new(config);

    // Validate deployment metadata.
    if request.filename.len() > 128 || !request.filename.ends_with(".tar.gz") {
        return archive_failure(
            &request,
            "Archive filename must end in .tar.gz and be at most 128 bytes long.",
        );
    }

    if request.archive_size_bytes == 0 {
        return archive_failure(&request, "Archive is empty. Choose a nonempty archive.");
    }

    if request.archive_size_bytes > BeginArchiveUpload_Request::MAX_ARCHIVE_SIZE {
        return archive_failure(
            &request,
            format!(
                "Archive size of {} bytes exceeds the {} MiB limit.",
                request.archive_size_bytes,
                BeginArchiveUpload_Request::MAX_ARCHIVE_SIZE / (1024 * 1024),
            ),
        );
    }

    // Generate a random upload token.
    let mut upload_token = [0u8; 32];
    if let Err(e) = getrandom::fill(&mut upload_token) {
        return archive_failure(&request, format!("Failed to generate an upload token: {e}"));
    }

    let install_config = Arc::clone(&config);

    // Prepare the staging directory and register the installer.
    let max_chunk_bytes = match uploads.begin(
        upload_token,
        &config.deploy_root.join(".incoming"),
        &request.filename,
        request.archive_size_bytes,
        move |path| install_archive(&install_config, path),
    ) {
        Ok(bytes) => bytes,
        Err(e) => return archive_failure(&request, format!("Cannot start archive upload: {e}")),
    };

    tracing::info!(
        filename = ?request.filename,
        size_bytes = request.archive_size_bytes,
        max_chunk_bytes,
        "Archive upload accepted"
    );

    BeginArchiveUpload_Response {
        success: true,
        message: "Archive upload accepted.".into(),
        upload_token,
        max_chunk_bytes,
    }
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
