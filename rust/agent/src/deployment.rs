use crate::archive_auth::archive_chunk_mac;
use crate::server::ros_service;
use foxglove::websocket::service::{ClientId, Service};
use hmac::Mac;
use ros_interfaces::pennair_deployment_interfaces::srv::{
    GetUploadId, GetUploadId_Request, GetUploadId_Response, UploadArchive, UploadArchive_Request,
    UploadArchive_Response,
};
use std::{
    collections::HashMap,
    env, fs,
    io::Write,
    path::PathBuf,
    process::Command,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
use tempfile::TempDir;

const UPLOAD_ID_LIFETIME: Duration = Duration::from_secs(30);
const UPLOAD_IDLE_LIMIT: Duration = Duration::from_secs(120);
const MAX_PENDING_UPLOAD_IDS: usize = 256;

pub struct ArchiveDeploymentConfig {
    token: String,
    deploy_root: PathBuf,
    installer: PathBuf,
}

impl ArchiveDeploymentConfig {
    /// Checks the token length and resolves the installer path before the agent accepts uploads.
    pub fn new(token: String, deploy_root: PathBuf, installer: PathBuf) -> Result<Self, String> {
        if token.len() < UploadArchive_Request::MIN_TOKEN_SIZE as usize {
            return Err("PENNAIR_AGENT_TOKEN must have at least 32 bytes.".into());
        }
        let installer = installer
            .canonicalize()
            .map_err(|error| format!("Find Pi installer {}: {error}", installer.display()))?;
        if !installer.is_file() {
            return Err("Pi installer must point to deploy.sh.".into());
        }
        Ok(Self {
            token,
            deploy_root,
            installer,
        })
    }

    /// Reads the deployment settings. An unset token leaves archive uploads disabled.
    pub fn from_env() -> Result<Option<Self>, Box<dyn std::error::Error>> {
        let token = match env::var("PENNAIR_AGENT_TOKEN") {
            Ok(token) => token,
            Err(env::VarError::NotPresent) => return Ok(None),
            Err(error) => return Err(error.into()),
        };
        let home = PathBuf::from(env::var_os("HOME").ok_or("HOME is required for deployment")?);
        let root = env::var_os("PENNAIR_AGENT_ROOT")
            .map(PathBuf::from)
            .unwrap_or_else(|| home.join("pennair-deploy"));
        let installer = env::var_os("PENNAIR_AGENT_INSTALLER")
            .map(PathBuf::from)
            .unwrap_or_else(|| home.join("monorepo/ros_ws/scripts/deploy.sh"));
        Ok(Some(Self::new(token, root, installer)?))
    }
}

/// Tracks upload authentication, the current transfer, and installation on the Pi.
#[derive(Default)]
struct ArchiveDeploymentState {
    /// One random ID per Foxglove connection, ready to authenticate the
    /// first chunk of its next upload. The first chunk claims the ID for that upload.
    /// Unused IDs expire after 30 seconds.
    pending_upload_ids: HashMap<ClientId, IssuedUploadId>,
    /// The one archive currently being written to a temporary file.
    active_upload: Option<IncomingArchive>,
    /// Set while the installer runs for a completed upload. The agent rejects
    /// upload requests until the installer finishes.
    installation_in_progress: bool,
}

struct IssuedUploadId {
    bytes: [u8; 32],
    issued_at: Instant,
}

impl ArchiveDeploymentState {
    /// Drops a stalled upload and removes its temporary archive after two minutes without a chunk.
    fn discard_idle_upload(&mut self) {
        if self
            .active_upload
            .as_ref()
            .is_some_and(|upload| upload.last_chunk_at.elapsed() >= UPLOAD_IDLE_LIMIT)
        {
            self.active_upload = None;
        }
    }
}

struct IncomingArchive {
    client_id: ClientId,
    filename: String,
    archive_size_bytes: u64,
    bytes_received: u64,
    /// Random ID the agent uses to verify each chunk's HMAC for this upload.
    upload_id: [u8; 32],
    last_chunk_at: Instant,
    staging_directory: TempDir,
    archive_file: fs::File,
}

#[derive(Default)]
pub(crate) struct ArchiveUploads(Arc<Mutex<ArchiveDeploymentState>>);

impl ArchiveUploads {
    /// Exposes two Foxglove services that share the same upload state.
    /// The first gives the caller a random upload ID. The second receives the file in chunks.
    pub(crate) fn services(&self, config: ArchiveDeploymentConfig) -> Vec<Service> {
        let deployment_state = Arc::clone(&self.0);
        let upload_id_service_state = Arc::clone(&deployment_state);
        vec![
            ros_service::<GetUploadId>(GetUploadId_Request::SERVICE_NAME, move |client_id, _| {
                let mut deployment_state = upload_id_service_state.lock().unwrap();
                deployment_state
                    .pending_upload_ids
                    .retain(|_, issued| issued.issued_at.elapsed() < UPLOAD_ID_LIFETIME);
                if deployment_state.pending_upload_ids.len() >= MAX_PENDING_UPLOAD_IDS
                    && !deployment_state.pending_upload_ids.contains_key(&client_id)
                {
                    return Err("Too many pending deployment requests. Try again shortly.".into());
                }
                let upload_id = rand::random();
                deployment_state.pending_upload_ids.insert(
                    client_id,
                    IssuedUploadId {
                        bytes: upload_id,
                        issued_at: Instant::now(),
                    },
                );
                Ok(GetUploadId_Response { upload_id })
            }),
            ros_service::<UploadArchive>(
                UploadArchive_Request::SERVICE_NAME,
                move |client_id, request| {
                    receive_archive_chunk(&deployment_state, &config, client_id, request)
                },
            ),
        ]
    }

    /// Called by the agent's timer so a stalled upload is removed even if no client sends another chunk.
    pub(crate) fn discard_idle_upload(&self) {
        let mut state = self.0.lock().unwrap();
        state.discard_idle_upload();
    }
}

/// Checks the caller and chunk, then appends it to a temporary archive.
/// Each reply reports the total bytes written. The final reply also confirms
/// that the Pi installer succeeded.
fn receive_archive_chunk(
    deployment_state: &Mutex<ArchiveDeploymentState>,
    config: &ArchiveDeploymentConfig,
    client_id: ClientId,
    request: UploadArchive_Request,
) -> Result<UploadArchive_Response, String> {
    if request.filename.len() > 128
        || !request.filename.ends_with(".tar.gz")
        || request
            .filename
            .chars()
            .any(|c| matches!(c, '/' | '\\') || c.is_control())
    {
        return Err("Choose a .tar.gz bundle with a valid filename.".into());
    }
    let chunk_end = request
        .chunk_offset
        .checked_add(request.chunk_bytes.len() as u64);
    if request.archive_size_bytes == 0
        || request.archive_size_bytes > UploadArchive_Request::MAX_ARCHIVE_SIZE
        || request.chunk_bytes.is_empty()
        || request.chunk_bytes.len() > UploadArchive_Request::MAX_CHUNK_SIZE as usize
        || chunk_end.is_none_or(|end| end > request.archive_size_bytes)
    {
        return Err("Archive size or chunk exceeds the upload limits.".into());
    }

    let mut upload_state = deployment_state.lock().unwrap();
    if upload_state.installation_in_progress {
        return Err("The Pi is installing another bundle.".into());
    }
    upload_state.discard_idle_upload();
    if request.chunk_offset == 0 {
        // Claim the ID issued to this connection before creating the temporary file.
        let issued_id = upload_state
            .pending_upload_ids
            .remove(&client_id)
            .filter(|issued| issued.issued_at.elapsed() < UPLOAD_ID_LIFETIME)
            .ok_or("Upload authentication expired. Start the upload again.")?;
        let upload_id = issued_id.bytes;
        verify_chunk(&config.token, &upload_id, &request)?;
        if upload_state
            .active_upload
            .as_ref()
            .is_some_and(|upload| upload.client_id != client_id)
        {
            return Err("Another bundle is uploading. Try again shortly.".into());
        }
        let incoming_directory = config.deploy_root.join(".incoming");
        let storage_error = |error| format!("Store archive: {error}");
        fs::create_dir_all(&incoming_directory).map_err(storage_error)?;
        let staging_directory = TempDir::new_in(incoming_directory).map_err(storage_error)?;
        let archive_file = fs::File::create(staging_directory.path().join(&request.filename))
            .map_err(storage_error)?;
        upload_state.active_upload = Some(IncomingArchive {
            client_id,
            filename: request.filename.clone(),
            archive_size_bytes: request.archive_size_bytes,
            bytes_received: 0,
            upload_id,
            last_chunk_at: Instant::now(),
            staging_directory,
            archive_file,
        });
    }
    // The next chunk must start exactly where this connection's previous chunk ended.
    let upload = upload_state
        .active_upload
        .as_mut()
        .filter(|upload| {
            upload.client_id == client_id
                && upload.filename == request.filename
                && upload.archive_size_bytes == request.archive_size_bytes
                && upload.bytes_received == request.chunk_offset
        })
        .ok_or("The upload expired or the chunk arrived out of order. Start the upload again.")?;
    if request.chunk_offset != 0 {
        verify_chunk(&config.token, &upload.upload_id, &request)?;
    }
    if let Err(error) = upload.archive_file.write_all(&request.chunk_bytes) {
        upload_state.active_upload = None;
        return Err(format!("Write archive: {error}"));
    }
    upload.bytes_received += request.chunk_bytes.len() as u64;
    upload.last_chunk_at = Instant::now();
    let bytes_received = upload.bytes_received;
    if bytes_received < upload.archive_size_bytes {
        return Ok(UploadArchive_Response { bytes_received });
    }

    let completed_upload = upload_state.active_upload.take().unwrap();
    upload_state.installation_in_progress = true;
    // Let other requests see that installation is in progress while the script runs.
    drop(upload_state);
    let install_result = install_archive(config, completed_upload);
    deployment_state.lock().unwrap().installation_in_progress = false;
    install_result?;
    Ok(UploadArchive_Response { bytes_received })
}

/// Checks that the sender knew the deployment token and that the chunk matches what it sent.
fn verify_chunk(
    token: &str,
    upload_id: &[u8; 32],
    request: &UploadArchive_Request,
) -> Result<(), String> {
    archive_chunk_mac(token, upload_id, request)
        .verify_slice(&request.authentication_tag)
        .map_err(|_| "Invalid deployment token or chunk authentication tag.".into())
}

/// Closes the upload file and hands it to the Pi's shared archive installer.
/// The temporary archive is removed when this function returns.
fn install_archive(
    config: &ArchiveDeploymentConfig,
    upload: IncomingArchive,
) -> Result<(), String> {
    drop(upload.archive_file);
    let installer_output = Command::new("bash")
        .arg(&config.installer)
        .arg("--archive")
        .arg(upload.staging_directory.path().join(&upload.filename))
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
