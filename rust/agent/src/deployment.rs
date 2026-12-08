use crate::archive_auth::archive_chunk_mac;
use crate::server::ros_service;
use foxglove::websocket::service::{ClientId, Service};
use hmac::Mac;
use ros_interfaces::pennair_deployment_interfaces::srv::{
    ArchiveChallenge, ArchiveChallenge_Request, ArchiveChallenge_Response, UploadArchive,
    UploadArchive_Request, UploadArchive_Response,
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

const CHALLENGE_LIFETIME: Duration = Duration::from_secs(30);
const UPLOAD_IDLE_LIMIT: Duration = Duration::from_secs(120);
const MAX_CHALLENGES: usize = 256;

pub struct ArchiveDeployment {
    token: String,
    deploy_root: PathBuf,
    installer: PathBuf,
}

impl ArchiveDeployment {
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

#[derive(Default)]
struct State {
    challenges: HashMap<ClientId, ([u8; 32], Instant)>,
    upload: Option<Upload>,
    installing: bool,
}

impl State {
    fn discard_idle_upload(&mut self) {
        if self
            .upload
            .as_ref()
            .is_some_and(|upload| upload.last_chunk.elapsed() >= UPLOAD_IDLE_LIMIT)
        {
            self.upload = None;
        }
    }
}

struct Upload {
    client: ClientId,
    filename: String,
    size: u64,
    received: u64,
    nonce: [u8; 32],
    last_chunk: Instant,
    directory: TempDir,
    file: fs::File,
}

#[derive(Default)]
pub(crate) struct ArchiveUploads(Arc<Mutex<State>>);

impl ArchiveUploads {
    pub(crate) fn services(&self, config: ArchiveDeployment) -> Vec<Service> {
        let state = Arc::clone(&self.0);
        let challenge_state = Arc::clone(&state);
        vec![
            ros_service::<ArchiveChallenge>(
                ArchiveChallenge_Request::SERVICE_NAME,
                move |client, _| {
                    let mut state = challenge_state.lock().unwrap();
                    state
                        .challenges
                        .retain(|_, (_, time)| time.elapsed() < CHALLENGE_LIFETIME);
                    if state.challenges.len() >= MAX_CHALLENGES
                        && !state.challenges.contains_key(&client)
                    {
                        return Err(
                            "Too many pending deployment requests. Try again shortly.".into()
                        );
                    }
                    let nonce = rand::random();
                    state.challenges.insert(client, (nonce, Instant::now()));
                    Ok(ArchiveChallenge_Response { nonce })
                },
            ),
            ros_service::<UploadArchive>(
                UploadArchive_Request::SERVICE_NAME,
                move |client, request| upload(&state, &config, client, request),
            ),
        ]
    }

    pub(crate) fn discard_idle_upload(&self) {
        let mut state = self.0.lock().unwrap();
        state.discard_idle_upload();
    }
}

fn upload(
    state: &Mutex<State>,
    config: &ArchiveDeployment,
    client: ClientId,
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
    let end = request.offset.checked_add(request.data.len() as u64);
    if request.size == 0
        || request.size > UploadArchive_Request::MAX_ARCHIVE_SIZE
        || request.data.is_empty()
        || request.data.len() > UploadArchive_Request::MAX_CHUNK_SIZE as usize
        || end.is_none_or(|end| end > request.size)
    {
        return Err("Archive size or chunk exceeds the upload limits.".into());
    }

    let mut upload_state = state.lock().unwrap();
    if upload_state.installing {
        return Err("The Pi is installing another bundle.".into());
    }
    upload_state.discard_idle_upload();
    if request.offset == 0 {
        let (nonce, _) = upload_state
            .challenges
            .remove(&client)
            .filter(|(_, time)| time.elapsed() < CHALLENGE_LIFETIME)
            .ok_or("Request a fresh archive challenge.")?;
        verify_chunk(&config.token, &nonce, &request)?;
        if upload_state
            .upload
            .as_ref()
            .is_some_and(|upload| upload.client != client)
        {
            return Err("Another bundle is uploading. Try again shortly.".into());
        }
        let incoming = config.deploy_root.join(".incoming");
        let storage_error = |error| format!("Store archive: {error}");
        fs::create_dir_all(&incoming).map_err(storage_error)?;
        let directory = TempDir::new_in(incoming).map_err(storage_error)?;
        let file =
            fs::File::create(directory.path().join(&request.filename)).map_err(storage_error)?;
        upload_state.upload = Some(Upload {
            client,
            filename: request.filename.clone(),
            size: request.size,
            received: 0,
            nonce,
            last_chunk: Instant::now(),
            directory,
            file,
        });
    }
    let upload = upload_state
        .upload
        .as_mut()
        .filter(|upload| {
            upload.client == client
                && upload.filename == request.filename
                && upload.size == request.size
                && upload.received == request.offset
        })
        .ok_or("Upload expired or the archive offset changed. Start the upload again.")?;
    if request.offset != 0 {
        verify_chunk(&config.token, &upload.nonce, &request)?;
    }
    if let Err(error) = upload.file.write_all(&request.data) {
        upload_state.upload = None;
        return Err(format!("Write archive: {error}"));
    }
    upload.received += request.data.len() as u64;
    upload.last_chunk = Instant::now();
    let received = upload.received;
    if received < upload.size {
        return Ok(UploadArchive_Response { received });
    }

    let finished = upload_state.upload.take().unwrap();
    upload_state.installing = true;
    drop(upload_state);
    let result = install_archive(config, finished);
    state.lock().unwrap().installing = false;
    result?;
    Ok(UploadArchive_Response { received })
}

fn verify_chunk(
    token: &str,
    nonce: &[u8; 32],
    request: &UploadArchive_Request,
) -> Result<(), String> {
    archive_chunk_mac(token, nonce, request)
        .verify_slice(&request.proof)
        .map_err(|_| "Invalid deployment token or archive proof.".into())
}

fn install_archive(config: &ArchiveDeployment, upload: Upload) -> Result<(), String> {
    drop(upload.file);
    let output = Command::new("bash")
        .arg(&config.installer)
        .arg("--archive")
        .arg(upload.directory.path().join(&upload.filename))
        .env("DEPLOY_ROOT", &config.deploy_root)
        .output()
        .map_err(|error| format!("Run Pi installer: {error}"))?;
    if !output.status.success() {
        let reason = String::from_utf8_lossy(&output.stderr);
        let detail = reason.chars().take(1024).collect::<String>();
        return Err(format!(
            "Pi installer failed ({}): {}",
            output.status,
            detail.trim()
        ));
    }
    Ok(())
}
