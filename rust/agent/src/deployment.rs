use crate::config::AgentConfig;
use foxglove::websocket::service::{ClientId, Service, ServiceSchema};
use pennair_protocol::{
    MAX_FILE_CHUNK_SIZE, PROTOCOL_VERSION, SERVICE_ACTIVATE, SERVICE_AUTHENTICATE,
    SERVICE_BEGIN_FILE, SERVICE_BUILD, SERVICE_COMPLETE_FILE, SERVICE_HEALTH, SERVICE_HELLO,
    SERVICE_INVENTORY, SERVICE_PREPARE, SERVICE_RESTART, SERVICE_WRITE_CHUNK,
    activation_proof_message, build_proof_message, deployment_proof_message, restart_proof_message,
    validate_deployment_manifest, verify_authentication_proof,
};
use rand::RngCore;
use ros_interfaces::{
    RosMessage, RosService,
    pennair_deployment_interfaces::{
        msg::{BuildOutputLine, DeploymentFile, DeploymentManifest},
        srv,
    },
};
use sha2::{Digest, Sha256};
use std::{
    collections::{HashMap, HashSet},
    error::Error,
    fs::{self, File, OpenOptions},
    io::{BufRead, BufReader, Read, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    sync::{Arc, Mutex, mpsc},
    thread,
    time::Instant,
};

pub(crate) fn create_services(config: AgentConfig) -> Result<Vec<Service>, Box<dyn Error>> {
    initialize_deployment_root(&config.deployment_root)?;
    let state = Arc::new(ServerState {
        agent_name: config.agent_name,
        token: config.token,
        staging_root: config.deployment_root.join(".pennair/staging"),
        deployment_root: config.deployment_root,
        build_shell: config.build_shell,
        ros_setup: config.ros_setup,
        colcon: config.colcon,
        sudo: config.sudo,
        systemctl: config.systemctl,
        service_name: config.service_name,
        active_files: Mutex::new(HashSet::new()),
        activation_lock: Mutex::new(()),
        sessions: Mutex::new(HashMap::new()),
        started_at: Instant::now(),
    });
    Ok(deployment_services(state))
}

struct ServerState {
    agent_name: String,
    token: String,
    staging_root: PathBuf,
    deployment_root: PathBuf,
    build_shell: PathBuf,
    ros_setup: PathBuf,
    colcon: PathBuf,
    sudo: PathBuf,
    systemctl: PathBuf,
    service_name: String,
    active_files: Mutex<HashSet<String>>,
    activation_lock: Mutex<()>,
    sessions: Mutex<HashMap<ClientId, Session>>,
    started_at: Instant,
}

#[derive(Default)]
struct Session {
    authenticated: bool,
    challenge: Option<String>,
    pending_deployment: Option<DeploymentManifest>,
    active_transfer: Option<ActiveTransfer>,
}

struct ActiveTransfer {
    key: String,
    file: DeploymentFile,
    partial_path: PathBuf,
    final_path: PathBuf,
    received: u64,
}

type DeploymentError = (&'static str, String);
type DeploymentResult<T> = Result<T, DeploymentError>;

fn deployment_services(state: Arc<ServerState>) -> Vec<Service> {
    vec![
        deployment_service::<srv::Hello>(SERVICE_HELLO, &state, hello),
        deployment_service::<srv::Authenticate>(SERVICE_AUTHENTICATE, &state, authenticate),
        deployment_service::<srv::Health>(SERVICE_HEALTH, &state, |_, _, state| {
            Ok(srv::Health_Response {
                agent_name: state.agent_name.clone(),
                uptime_seconds: state.started_at.elapsed().as_secs(),
            })
        }),
        deployment_service::<srv::Inventory>(SERVICE_INVENTORY, &state, |_, _, state| {
            let (deployment_id, files) =
                deployment_inventory(state).map_err(|message| ("inventory_error", message))?;
            Ok(srv::Inventory_Response {
                deployment_id: deployment_id.unwrap_or_default(),
                files,
            })
        }),
        deployment_service::<srv::Prepare>(SERVICE_PREPARE, &state, prepare_deployment),
        deployment_service::<srv::BeginFile>(
            SERVICE_BEGIN_FILE,
            &state,
            |request, session, state| {
                let offset = begin_file(session, state, &request.deployment_id, &request.path)?;
                Ok(srv::BeginFile_Response {
                    path: request.path,
                    offset,
                })
            },
        ),
        deployment_service::<srv::WriteChunk>(
            SERVICE_WRITE_CHUNK,
            &state,
            |request, session, _| write_chunk(request, session),
        ),
        deployment_service::<srv::CompleteFile>(
            SERVICE_COMPLETE_FILE,
            &state,
            |request, session, state| {
                complete_file(session, state, &request.deployment_id, &request.path)?;
                Ok(srv::CompleteFile_Response { path: request.path })
            },
        ),
        deployment_service::<srv::Activate>(SERVICE_ACTIVATE, &state, |request, session, state| {
            verify_operation_proof(
                session,
                state,
                &request.deployment_id,
                &request.proof,
                activation_proof_message,
            )?;
            let result = activate_deployment(session, state, &request.deployment_id)?;
            Ok(srv::Activate_Response {
                deployment_id: request.deployment_id,
                files: result.files as u64,
                deletions: result.deletions as u64,
            })
        }),
        deployment_service::<srv::Build>(SERVICE_BUILD, &state, |request, session, state| {
            verify_operation_proof(
                session,
                state,
                &request.deployment_id,
                &request.proof,
                build_proof_message,
            )?;
            build_deployment(state, &request.deployment_id)
        }),
        deployment_service::<srv::Restart>(SERVICE_RESTART, &state, |request, session, state| {
            verify_operation_proof(
                session,
                state,
                &request.deployment_id,
                &request.proof,
                restart_proof_message,
            )?;
            restart_service(state, &request.deployment_id)?;
            Ok(srv::Restart_Response {
                deployment_id: request.deployment_id,
                service: state.service_name.clone(),
            })
        }),
    ]
}

fn deployment_service<S: RosService>(
    name: &'static str,
    state: &Arc<ServerState>,
    handler: impl Fn(S::Request, &mut Session, &ServerState) -> DeploymentResult<S::Response>
    + Send
    + Sync
    + 'static,
) -> Service {
    let state = Arc::clone(state);
    let requires_authentication = !matches!(name, SERVICE_HELLO | SERVICE_AUTHENTICATE);
    Service::builder(name, ServiceSchema::new(S::TYPE_NAME)).blocking_handler_fn(
        move |request| -> Result<Vec<u8>, String> {
            let mut sessions = state.sessions.lock().unwrap();
            let session = sessions.entry(request.client_id()).or_default();
            if requires_authentication {
                require_authentication(session).map_err(format_error)?;
            }
            let decoded = S::Request::deserialize(request.payload())
                .map_err(|error| format!("invalid_request: {error}"))?;
            handler(decoded, session, &state)
                .map_err(format_error)?
                .serialize()
                .map_err(|error| format!("serialization_error: {error}"))
        },
    )
}

fn format_error((code, message): DeploymentError) -> String {
    format!("{code}: {message}")
}

fn require_authentication(session: &Session) -> DeploymentResult<()> {
    if session.authenticated {
        Ok(())
    } else {
        Err((
            "authentication_required",
            "authenticate before deploying".into(),
        ))
    }
}

fn hello(
    request: srv::Hello_Request,
    session: &mut Session,
    state: &ServerState,
) -> DeploymentResult<srv::Hello_Response> {
    if request.protocol_version != PROTOCOL_VERSION {
        return Err((
            "unsupported_protocol",
            format!(
                "agent supports protocol {PROTOCOL_VERSION}, received {}",
                request.protocol_version
            ),
        ));
    }
    release_active_transfer(session, state);
    let challenge = random_challenge();
    *session = Session {
        challenge: Some(challenge.clone()),
        ..Session::default()
    };
    Ok(srv::Hello_Response {
        protocol_version: PROTOCOL_VERSION,
        agent_name: state.agent_name.clone(),
        auth_challenge: challenge,
    })
}

fn authenticate(
    request: srv::Authenticate_Request,
    session: &mut Session,
    state: &ServerState,
) -> DeploymentResult<srv::Authenticate_Response> {
    let challenge = session.challenge.as_deref().ok_or((
        "handshake_required",
        "send hello before authentication".into(),
    ))?;
    if !verify_authentication_proof(&state.token, challenge, &request.proof) {
        return Err((
            "authentication_failed",
            "invalid authentication proof".into(),
        ));
    }
    session.authenticated = true;
    Ok(srv::Authenticate_Response {
        authenticated: true,
    })
}

fn verify_operation_proof(
    session: &Session,
    state: &ServerState,
    deployment_id: &str,
    proof: &[u8; 32],
    proof_message: fn(&str, &str) -> String,
) -> DeploymentResult<()> {
    let challenge = session.challenge.as_deref().ok_or((
        "handshake_required",
        "send hello before authentication".into(),
    ))?;
    let message = proof_message(challenge, deployment_id);
    if verify_authentication_proof(&state.token, &message, proof) {
        Ok(())
    } else {
        Err((
            "authentication_failed",
            "invalid deployment operation proof".into(),
        ))
    }
}

fn prepare_deployment(
    request: srv::Prepare_Request,
    session: &mut Session,
    state: &ServerState,
) -> DeploymentResult<srv::Prepare_Response> {
    if session.active_transfer.is_some() {
        return Err((
            "transfer_in_progress",
            "complete the active file before preparing another deployment".into(),
        ));
    }
    let manifest = request.manifest;
    validate_deployment_manifest(&manifest).map_err(|message| ("invalid_manifest", message))?;
    verify_operation_proof(
        session,
        state,
        &manifest.deployment_id,
        &request.proof,
        deployment_proof_message,
    )?;
    let deployment_id = manifest.deployment_id.clone();
    let required_files = manifest
        .files
        .iter()
        .filter(|file| !staged_file_matches(state, &deployment_id, file))
        .map(|file| file.path.clone())
        .collect();
    session.pending_deployment = Some(manifest);
    Ok(srv::Prepare_Response {
        deployment_id,
        required_files,
    })
}

fn begin_file(
    session: &mut Session,
    state: &ServerState,
    deployment_id: &str,
    path: &str,
) -> Result<u64, (&'static str, String)> {
    if session.active_transfer.is_some() {
        return Err((
            "transfer_in_progress",
            "complete the active file before beginning another".into(),
        ));
    }
    let Some(manifest) = session.pending_deployment.as_ref() else {
        return Err((
            "deployment_not_prepared",
            "prepare a deployment first".into(),
        ));
    };
    if manifest.deployment_id != deployment_id {
        return Err((
            "deployment_mismatch",
            "the requested deployment is not prepared in this session".into(),
        ));
    }
    let Some(file) = manifest
        .files
        .iter()
        .find(|file| file.path == path)
        .cloned()
    else {
        return Err((
            "file_not_in_manifest",
            format!("{path} is not part of the prepared deployment"),
        ));
    };
    if staged_file_matches(state, deployment_id, &file) {
        return Err((
            "file_already_staged",
            format!("{path} is already staged and verified"),
        ));
    }

    let key = format!("{deployment_id}:{path}");
    let mut active_files = state.active_files.lock().unwrap();
    if !active_files.insert(key.clone()) {
        return Err((
            "file_busy",
            format!("another session is transferring {path}"),
        ));
    }
    drop(active_files);

    let partial_path = staging_path(state, deployment_id, "partial", path);
    let final_path = staging_path(state, deployment_id, "files", path);
    let result = (|| -> Result<u64, String> {
        fs::create_dir_all(partial_path.parent().unwrap()).map_err(|error| error.to_string())?;
        let partial = OpenOptions::new()
            .create(true)
            .read(true)
            .write(true)
            .truncate(false)
            .open(&partial_path)
            .map_err(|error| error.to_string())?;
        let mut offset = partial.metadata().map_err(|error| error.to_string())?.len();
        if offset > file.size {
            partial.set_len(0).map_err(|error| error.to_string())?;
            offset = 0;
        } else if offset == file.size
            && hash_file(&partial_path).is_ok_and(|hash| hash != file.sha256)
        {
            partial.set_len(0).map_err(|error| error.to_string())?;
            offset = 0;
        }
        Ok(offset)
    })();

    match result {
        Ok(offset) => {
            session.active_transfer = Some(ActiveTransfer {
                key,
                file,
                partial_path,
                final_path,
                received: offset,
            });
            Ok(offset)
        }
        Err(message) => {
            state.active_files.lock().unwrap().remove(&key);
            Err(("staging_io_error", message))
        }
    }
}

fn write_chunk(
    chunk: srv::WriteChunk_Request,
    session: &mut Session,
) -> DeploymentResult<srv::WriteChunk_Response> {
    if chunk.data.is_empty() || chunk.data.len() > MAX_FILE_CHUNK_SIZE {
        return Err((
            "invalid_file_chunk",
            format!("file chunks must contain between 1 and {MAX_FILE_CHUNK_SIZE} bytes"),
        ));
    }
    let transfer = session.active_transfer.as_mut().ok_or((
        "file_not_started",
        "begin a file before sending chunks".into(),
    ))?;
    if chunk.offset != transfer.received {
        return Err((
            "unexpected_offset",
            format!(
                "expected offset {}, received {}",
                transfer.received, chunk.offset
            ),
        ));
    }
    let next_offset = transfer
        .received
        .checked_add(chunk.data.len() as u64)
        .filter(|offset| *offset <= transfer.file.size)
        .ok_or((
            "file_too_large",
            "chunk would exceed the size declared in the manifest".into(),
        ))?;

    let write_result = (|| -> std::io::Result<()> {
        let mut file = OpenOptions::new()
            .write(true)
            .open(&transfer.partial_path)?;
        file.seek(SeekFrom::Start(chunk.offset))?;
        file.write_all(&chunk.data)
    })();
    write_result.map_err(|error| ("staging_io_error", error.to_string()))?;
    transfer.received = next_offset;
    Ok(srv::WriteChunk_Response {
        path: transfer.file.path.clone(),
        next_offset,
    })
}

fn complete_file(
    session: &mut Session,
    state: &ServerState,
    deployment_id: &str,
    path: &str,
) -> Result<(), (&'static str, String)> {
    let Some(transfer) = session.active_transfer.as_mut() else {
        return Err((
            "file_not_started",
            "begin the file before completing it".into(),
        ));
    };
    let expected_key = format!("{deployment_id}:{path}");
    if transfer.key != expected_key || transfer.file.path != path {
        return Err((
            "file_mismatch",
            "complete the currently active file first".into(),
        ));
    }
    if transfer.received != transfer.file.size {
        return Err((
            "file_incomplete",
            format!(
                "received {} of {} bytes",
                transfer.received, transfer.file.size
            ),
        ));
    }
    let actual_hash = hash_file(&transfer.partial_path)
        .map_err(|error| ("staging_io_error", error.to_string()))?;
    if actual_hash != transfer.file.sha256 {
        File::create(&transfer.partial_path)
            .map_err(|error| ("staging_io_error", error.to_string()))?;
        transfer.received = 0;
        return Err((
            "hash_mismatch",
            format!("SHA-256 verification failed for {path}; partial file was reset"),
        ));
    }

    fs::create_dir_all(transfer.final_path.parent().unwrap())
        .map_err(|error| ("staging_io_error", error.to_string()))?;
    fs::rename(&transfer.partial_path, &transfer.final_path)
        .map_err(|error| ("staging_io_error", error.to_string()))?;
    release_active_transfer(session, state);
    Ok(())
}

fn release_active_transfer(session: &mut Session, state: &ServerState) {
    if let Some(transfer) = session.active_transfer.take() {
        state.active_files.lock().unwrap().remove(&transfer.key);
    }
}

fn staged_file_matches(state: &ServerState, deployment_id: &str, file: &DeploymentFile) -> bool {
    let path = staging_path(state, deployment_id, "files", &file.path);
    fs::metadata(&path).is_ok_and(|metadata| metadata.len() == file.size)
        && hash_file(&path).is_ok_and(|hash| hash == file.sha256)
}

fn staging_path(state: &ServerState, deployment_id: &str, category: &str, path: &str) -> PathBuf {
    state
        .staging_root
        .join(deployment_id)
        .join(category)
        .join(path)
}

fn hash_file(path: &Path) -> Result<String, std::io::Error> {
    let mut reader = BufReader::new(File::open(path)?);
    let mut hasher = Sha256::new();
    let mut buffer = [0_u8; 64 * 1024];
    loop {
        let count = reader.read(&mut buffer)?;
        if count == 0 {
            break;
        }
        hasher.update(&buffer[..count]);
    }
    Ok(hex::encode(hasher.finalize()))
}

fn build_deployment(
    state: &ServerState,
    deployment_id: &str,
) -> DeploymentResult<srv::Build_Response> {
    let _guard = state.activation_lock.lock().unwrap();
    let current = match load_current_manifest(state) {
        Ok(Some(manifest)) if manifest.deployment_id == deployment_id => manifest,
        Ok(Some(_)) => {
            return Err((
                "deployment_mismatch",
                "only the currently activated deployment can be built".into(),
            ));
        }
        Ok(None) => {
            return Err((
                "deployment_not_activated",
                "activate a deployment before building it".into(),
            ));
        }
        Err(message) => return Err(("build_failed", message)),
    };
    let workspace = state.deployment_root.join("ros_ws");
    if !workspace.is_dir() {
        return Err((
            "build_failed",
            format!("ROS workspace not found: {}", workspace.display()),
        ));
    }
    if let Err(message) = clear_build_record(state) {
        return Err(("build_failed", message));
    }

    let script = r#"set -e; . "$1"; shift; exec "$@" build --cmake-args -DBUILD_TESTING=OFF"#;
    let mut child = match Command::new(&state.build_shell)
        .arg("-c")
        .arg(script)
        .arg("pennair-build")
        .arg(&state.ros_setup)
        .arg(&state.colcon)
        .current_dir(&workspace)
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
    {
        Ok(child) => child,
        Err(error) => return Err(("build_failed", error.to_string())),
    };

    let (sender, receiver) = mpsc::channel();
    stream_build_output(child.stdout.take().unwrap(), false, sender.clone());
    stream_build_output(child.stderr.take().unwrap(), true, sender.clone());
    drop(sender);

    let mut output = Vec::new();
    for line in receiver {
        output.push(line);
    }
    let status = match child.wait() {
        Ok(status) => status,
        Err(error) => return Err(("build_failed", error.to_string())),
    };
    if status.success()
        && let Err(message) = save_build_record(state, &current.deployment_id)
    {
        return Err(("build_failed", message));
    }
    Ok(srv::Build_Response {
        deployment_id: current.deployment_id,
        success: status.success(),
        exit_code_valid: status.code().is_some(),
        exit_code: status.code().unwrap_or_default(),
        output,
    })
}

fn stream_build_output<R: Read + Send + 'static>(
    reader: R,
    stderr: bool,
    sender: mpsc::Sender<BuildOutputLine>,
) {
    thread::spawn(move || {
        let mut reader = BufReader::new(reader);
        let mut bytes = Vec::new();
        loop {
            bytes.clear();
            match reader.read_until(b'\n', &mut bytes) {
                Ok(0) => break,
                Ok(_) => {
                    while matches!(bytes.last(), Some(b'\n' | b'\r')) {
                        bytes.pop();
                    }
                    if sender
                        .send(BuildOutputLine {
                            stderr,
                            line: String::from_utf8_lossy(&bytes).into_owned(),
                        })
                        .is_err()
                    {
                        break;
                    }
                }
                Err(error) => {
                    let _ = sender.send(BuildOutputLine {
                        stderr: true,
                        line: format!("failed to read build output: {error}"),
                    });
                    break;
                }
            }
        }
    });
}

struct ActivationResult {
    files: usize,
    deletions: usize,
}

fn initialize_deployment_root(root: &Path) -> Result<(), Box<dyn Error>> {
    if fs::symlink_metadata(root).is_ok_and(|metadata| metadata.file_type().is_symlink()) {
        return Err(format!("deployment root cannot be a symlink: {}", root.display()).into());
    }
    fs::create_dir_all(root)?;
    let control = root.join(".pennair");
    if fs::symlink_metadata(&control).is_ok_and(|metadata| metadata.file_type().is_symlink()) {
        return Err(format!(
            "agent control directory cannot be a symlink: {}",
            control.display()
        )
        .into());
    }
    fs::create_dir_all(control.join("staging"))?;
    fs::create_dir_all(control.join("activation"))?;
    fs::create_dir_all(control.join("backups"))?;
    Ok(())
}

fn deployment_inventory(state: &ServerState) -> Result<(Option<String>, Vec<String>), String> {
    let _guard = state.activation_lock.lock().unwrap();
    let Some(manifest) = load_current_manifest(state)? else {
        return Ok((None, Vec::new()));
    };
    Ok((
        Some(manifest.deployment_id),
        manifest.files.into_iter().map(|file| file.path).collect(),
    ))
}

fn activate_deployment(
    session: &Session,
    state: &ServerState,
    deployment_id: &str,
) -> Result<ActivationResult, (&'static str, String)> {
    let Some(manifest) = session.pending_deployment.as_ref() else {
        return Err((
            "deployment_not_prepared",
            "prepare a deployment first".into(),
        ));
    };
    if manifest.deployment_id != deployment_id {
        return Err((
            "deployment_mismatch",
            "the requested deployment is not prepared in this session".into(),
        ));
    }
    let _guard = state.activation_lock.lock().unwrap();
    if load_current_manifest(state)
        .map_err(|message| ("activation_failed", message))?
        .is_some_and(|current| current.deployment_id == deployment_id)
    {
        return Ok(ActivationResult {
            files: manifest.files.len(),
            deletions: manifest.deletions.len(),
        });
    }

    for file in &manifest.files {
        if !staged_file_matches(state, deployment_id, file) {
            return Err((
                "deployment_not_staged",
                format!("{} is missing or failed verification", file.path),
            ));
        }
        ensure_active_path_safe(&state.deployment_root, &file.path)
            .map_err(|message| ("unsafe_active_path", message))?;
    }
    for path in &manifest.deletions {
        ensure_active_path_safe(&state.deployment_root, path)
            .map_err(|message| ("unsafe_active_path", message))?;
    }

    let transaction_id = format!("{}-{}", &deployment_id[..12], &random_challenge()[..12]);
    let activation_root = state
        .deployment_root
        .join(".pennair/activation")
        .join(&transaction_id);
    let backup_root = state
        .deployment_root
        .join(".pennair/backups")
        .join(&transaction_id);

    for file in &manifest.files {
        let source = staging_path(state, deployment_id, "files", &file.path);
        let destination = activation_root.join(&file.path);
        fs::create_dir_all(destination.parent().unwrap())
            .map_err(|error| ("activation_failed", error.to_string()))?;
        fs::copy(&source, &destination)
            .map_err(|error| ("activation_failed", error.to_string()))?;
        if !matches!(hash_file(&destination), Ok(hash) if hash == file.sha256) {
            return Err((
                "activation_failed",
                format!("activation copy failed verification for {}", file.path),
            ));
        }
    }

    let mut installed = Vec::new();
    let mut backed_up = Vec::new();
    let activation = (|| -> Result<(), String> {
        for file in &manifest.files {
            let active = state.deployment_root.join(&file.path);
            if move_to_backup(&active, &backup_root.join(&file.path))? {
                backed_up.push(file.path.clone());
            }
            fs::create_dir_all(active.parent().unwrap()).map_err(|error| error.to_string())?;
            fs::rename(activation_root.join(&file.path), &active)
                .map_err(|error| error.to_string())?;
            installed.push(file.path.clone());
        }
        for path in &manifest.deletions {
            if move_to_backup(&state.deployment_root.join(path), &backup_root.join(path))? {
                backed_up.push(path.clone());
            }
        }
        clear_build_record(state)?;
        save_current_manifest(state, manifest)
    })();

    if let Err(message) = activation {
        let rollback_errors = rollback_activation(state, &backup_root, &installed, &backed_up);
        let suffix = if rollback_errors.is_empty() {
            String::new()
        } else {
            format!("; rollback errors: {}", rollback_errors.join("; "))
        };
        return Err(("activation_failed", format!("{message}{suffix}")));
    }

    let _ = fs::remove_dir_all(&activation_root);
    Ok(ActivationResult {
        files: manifest.files.len(),
        deletions: manifest.deletions.len(),
    })
}

fn ensure_active_path_safe(root: &Path, relative: &str) -> Result<(), String> {
    let components: Vec<_> = Path::new(relative).components().collect();
    let mut current = root.to_path_buf();
    for (index, component) in components.iter().enumerate() {
        current.push(component.as_os_str());
        match fs::symlink_metadata(&current) {
            Ok(metadata) if metadata.file_type().is_symlink() => {
                return Err(format!(
                    "active path contains a symlink: {}",
                    current.display()
                ));
            }
            Ok(metadata) if index + 1 < components.len() && !metadata.is_dir() => {
                return Err(format!(
                    "active path parent is not a directory: {}",
                    current.display()
                ));
            }
            Ok(metadata) if index + 1 == components.len() && !metadata.is_file() => {
                return Err(format!(
                    "active path is not a regular file: {}",
                    current.display()
                ));
            }
            Ok(_) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => break,
            Err(error) => return Err(error.to_string()),
        }
    }
    Ok(())
}

fn move_to_backup(active: &Path, backup: &Path) -> Result<bool, String> {
    match fs::symlink_metadata(active) {
        Ok(metadata) if metadata.file_type().is_symlink() || !metadata.is_file() => Err(format!(
            "refusing to replace non-regular active path: {}",
            active.display()
        )),
        Ok(_) => {
            fs::create_dir_all(backup.parent().unwrap()).map_err(|error| error.to_string())?;
            fs::rename(active, backup).map_err(|error| error.to_string())?;
            Ok(true)
        }
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(false),
        Err(error) => Err(error.to_string()),
    }
}

fn rollback_activation(
    state: &ServerState,
    backup_root: &Path,
    installed: &[String],
    backed_up: &[String],
) -> Vec<String> {
    let mut errors = Vec::new();
    for path in installed.iter().rev() {
        let active = state.deployment_root.join(path);
        if let Err(error) = fs::remove_file(&active)
            && error.kind() != std::io::ErrorKind::NotFound
        {
            errors.push(format!("remove {}: {error}", active.display()));
        }
    }
    for path in backed_up.iter().rev() {
        let active = state.deployment_root.join(path);
        let backup = backup_root.join(path);
        if let Some(parent) = active.parent()
            && let Err(error) = fs::create_dir_all(parent)
        {
            errors.push(format!("create {}: {error}", parent.display()));
            continue;
        }
        if let Err(error) = fs::rename(&backup, &active) {
            errors.push(format!("restore {}: {error}", active.display()));
        }
    }
    errors
}

fn current_manifest_path(state: &ServerState) -> PathBuf {
    state.deployment_root.join(".pennair/current.json")
}

fn load_current_manifest(state: &ServerState) -> Result<Option<DeploymentManifest>, String> {
    let path = current_manifest_path(state);
    let contents = match fs::read(&path) {
        Ok(contents) => contents,
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error.to_string()),
    };
    let manifest: DeploymentManifest =
        serde_json::from_slice(&contents).map_err(|error| error.to_string())?;
    validate_deployment_manifest(&manifest)?;
    Ok(Some(manifest))
}

fn save_current_manifest(state: &ServerState, manifest: &DeploymentManifest) -> Result<(), String> {
    let path = current_manifest_path(state);
    let partial = path.with_extension("json.partial");
    let bytes = serde_json::to_vec_pretty(manifest).map_err(|error| error.to_string())?;
    let mut file = File::create(&partial).map_err(|error| error.to_string())?;
    file.write_all(&bytes).map_err(|error| error.to_string())?;
    file.sync_all().map_err(|error| error.to_string())?;
    fs::rename(partial, path).map_err(|error| error.to_string())
}

fn build_record_path(state: &ServerState) -> PathBuf {
    state.deployment_root.join(".pennair/built")
}

fn clear_build_record(state: &ServerState) -> Result<(), String> {
    match fs::remove_file(build_record_path(state)) {
        Ok(()) => Ok(()),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(error) => Err(error.to_string()),
    }
}

fn save_build_record(state: &ServerState, deployment_id: &str) -> Result<(), String> {
    let path = build_record_path(state);
    let partial = path.with_extension("partial");
    let mut file = File::create(&partial).map_err(|error| error.to_string())?;
    file.write_all(deployment_id.as_bytes())
        .map_err(|error| error.to_string())?;
    file.write_all(b"\n").map_err(|error| error.to_string())?;
    file.sync_all().map_err(|error| error.to_string())?;
    fs::rename(partial, path).map_err(|error| error.to_string())
}

fn restart_service(state: &ServerState, deployment_id: &str) -> Result<(), (&'static str, String)> {
    let _guard = state.activation_lock.lock().unwrap();
    let current = load_current_manifest(state)
        .map_err(|message| ("restart_failed", message))?
        .ok_or_else(|| {
            (
                "deployment_not_activated",
                "activate and build a deployment before restarting".into(),
            )
        })?;
    if current.deployment_id != deployment_id {
        return Err((
            "deployment_mismatch",
            "only the currently activated deployment can be restarted".into(),
        ));
    }
    let built = fs::read_to_string(build_record_path(state)).map_err(|error| {
        if error.kind() == std::io::ErrorKind::NotFound {
            (
                "build_required",
                "the active deployment has not completed a successful build".into(),
            )
        } else {
            ("restart_failed", error.to_string())
        }
    })?;
    if built.trim() != deployment_id {
        return Err((
            "build_required",
            "the successful build does not match the active deployment".into(),
        ));
    }

    let output = Command::new(&state.sudo)
        .arg("-n")
        .arg(&state.systemctl)
        .arg("restart")
        .arg(&state.service_name)
        .output()
        .map_err(|error| ("restart_failed", error.to_string()))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let stdout = String::from_utf8_lossy(&output.stdout);
        let message = if !stderr.trim().is_empty() {
            stderr.trim().to_owned()
        } else if !stdout.trim().is_empty() {
            stdout.trim().to_owned()
        } else {
            format!("restart command failed with {}", output.status)
        };
        return Err(("restart_failed", message));
    }
    Ok(())
}

fn random_challenge() -> String {
    let mut bytes = [0_u8; 32];
    rand::rng().fill_bytes(&mut bytes);
    hex::encode(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use pennair_protocol::{authentication_proof, calculate_deployment_id};

    fn unique_test_root(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!(
            "pennair-agent-{name}-{}-{}",
            std::process::id(),
            &random_challenge()[..12]
        ))
    }

    fn state_at(deployment_root: PathBuf) -> ServerState {
        ServerState {
            agent_name: "air-test".into(),
            token: "a test token that contains at least 32 characters".into(),
            staging_root: deployment_root.join(".pennair/staging"),
            deployment_root,
            build_shell: PathBuf::from("/bin/bash"),
            ros_setup: PathBuf::from("/dev/null"),
            colcon: PathBuf::from("/usr/bin/true"),
            sudo: PathBuf::from("/usr/bin/true"),
            systemctl: PathBuf::from("/usr/bin/true"),
            service_name: "pennair-autonomy.service".into(),
            active_files: Mutex::new(HashSet::new()),
            activation_lock: Mutex::new(()),
            sessions: Mutex::new(HashMap::new()),
            started_at: Instant::now(),
        }
    }

    fn state() -> ServerState {
        state_at(std::env::temp_dir().join("pennair-agent-tests"))
    }

    fn deployment_file(path: &str, contents: &[u8]) -> DeploymentFile {
        DeploymentFile {
            path: path.into(),
            size: contents.len() as u64,
            sha256: hex::encode(Sha256::digest(contents)),
        }
    }

    fn authenticated_session(server: &ServerState) -> Session {
        let mut session = Session::default();
        let hello = hello(
            srv::Hello_Request {
                protocol_version: PROTOCOL_VERSION,
            },
            &mut session,
            server,
        )
        .unwrap();
        let proof = authentication_proof(&server.token, &hello.auth_challenge);
        let response =
            authenticate(srv::Authenticate_Request { proof }, &mut session, server).unwrap();
        assert!(response.authenticated);
        session
    }

    #[test]
    fn hello_rejects_unsupported_protocol() {
        let mut session = Session::default();
        assert!(matches!(
            hello(
                srv::Hello_Request {
                    protocol_version: PROTOCOL_VERSION - 1
                },
                &mut session,
                &state()
            ),
            Err(("unsupported_protocol", _))
        ));
        assert!(session.challenge.is_none());
    }

    #[test]
    fn authenticated_session_prepares_valid_manifest() {
        let server = state();
        let mut session = authenticated_session(&server);
        let files = vec![DeploymentFile {
            path: "ros_ws/src/package/file.py".into(),
            size: 12,
            sha256: "a".repeat(64),
        }];
        let manifest = DeploymentManifest {
            deployment_id: calculate_deployment_id(&files, &[], false),
            files,
            deletions: vec![],
            restart: false,
        };
        let proof = authentication_proof(
            &server.token,
            &deployment_proof_message(
                session.challenge.as_deref().unwrap(),
                &manifest.deployment_id,
            ),
        );
        let response = prepare_deployment(
            srv::Prepare_Request { manifest, proof },
            &mut session,
            &server,
        )
        .unwrap();
        assert_eq!(response.required_files, ["ros_ws/src/package/file.py"]);
        assert!(session.pending_deployment.is_some());
    }

    #[test]
    fn write_chunk_rejects_empty_and_oversized_chunks() {
        for size in [0, MAX_FILE_CHUNK_SIZE + 1] {
            let result = write_chunk(
                srv::WriteChunk_Request {
                    offset: 0,
                    data: vec![0; size],
                },
                &mut Session::default(),
            );
            assert!(matches!(result, Err(("invalid_file_chunk", _))));
        }
    }

    #[test]
    fn activation_replaces_files_and_applies_explicit_deletions() {
        let root = unique_test_root("activation");
        initialize_deployment_root(&root).unwrap();
        let state = state_at(root.clone());
        fs::create_dir_all(root.join("pkg")).unwrap();
        fs::write(root.join("pkg/replace.txt"), b"old").unwrap();
        fs::write(root.join("pkg/stale.txt"), b"stale").unwrap();

        let old_files = vec![
            deployment_file("pkg/replace.txt", b"old"),
            deployment_file("pkg/stale.txt", b"stale"),
        ];
        let old_manifest = DeploymentManifest {
            deployment_id: calculate_deployment_id(&old_files, &[], false),
            files: old_files,
            deletions: vec![],
            restart: false,
        };
        save_current_manifest(&state, &old_manifest).unwrap();
        save_build_record(&state, &old_manifest.deployment_id).unwrap();

        let files = vec![deployment_file("pkg/replace.txt", b"new")];
        let deletions = vec!["pkg/stale.txt".into()];
        let manifest = DeploymentManifest {
            deployment_id: calculate_deployment_id(&files, &deletions, false),
            files,
            deletions,
            restart: false,
        };
        let staged = staging_path(&state, &manifest.deployment_id, "files", "pkg/replace.txt");
        fs::create_dir_all(staged.parent().unwrap()).unwrap();
        fs::write(staged, b"new").unwrap();
        let session = Session {
            authenticated: true,
            pending_deployment: Some(manifest.clone()),
            ..Session::default()
        };

        let result = activate_deployment(&session, &state, &manifest.deployment_id).unwrap();

        assert_eq!(result.files, 1);
        assert_eq!(result.deletions, 1);
        assert_eq!(fs::read(root.join("pkg/replace.txt")).unwrap(), b"new");
        assert!(!root.join("pkg/stale.txt").exists());
        assert_eq!(load_current_manifest(&state).unwrap().unwrap(), manifest);
        assert!(!build_record_path(&state).exists());
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn activation_rolls_back_when_current_record_cannot_be_written() {
        let root = unique_test_root("rollback");
        initialize_deployment_root(&root).unwrap();
        let state = state_at(root.clone());
        fs::create_dir_all(root.join("pkg")).unwrap();
        fs::write(root.join("pkg/replace.txt"), b"old").unwrap();

        let files = vec![deployment_file("pkg/replace.txt", b"new")];
        let manifest = DeploymentManifest {
            deployment_id: calculate_deployment_id(&files, &[], false),
            files,
            deletions: vec![],
            restart: false,
        };
        let staged = staging_path(&state, &manifest.deployment_id, "files", "pkg/replace.txt");
        fs::create_dir_all(staged.parent().unwrap()).unwrap();
        fs::write(staged, b"new").unwrap();
        fs::create_dir_all(root.join(".pennair/current.json.partial")).unwrap();
        let session = Session {
            authenticated: true,
            pending_deployment: Some(manifest.clone()),
            ..Session::default()
        };

        let result = activate_deployment(&session, &state, &manifest.deployment_id);

        assert!(matches!(result, Err(("activation_failed", _))));
        assert_eq!(fs::read(root.join("pkg/replace.txt")).unwrap(), b"old");
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn reads_existing_json_manifest_with_generated_types() {
        let root = unique_test_root("legacy-manifest");
        initialize_deployment_root(&root).unwrap();
        let state = state_at(root.clone());
        let files = vec![deployment_file("pkg/node.py", b"previous version")];
        let deployment_id = calculate_deployment_id(&files, &[], false);
        let previous_manifest = serde_json::json!({
            "deployment_id": deployment_id,
            "files": [{
                "path": files[0].path,
                "size": files[0].size,
                "sha256": files[0].sha256,
            }],
            "deletions": [],
            "restart": false,
        });
        fs::write(
            root.join(".pennair/current.json"),
            previous_manifest.to_string(),
        )
        .unwrap();

        assert_eq!(
            deployment_inventory(&state).unwrap(),
            (Some(deployment_id), vec!["pkg/node.py".into()])
        );
        fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn restart_requires_matching_successful_build() {
        let root = unique_test_root("restart");
        initialize_deployment_root(&root).unwrap();
        let state = state_at(root.clone());
        let manifest = DeploymentManifest {
            deployment_id: calculate_deployment_id(&[], &[], false),
            files: vec![],
            deletions: vec![],
            restart: false,
        };
        save_current_manifest(&state, &manifest).unwrap();

        assert!(matches!(
            restart_service(&state, &manifest.deployment_id),
            Err(("build_required", _))
        ));

        save_build_record(&state, &manifest.deployment_id).unwrap();
        assert_eq!(restart_service(&state, &manifest.deployment_id), Ok(()));
        fs::remove_dir_all(root).unwrap();
    }
}
