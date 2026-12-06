use dioxus::html::FileData;
use pennair_protocol::{
    activation_proof_message, authentication_proof, build_proof_message, calculate_deployment_id,
    deployment_proof_message, restart_proof_message, validate_deployment_manifest,
    MAX_FILE_CHUNK_SIZE, PROTOCOL_VERSION, SERVICE_ACTIVATE, SERVICE_AUTHENTICATE,
    SERVICE_BEGIN_FILE, SERVICE_BUILD, SERVICE_COMPLETE_FILE, SERVICE_HEALTH, SERVICE_HELLO,
    SERVICE_INVENTORY, SERVICE_PREPARE, SERVICE_RESTART, SERVICE_WRITE_CHUNK,
};
use ros_interfaces::{
    pennair_deployment_interfaces::{
        msg::{BuildOutputLine, DeploymentFile, DeploymentManifest},
        srv,
    },
    RosService,
};
use serde::Deserialize;
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, BTreeSet, HashSet},
    time::Duration,
};
use web_time::Instant;

use crate::ros::{NodeError, NodeHandle};

const SERVICE_DISCOVERY_TIMEOUT: Duration = Duration::from_secs(5);
const REQUEST_TIMEOUT: Duration = Duration::from_secs(30);
const BUILD_TIMEOUT: Duration = Duration::from_secs(30 * 60);

#[derive(Debug, Clone, PartialEq)]
pub enum DeploymentProgress {
    Prepared {
        files: usize,
        required: usize,
    },
    FileStaged {
        path: String,
        completed: usize,
        total: usize,
    },
    Activated {
        files: u64,
        deletions: u64,
    },
    BuildOutput(BuildOutputLine),
    Restarted {
        service: String,
    },
    Complete {
        deployment_id: String,
    },
}

pub struct DeploymentClient {
    node: NodeHandle,
    token: String,
    challenge: String,
}

impl DeploymentClient {
    pub async fn authenticate(node: NodeHandle, token: String) -> Result<Self, String> {
        if token.len() < 32 {
            return Err("deployment token must contain at least 32 characters".into());
        }
        let mut client = Self {
            node,
            token,
            challenge: String::new(),
        };
        let hello = client
            .call::<srv::Hello>(
                SERVICE_HELLO,
                &srv::Hello_Request {
                    protocol_version: PROTOCOL_VERSION,
                },
                REQUEST_TIMEOUT,
            )
            .await?;
        if hello.protocol_version != PROTOCOL_VERSION {
            return Err(format!(
                "agent returned protocol {}, expected {PROTOCOL_VERSION}",
                hello.protocol_version
            ));
        }
        client.challenge = hello.auth_challenge;
        let proof = authentication_proof(&client.token, &client.challenge);
        let response = client
            .call::<srv::Authenticate>(
                SERVICE_AUTHENTICATE,
                &srv::Authenticate_Request { proof },
                REQUEST_TIMEOUT,
            )
            .await?;
        if !response.authenticated {
            return Err("agent declined deployment authentication".into());
        }
        Ok(client)
    }

    pub async fn health(&mut self) -> Result<(String, u64), String> {
        let response = self
            .call::<srv::Health>(
                SERVICE_HEALTH,
                &srv::Health_Request {
                    structure_needs_at_least_one_member: 0,
                },
                REQUEST_TIMEOUT,
            )
            .await?;
        Ok((response.agent_name, response.uptime_seconds))
    }

    pub async fn deploy(
        &mut self,
        deployment: &mut BrowserDeployment,
        mut on_progress: impl FnMut(DeploymentProgress),
    ) -> Result<(), String> {
        let active_files = self.inventory().await?;
        deployment.reconcile_inventory(active_files)?;
        let required_files = self.prepare(deployment.manifest.clone()).await?;
        on_progress(DeploymentProgress::Prepared {
            files: deployment.manifest.files.len(),
            required: required_files.len(),
        });

        let required: HashSet<_> = required_files.into_iter().collect();
        let total = required.len();
        let mut completed = 0;
        for file in &deployment.manifest.files {
            if !required.contains(&file.path) {
                continue;
            }
            let contents = deployment
                .files
                .get(&file.path)
                .ok_or_else(|| format!("selected folder no longer contains {}", file.path))?;
            self.transfer_file(&deployment.manifest.deployment_id, file, contents)
                .await?;
            completed += 1;
            on_progress(DeploymentProgress::FileStaged {
                path: file.path.clone(),
                completed,
                total,
            });
        }

        let (files, deletions) = self.activate(&deployment.manifest.deployment_id).await?;
        on_progress(DeploymentProgress::Activated { files, deletions });
        let build = self.build(&deployment.manifest.deployment_id).await?;
        for line in build.output {
            on_progress(DeploymentProgress::BuildOutput(line));
        }
        if !build.success {
            return Err(if build.exit_code_valid {
                format!("build failed with exit code {}", build.exit_code)
            } else {
                "build terminated without an exit code".into()
            });
        }
        if deployment.manifest.restart {
            let service = self.restart(&deployment.manifest.deployment_id).await?;
            on_progress(DeploymentProgress::Restarted { service });
        }
        on_progress(DeploymentProgress::Complete {
            deployment_id: deployment.manifest.deployment_id.clone(),
        });
        Ok(())
    }

    async fn inventory(&self) -> Result<Vec<String>, String> {
        let response = self
            .call::<srv::Inventory>(
                SERVICE_INVENTORY,
                &srv::Inventory_Request {
                    structure_needs_at_least_one_member: 0,
                },
                REQUEST_TIMEOUT,
            )
            .await?;
        Ok(response.files)
    }

    async fn prepare(&self, manifest: DeploymentManifest) -> Result<Vec<String>, String> {
        let deployment_id = manifest.deployment_id.clone();
        let proof = self.operation_proof(&deployment_id, deployment_proof_message);
        let response = self
            .call::<srv::Prepare>(
                SERVICE_PREPARE,
                &srv::Prepare_Request { manifest, proof },
                REQUEST_TIMEOUT,
            )
            .await?;
        check_deployment_id(&deployment_id, &response.deployment_id)?;
        Ok(response.required_files)
    }

    async fn transfer_file(
        &self,
        deployment_id: &str,
        file: &DeploymentFile,
        contents: &[u8],
    ) -> Result<(), String> {
        let response = self
            .call::<srv::BeginFile>(
                SERVICE_BEGIN_FILE,
                &srv::BeginFile_Request {
                    deployment_id: deployment_id.into(),
                    path: file.path.clone(),
                },
                REQUEST_TIMEOUT,
            )
            .await?;
        let mut offset = response.offset;
        if response.path != file.path || offset > contents.len() as u64 {
            return Err(format!("unexpected begin-file response for {}", file.path));
        }

        while offset < contents.len() as u64 {
            let end = (offset as usize + MAX_FILE_CHUNK_SIZE).min(contents.len());
            let response = self
                .call::<srv::WriteChunk>(
                    SERVICE_WRITE_CHUNK,
                    &srv::WriteChunk_Request {
                        offset,
                        data: contents[offset as usize..end].to_vec(),
                    },
                    REQUEST_TIMEOUT,
                )
                .await?;
            if response.path != file.path || response.next_offset != end as u64 {
                return Err(format!(
                    "unexpected chunk acknowledgement for {}",
                    file.path
                ));
            }
            offset = response.next_offset;
        }

        let response = self
            .call::<srv::CompleteFile>(
                SERVICE_COMPLETE_FILE,
                &srv::CompleteFile_Request {
                    deployment_id: deployment_id.into(),
                    path: file.path.clone(),
                },
                REQUEST_TIMEOUT,
            )
            .await?;
        if response.path != file.path {
            return Err(format!(
                "unexpected complete-file response for {}",
                file.path
            ));
        }
        Ok(())
    }

    async fn activate(&self, deployment_id: &str) -> Result<(u64, u64), String> {
        let response = self
            .call::<srv::Activate>(
                SERVICE_ACTIVATE,
                &srv::Activate_Request {
                    deployment_id: deployment_id.into(),
                    proof: self.operation_proof(deployment_id, activation_proof_message),
                },
                REQUEST_TIMEOUT,
            )
            .await?;
        check_deployment_id(deployment_id, &response.deployment_id)?;
        Ok((response.files, response.deletions))
    }

    async fn build(&self, deployment_id: &str) -> Result<srv::Build_Response, String> {
        let response = self
            .call::<srv::Build>(
                SERVICE_BUILD,
                &srv::Build_Request {
                    deployment_id: deployment_id.into(),
                    proof: self.operation_proof(deployment_id, build_proof_message),
                },
                BUILD_TIMEOUT,
            )
            .await?;
        check_deployment_id(deployment_id, &response.deployment_id)?;
        Ok(response)
    }

    async fn restart(&self, deployment_id: &str) -> Result<String, String> {
        let response = self
            .call::<srv::Restart>(
                SERVICE_RESTART,
                &srv::Restart_Request {
                    deployment_id: deployment_id.into(),
                    proof: self.operation_proof(deployment_id, restart_proof_message),
                },
                REQUEST_TIMEOUT,
            )
            .await?;
        check_deployment_id(deployment_id, &response.deployment_id)?;
        Ok(response.service)
    }

    fn operation_proof(
        &self,
        deployment_id: &str,
        proof_message: fn(&str, &str) -> String,
    ) -> [u8; 32] {
        authentication_proof(&self.token, &proof_message(&self.challenge, deployment_id))
    }

    async fn call<S: RosService>(
        &self,
        service: &str,
        request: &S::Request,
        timeout: Duration,
    ) -> Result<S::Response, String> {
        let started = Instant::now();
        loop {
            match self.node.call_service::<S>(service, request, timeout).await {
                Ok(response) => return Ok(response),
                Err(NodeError::ServiceNotAdvertised(_))
                    if started.elapsed() < SERVICE_DISCOVERY_TIMEOUT =>
                {
                    deployment_sleep(Duration::from_millis(20)).await;
                }
                Err(error) => return Err(error.to_string()),
            }
        }
    }
}

fn check_deployment_id(expected: &str, actual: &str) -> Result<(), String> {
    if expected == actual {
        Ok(())
    } else {
        Err(format!(
            "agent returned deployment {actual}, expected {expected}"
        ))
    }
}

pub struct BrowserDeployment {
    pub manifest: DeploymentManifest,
    files: BTreeMap<String, Vec<u8>>,
}

impl BrowserDeployment {
    pub async fn from_selected_folder(files: Vec<FileData>, restart: bool) -> Result<Self, String> {
        let mut named_files = Vec::with_capacity(files.len());
        for file in files {
            let path = file.path().to_string_lossy().replace('\\', "/");
            let bytes = file
                .read_bytes()
                .await
                .map_err(|error| format!("failed to read {path}: {error}"))?;
            named_files.push((path, bytes.to_vec()));
        }
        Self::from_named_files(named_files, restart)
    }

    pub fn from_named_files(
        named_files: Vec<(String, Vec<u8>)>,
        restart: bool,
    ) -> Result<Self, String> {
        let manifest_path = named_files
            .iter()
            .map(|(path, _)| path.replace('\\', "/"))
            .filter(|path| path == "monorepo.toml" || path.ends_with("/monorepo.toml"))
            .min_by_key(|path| path.matches('/').count())
            .ok_or_else(|| "selected folder does not contain monorepo.toml".to_owned())?;
        let root_prefix = manifest_path
            .strip_suffix("monorepo.toml")
            .unwrap()
            .to_owned();
        let manifest_bytes = named_files
            .iter()
            .find(|(path, _)| path.replace('\\', "/") == manifest_path)
            .map(|(_, bytes)| bytes)
            .unwrap();
        let config: BrowserConfig = toml::from_slice(manifest_bytes)
            .map_err(|error| format!("invalid monorepo.toml: {error}"))?;
        let deploy_paths: BTreeSet<String> = config
            .deploy
            .paths
            .into_iter()
            .map(|path| path.trim_matches('/').to_owned())
            .collect();
        if deploy_paths.is_empty() {
            return Err("monorepo.toml [deploy] paths cannot be empty".into());
        }

        let mut selected = BTreeMap::new();
        for (path, bytes) in named_files {
            let path = path.replace('\\', "/");
            let Some(relative) = path.strip_prefix(&root_prefix) else {
                continue;
            };
            if relative
                .split('/')
                .any(|part| part == ".git" || part == "__pycache__")
            {
                continue;
            }
            if deploy_paths
                .iter()
                .any(|deploy| relative == deploy || relative.starts_with(&format!("{deploy}/")))
            {
                selected.insert(relative.to_owned(), bytes);
            }
        }
        for deploy in &deploy_paths {
            if !selected
                .keys()
                .any(|path| path == deploy || path.starts_with(&format!("{deploy}/")))
            {
                return Err(format!(
                    "[deploy] path contains no selected files: {deploy}; select the repository root and initialize required submodules"
                ));
            }
        }

        let files: Vec<DeploymentFile> = selected
            .iter()
            .map(|(path, bytes)| DeploymentFile {
                path: path.clone(),
                size: bytes.len() as u64,
                sha256: hex::encode(Sha256::digest(bytes)),
            })
            .collect();
        let deployment_id = calculate_deployment_id(&files, &[], restart);
        let manifest = DeploymentManifest {
            deployment_id,
            files,
            deletions: Vec::new(),
            restart,
        };
        validate_deployment_manifest(&manifest)?;
        Ok(Self {
            manifest,
            files: selected,
        })
    }

    fn reconcile_inventory(&mut self, active_files: Vec<String>) -> Result<(), String> {
        let local: BTreeSet<&str> = self
            .manifest
            .files
            .iter()
            .map(|file| file.path.as_str())
            .collect();
        self.manifest.deletions = active_files
            .into_iter()
            .filter(|path| !local.contains(path.as_str()))
            .collect();
        self.manifest.deletions.sort();
        self.manifest.deletions.dedup();
        self.manifest.deployment_id = calculate_deployment_id(
            &self.manifest.files,
            &self.manifest.deletions,
            self.manifest.restart,
        );
        validate_deployment_manifest(&self.manifest)
    }
}

#[derive(Deserialize)]
struct BrowserConfig {
    deploy: BrowserDeployConfig,
}

#[derive(Deserialize)]
struct BrowserDeployConfig {
    paths: Vec<String>,
}

#[cfg(not(target_arch = "wasm32"))]
async fn deployment_sleep(duration: Duration) {
    tokio::time::sleep(duration).await;
}

#[cfg(target_arch = "wasm32")]
async fn deployment_sleep(duration: Duration) {
    gloo_timers::future::TimeoutFuture::new(duration.as_millis() as u32).await;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selected_folder_uses_only_configured_deploy_paths() {
        let config = br#"[deploy]
paths = ["monorepo.toml", "ros_ws/src/package"]
"#;
        let deployment = BrowserDeployment::from_named_files(
            vec![
                ("repo/monorepo.toml".into(), config.to_vec()),
                ("repo/ros_ws/src/package/node.py".into(), b"node".to_vec()),
                ("repo/README.md".into(), b"ignored".to_vec()),
            ],
            true,
        )
        .unwrap();

        assert_eq!(
            deployment.files.keys().cloned().collect::<Vec<_>>(),
            ["monorepo.toml", "ros_ws/src/package/node.py"]
        );
        assert!(deployment.manifest.restart);
        assert_eq!(validate_deployment_manifest(&deployment.manifest), Ok(()));
    }

    #[test]
    fn selected_folder_rejects_missing_configured_subtree() {
        let config = br#"[deploy]
paths = ["missing-submodule"]
"#;
        let error = BrowserDeployment::from_named_files(
            vec![("repo/monorepo.toml".into(), config.to_vec())],
            false,
        )
        .err()
        .unwrap();

        assert!(error.contains("missing-submodule"));
    }
}
