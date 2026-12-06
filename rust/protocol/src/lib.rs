use hmac::{Hmac, Mac};
use ros_interfaces::pennair_deployment_interfaces::msg::{DeploymentFile, DeploymentManifest};
use sha2::{Digest, Sha256};
use std::collections::BTreeSet;

pub const PROTOCOL_VERSION: u16 = 2;
pub const DEFAULT_AGENT_PORT: u16 = 8766;
pub const MAX_FILE_CHUNK_SIZE: usize = 64 * 1024;
pub const SERVICE_HELLO: &str = "/pennair/deployment/hello";
pub const SERVICE_AUTHENTICATE: &str = "/pennair/deployment/authenticate";
pub const SERVICE_HEALTH: &str = "/pennair/deployment/health";
pub const SERVICE_INVENTORY: &str = "/pennair/deployment/inventory";
pub const SERVICE_PREPARE: &str = "/pennair/deployment/prepare";
pub const SERVICE_BEGIN_FILE: &str = "/pennair/deployment/begin_file";
pub const SERVICE_WRITE_CHUNK: &str = "/pennair/deployment/write_chunk";
pub const SERVICE_COMPLETE_FILE: &str = "/pennair/deployment/complete_file";
pub const SERVICE_ACTIVATE: &str = "/pennair/deployment/activate";
pub const SERVICE_BUILD: &str = "/pennair/deployment/build";
pub const SERVICE_RESTART: &str = "/pennair/deployment/restart";

pub fn authentication_proof(token: &str, message: &str) -> [u8; 32] {
    let mut mac =
        Hmac::<Sha256>::new_from_slice(token.as_bytes()).expect("HMAC accepts keys of any length");
    mac.update(message.as_bytes());
    mac.finalize().into_bytes().into()
}

pub fn verify_authentication_proof(token: &str, message: &str, proof: &[u8; 32]) -> bool {
    let mut mac =
        Hmac::<Sha256>::new_from_slice(token.as_bytes()).expect("HMAC accepts keys of any length");
    mac.update(message.as_bytes());
    mac.verify_slice(proof).is_ok()
}

pub fn deployment_proof_message(challenge: &str, deployment_id: &str) -> String {
    format!("{challenge}:deploy:{deployment_id}")
}

pub fn activation_proof_message(challenge: &str, deployment_id: &str) -> String {
    format!("{challenge}:activate:{deployment_id}")
}

pub fn build_proof_message(challenge: &str, deployment_id: &str) -> String {
    format!("{challenge}:build:{deployment_id}")
}

pub fn restart_proof_message(challenge: &str, deployment_id: &str) -> String {
    format!("{challenge}:restart:{deployment_id}")
}

pub fn calculate_deployment_id(
    files: &[DeploymentFile],
    deletions: &[String],
    restart: bool,
) -> String {
    let mut files = files.to_vec();
    files.sort_by(|a, b| a.path.cmp(&b.path));
    let mut deletions = deletions.to_vec();
    deletions.sort();

    let mut hasher = Sha256::new();
    hasher.update(b"pennair-deployment-v1");
    hasher.update([u8::from(restart)]);
    for file in files {
        hasher.update(b"file");
        update_hash_field(&mut hasher, file.path.as_bytes());
        hasher.update(file.size.to_be_bytes());
        update_hash_field(&mut hasher, file.sha256.as_bytes());
    }
    for path in deletions {
        hasher.update(b"delete");
        update_hash_field(&mut hasher, path.as_bytes());
    }
    hex::encode(hasher.finalize())
}

pub fn validate_deployment_manifest(manifest: &DeploymentManifest) -> Result<(), String> {
    if manifest.files.len() > 100_000 {
        return Err("manifest contains more than 100000 files".into());
    }
    if !is_sha256(&manifest.deployment_id) {
        return Err("deployment ID must be a lowercase SHA-256 digest".into());
    }

    let mut paths = BTreeSet::new();
    for file in &manifest.files {
        validate_relative_path(&file.path)?;
        if !is_sha256(&file.sha256) {
            return Err(format!("invalid SHA-256 digest for {}", file.path));
        }
        if !paths.insert(file.path.as_str()) {
            return Err(format!("duplicate manifest path: {}", file.path));
        }
    }
    for path in &manifest.deletions {
        validate_relative_path(path)?;
        if !paths.insert(path) {
            return Err(format!("duplicate manifest path: {path}"));
        }
    }

    let expected = calculate_deployment_id(&manifest.files, &manifest.deletions, manifest.restart);
    if manifest.deployment_id != expected {
        return Err("deployment ID does not match the manifest contents".into());
    }
    Ok(())
}

fn validate_relative_path(path: &str) -> Result<(), String> {
    if path.is_empty()
        || path.len() > 4096
        || path.starts_with('/')
        || path.contains('\\')
        || path == ".pennair"
        || path.starts_with(".pennair/")
        || path
            .split('/')
            .any(|part| part.is_empty() || part == "." || part == "..")
    {
        return Err(format!("unsafe deployment path: {path}"));
    }
    Ok(())
}

fn is_sha256(value: &str) -> bool {
    value.len() == 64
        && value
            .bytes()
            .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
}

fn update_hash_field(hasher: &mut Sha256, value: &[u8]) {
    hasher.update((value.len() as u64).to_be_bytes());
    hasher.update(value);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn authentication_proof_verifies_without_sending_the_token() {
        let proof = authentication_proof("a sufficiently long test token", "random challenge");

        assert!(verify_authentication_proof(
            "a sufficiently long test token",
            "random challenge",
            &proof
        ));
        assert!(!verify_authentication_proof(
            "wrong token",
            "random challenge",
            &proof
        ));
    }

    #[test]
    fn manifest_rejects_parent_directory_paths() {
        let files = vec![DeploymentFile {
            path: "../outside".into(),
            size: 1,
            sha256: "a".repeat(64),
        }];
        let manifest = DeploymentManifest {
            deployment_id: calculate_deployment_id(&files, &[], false),
            files,
            deletions: vec![],
            restart: false,
        };

        assert!(validate_deployment_manifest(&manifest).is_err());
    }

    #[test]
    fn manifest_rejects_agent_control_paths() {
        let files = vec![DeploymentFile {
            path: ".pennair/current.json".into(),
            size: 1,
            sha256: "a".repeat(64),
        }];
        let manifest = DeploymentManifest {
            deployment_id: calculate_deployment_id(&files, &[], false),
            files,
            deletions: vec![],
            restart: false,
        };

        assert!(validate_deployment_manifest(&manifest).is_err());
    }

    #[test]
    fn valid_manifest_has_deterministic_id() {
        let files = vec![DeploymentFile {
            path: "ros_ws/src/package/file.py".into(),
            size: 12,
            sha256: "b".repeat(64),
        }];
        let deployment_id = calculate_deployment_id(&files, &[], true);
        let manifest = DeploymentManifest {
            deployment_id: deployment_id.clone(),
            files,
            deletions: vec![],
            restart: true,
        };

        assert_eq!(deployment_id.len(), 64);
        assert_eq!(validate_deployment_manifest(&manifest), Ok(()));
    }
}
