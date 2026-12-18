use clap::{Args, Subcommand};
use std::{
    error::Error,
    fs,
    io::Write,
    os::unix::fs::DirBuilderExt,
    path::{Path, PathBuf},
};
use tempfile::NamedTempFile;
use xshell::{Shell, cmd};

// constants for downloading/verifying ssh private key
const REPO: &str = "pennaerial/software-internal";
const RELEASE_TAG: &str = "pi-ssh-v1";
const KEY_NAME: &str = "pennair_pi_ed25519";
const PUBLIC_KEY: &str =
    include_str!("../../../image/rootfs/etc/ssh/authorized_keys.d/penn/pennair-pi.pub");

#[derive(Args, Debug)]
pub struct AuthArgs {
    #[command(subcommand)]
    command: AuthCommand,
}

#[derive(Subcommand, Debug)]
enum AuthCommand {
    /// Download and install the PennAiR SSH key
    Setup,

    /// Check whether authentication is configured
    Status,
}

pub fn run(args: AuthArgs) -> Result<(), Box<dyn Error>> {
    match args.command {
        AuthCommand::Setup => setup(),
        AuthCommand::Status => status(),
    }
}

/// derives the targeted key path, e.g. ~/.ssh/pennair_pi_ed25519
fn key_path() -> Result<PathBuf, Box<dyn Error>> {
    Ok(std::env::home_dir()
        .ok_or(
            "Could not determine home directory. For UNIX, please set HOME environment variable",
        )?
        .join(".ssh")
        .join(KEY_NAME))
}

/// verifies that currently installed private key matches pennair pi public key
fn verify_key(sh: &Shell, path: &Path) -> Result<(), Box<dyn Error>> {
    // Derive the public key from the private key
    let derived = cmd!(sh, "ssh-keygen -y -f {path}")
        .args(["-P", ""])
        .read()?;

    // Compare key type and key material, ignoring comments
    let expected = PUBLIC_KEY.split_whitespace().take(2);
    let actual = derived.split_whitespace().take(2);

    if !actual.eq(expected) {
        return Err("SSH private key does not match the PennAiR public key.".into());
    }

    Ok(())
}

fn setup() -> Result<(), Box<dyn Error>> {
    let path = key_path()?;

    // Verify existing installation before attempting a download
    if path.try_exists()? {
        return status();
    }

    let sh = Shell::new()?;

    // Check GitHub authentication
    cmd!(sh, "gh auth status --hostname github.com")
        .run()
        .map_err(|e| {
            format!(
                "Failed to verify GitHub authentication: {e}\n\
                 If you are not authenticated, run `gh auth login` and retry."
            )
        })?;

    // Download SSH private key
    let output = cmd!(
        sh,
        "gh release download {RELEASE_TAG} --repo {REPO} --pattern {KEY_NAME} --output -"
    )
    .ignore_status()
    .output()?;

    if !output.status.success() {
        let error = String::from_utf8_lossy(&output.stderr);

        return Err(format!(
            "Failed to download PennAiR SSH key: {}\n\
             If you do not have access to {REPO}, contact a PennAiR software administrator.",
            error.trim()
        )
        .into());
    }

    // Create ~/.ssh if it doesn't exist
    let ssh_dir = path.parent().ok_or("Invalid SSH key path")?;

    fs::DirBuilder::new()
        .recursive(true)
        .mode(0o700)
        .create(ssh_dir)?;

    // Write private key to a temporary file with 0600 permissions
    let mut tmp = NamedTempFile::new_in(ssh_dir)?;
    tmp.write_all(&output.stdout)?;

    // Verify before installing
    verify_key(&sh, tmp.path())?;

    // Install without overwriting an existing key
    tmp.persist_noclobber(&path)?;

    println!("Installed PennAiR SSH key at {}", path.display());

    Ok(())
}

fn status() -> Result<(), Box<dyn Error>> {
    let path = key_path()?;

    if !path.try_exists()? {
        return Err("PennAiR SSH key not found. Run `pennair auth setup`.".into());
    }

    let sh = Shell::new()?;
    verify_key(&sh, &path)?;

    println!("PennAiR SSH key verified at {}", path.display());

    Ok(())
}
