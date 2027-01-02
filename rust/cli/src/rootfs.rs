use crate::config::load_config;
use crate::sh;
use clap::{Args, Subcommand};
use std::error::Error;
use std::path::Path;
use std::process::{Command, Stdio};

/// Only list PennAiR-owned paths. Ubuntu's 20auto-upgrades is overridden by
/// 99-pennair-auto-upgrades and should stay in place.
const LEGACY_FILES: &[&str] = &[
    "/etc/NetworkManager/conf.d/99-mesh.conf",
    "/etc/modules-load.d/pennair-usb-gadget.conf",
];

/// Check the overlay beside the manifest, optionally syncing it first over the same session.
pub fn run(args: RootfsArgs, manifest: Option<&Path>) -> Result<(), Box<dyn Error>> {
    let (path, _) = load_config(manifest)?;
    let rootfs = path.parent().unwrap().join("image/rootfs");
    let host = match &args.command {
        RootfsCommand::Check { host } | RootfsCommand::Sync { host } => host.as_deref(),
    };
    if let Some(h) = host
        && (h.is_empty() || h.starts_with('-') || h.contains(['/', ':', ' ']))
    {
        return Err("expected an SSH host such as penn@air-XX.local".into());
    }
    let session = host.map(sh::SshSession::connect).transpose()?;
    if matches!(args.command, RootfsCommand::Sync { .. }) {
        sync(&rootfs, session.as_ref())?;
    }
    check(&rootfs, session.as_ref())
}

// Local check   rsync -rcni ./ /
// Remote check  rsync -rcni ./ host:/
// Local sync    sudo rsync -rci ./ /
// Remote sync   stage over SSH, then sudo rsync -rci on the Pi
/// Compare or copy the overlay to the local or remote root and return itemized changes.
fn rsync(
    rootfs: &Path,
    session: Option<&sh::SshSession<'_>>,
    dry_run: bool,
) -> Result<String, Box<dyn Error>> {
    if let Some(session) = session
        && !dry_run
    {
        return remote_sync(rootfs, session);
    }
    let mut cmd = if !dry_run {
        let mut cmd = Command::new("sudo");
        cmd.arg("rsync");
        cmd
    } else {
        Command::new("rsync")
    };
    if dry_run {
        cmd.arg("--dry-run");
    }

    let destination = match session {
        Some(session) => {
            cmd.arg("-e").arg(session.rsync_shell());
            format!("{}:/", session.target().host)
        }
        None => "/".to_owned(),
    };
    let output = cmd
        .current_dir(rootfs)
        .args(["-rci", "--", "./", &destination])
        .stderr(Stdio::inherit())
        .output()?;
    if !output.status.success() {
        return Err(format!("rsync failed ({})", output.status).into());
    }
    Ok(String::from_utf8_lossy(&output.stdout).into_owned())
}

/// Stage files over SSH so sudo can prompt on a separate terminal.
fn remote_sync(rootfs: &Path, session: &sh::SshSession<'_>) -> Result<String, Box<dyn Error>> {
    let target = Some(session.target());
    let tmp = sh::output(target, "mktemp -d /tmp/pennair.XXXXXXXXXX")?;
    let dir = tmp.trim();
    let suffix = dir.strip_prefix("/tmp/pennair.").unwrap_or("");
    if suffix.len() != 10 || !suffix.bytes().all(|b| b.is_ascii_alphanumeric()) {
        return Err("unexpected remote staging directory".into());
    }

    let result = (|| {
        let status = Command::new("rsync")
            .current_dir(rootfs)
            .args(["-r", "-e", &session.rsync_shell(), "--", "./"])
            .arg(format!("{}:{dir}/files/", session.target().host))
            .status()?;
        if !status.success() {
            return Err(format!("rsync upload failed ({status})").into());
        }

        let cmd = format!("sudo rsync -rci -- {dir}/files/ / > {dir}/changes");
        sh::run(target, &cmd)?;
        sh::output(target, &format!("cat {dir}/changes"))
    })();

    let cleanup = sh::output(target, &format!("rm -rf -- {dir}"));
    let changes = result?;
    cleanup?;
    Ok(changes)
}

/// Report legacy paths during check or remove them after a successful sync.
fn legacy_files(
    paths: &[&str],
    session: Option<&sh::SshSession<'_>>,
    dry_run: bool,
) -> Result<usize, Box<dyn Error>> {
    let target = session.map(|s| s.target());
    let mut total = 0;
    for &path in paths {
        if !sh::exists(target, Path::new(path))? {
            continue;
        }
        if dry_run {
            println!("Legacy: {path}");
        } else {
            sh::remove_file(target, Path::new(path))?;
            println!("Removed: {path}");
        }
        total += 1;
    }
    Ok(total)
}

/// Report missing, modified or obsolete files and fail if any differ.
fn check(rootfs: &Path, session: Option<&sh::SshSession<'_>>) -> Result<(), Box<dyn Error>> {
    let host = session.map_or("localhost", |s| s.target().host);
    println!("Checking rootfs on {host}...\n");
    // A successful dry run still reports differences on stdout.
    let stdout = rsync(rootfs, session, true)?;
    let mut total = print_changes(&stdout, "Missing", "Modified");
    total += legacy_files(LEGACY_FILES, session, true)?;
    if total > 0 {
        return Err(format!("{total} files differ").into());
    }
    println!("All rootfs files match");
    Ok(())
}

/// Install missing or changed files and print a restart reminder if any were updated.
fn sync(rootfs: &Path, session: Option<&sh::SshSession<'_>>) -> Result<(), Box<dyn Error>> {
    let host = session.map_or("localhost", |s| s.target().host);
    println!("Syncing rootfs on {host}...\n");
    let stdout = rsync(rootfs, session, false)?;
    let mut total = print_changes(&stdout, "Created", "Updated");
    total += legacy_files(LEGACY_FILES, session, false)?;
    if total > 0 {
        println!("NOTE: You may need to restart the Pi for the changes to take effect.\n");
    }
    Ok(())
}

/// Return missing and modified file paths, in that order, from itemized rsync output.
fn parse_changes(stdout: &str) -> (Vec<&str>, Vec<&str>) {
    let mut missing = Vec::new();
    let mut modified = Vec::new();
    for line in stdout.lines() {
        // rsync -i prints "YXcstpoguax path". Split once to preserve spaces in the path.
        // X is the file type. Nine trailing '+' signs mean the destination entry is new.
        // https://download.samba.org/pub/rsync/rsync.1#opt--itemize-changes
        let Some((status, path)) = line.split_once(' ') else {
            continue;
        };
        // Skip directories and other non-file entries.
        if status.as_bytes().get(1) != Some(&b'f') {
            continue;
        }
        if status.ends_with("+++++++++") {
            missing.push(path);
        } else {
            modified.push(path);
        }
    }
    (missing, modified)
}

/// Print nonempty groups with the supplied labels and return the total file count.
fn print_changes(stdout: &str, new_label: &str, changed_label: &str) -> usize {
    let (missing, modified) = parse_changes(stdout);
    for (label, paths) in [(new_label, &missing), (changed_label, &modified)] {
        if !paths.is_empty() {
            println!("{label} ({}):", paths.len());
            for path in paths {
                println!("  /{path}");
            }
            println!();
        }
    }
    missing.len() + modified.len()
}

#[derive(Args, Debug)]
pub struct RootfsArgs {
    #[command(subcommand)]
    pub command: RootfsCommand,
}

#[derive(Subcommand, Debug)]
pub enum RootfsCommand {
    /// Check the rootfs overlay and report obsolete PennAiR files
    Check {
        /// Check a remote machine over ssh, e.g. penn@air-03.local
        #[arg(long)]
        host: Option<String>,
    },
    /// Install the rootfs overlay and remove legacy paths even if locally modified
    Sync {
        /// Sync a remote machine over ssh, e.g. penn@air-03.local
        #[arg(long)]
        host: Option<String>,
    },
}

#[cfg(test)]
mod tests {
    use super::{legacy_files, parse_changes};
    use std::fs;

    #[test]
    fn check_reports_modified_legacy_files_without_deleting_them() {
        let dir = tempfile::tempdir().unwrap();
        let old = dir.path().join("old");
        let paths = [old.to_str().unwrap()];
        fs::write(&old, "local edits").unwrap();

        assert_eq!(legacy_files(&paths, None, true).unwrap(), 1);
        assert_eq!(fs::read_to_string(&old).unwrap(), "local edits");
    }

    #[test]
    fn absent_legacy_paths_are_ignored() {
        let dir = tempfile::tempdir().unwrap();
        let old = dir.path().join("old");
        let paths = [old.to_str().unwrap()];

        assert_eq!(legacy_files(&paths, None, true).unwrap(), 0);
        assert_eq!(legacy_files(&paths, None, false).unwrap(), 0);
    }

    /// Transfer direction does not affect how changes are grouped.
    #[test]
    fn groups_missing_and_modified_files() {
        let (missing, modified) = parse_changes(">f+++++++++ etc/new\n<fcsT...... etc/old\n");
        assert_eq!(missing, ["etc/new"]);
        assert_eq!(modified, ["etc/old"]);
    }

    /// A checksum change counts even when the file size stays the same.
    #[test]
    fn detects_same_size_changes() {
        let (missing, modified) = parse_changes(">fc........ etc/config\n");
        assert!(missing.is_empty());
        assert_eq!(modified, ["etc/config"]);
    }

    /// Ignore parent directory entries and keep the full file path.
    #[test]
    fn skips_directories_and_preserves_spaces() {
        let (missing, modified) = parse_changes("cd+++++++++ etc/\n<f+++++++++ etc/my config\n");
        assert_eq!(missing, ["etc/my config"]);
        assert!(modified.is_empty());
    }

    /// Matching files produce no itemized output.
    #[test]
    fn empty_output_means_no_changes() {
        let (missing, modified) = parse_changes("");
        assert!(missing.is_empty() && modified.is_empty());
    }
}
