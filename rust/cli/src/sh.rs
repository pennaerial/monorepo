use std::{
    error::Error,
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

const SSH_REUSE_ARGS: [&str; 3] = ["-o", "ControlMaster=no", "-S"];

#[derive(Clone, Copy)]
pub struct SshTarget<'a> {
    pub host: &'a str,
    socket: Option<&'a Path>,
}

impl<'a> SshTarget<'a> {
    pub fn direct(host: &'a str) -> Self {
        Self { host, socket: None }
    }
}

/// Keeps one authenticated SSH connection open for the duration of a CLI command.
pub struct SshSession<'a> {
    host: &'a str,
    socket: PathBuf,
    _socket_dir: tempfile::TempDir,
}

impl<'a> SshSession<'a> {
    pub fn connect(host: &'a str) -> Result<Self, Box<dyn Error>> {
        // Share the connection with later SSH calls through a temporary Unix socket.
        let socket_dir = tempfile::Builder::new()
            .prefix("pennair-ssh.")
            .tempdir_in("/tmp")?;
        let socket = socket_dir.path().join("s");
        /// Make this ssh the master 
        let status = Command::new("ssh")
            .args(["-M", "-fN", "-o", "ControlPersist=60s", "-S"])
            .arg(&socket)
            .args(["--", host])
            .status()?;
        if !status.success() {
            return Err(format!("Could not open SSH connection to {host} ({status})").into());
        }
        Ok(Self {
            host,
            socket,
            _socket_dir: socket_dir,
        })
    }

    pub fn target(&self) -> SshTarget<'_> {
        SshTarget {
            host: self.host,
            socket: Some(&self.socket),
        }
    }

    pub fn rsync_shell(&self) -> String {
        format!("ssh {} {}", SSH_REUSE_ARGS.join(" "), self.socket.display())
    }
}

/// Close connection and clean up
impl Drop for SshSession<'_> {
    fn drop(&mut self) {
        let _ = Command::new("ssh")
            .arg("-S")
            .arg(&self.socket)
            .args(["-O", "exit", "--", self.host])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status();
    }
}

/// Runs a shell command locally, or on `host` over ssh, and returns its stdout.
pub fn output(host: Option<SshTarget<'_>>, cmd: &str) -> Result<String, Box<dyn Error>> {
    let out = command(host, cmd, false)
        .stderr(Stdio::inherit())
        .output()?;
    if !out.status.success() {
        return Err(format!("`{cmd}` failed ({})", out.status).into());
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

/// Like `output`, but prints straight to the terminal, and lets sudo ask for a password.
pub fn run(host: Option<SshTarget<'_>>, cmd: &str) -> Result<(), Box<dyn Error>> {
    let status = command(host, cmd, true).status()?;
    if !status.success() {
        return Err(format!("`{cmd}` failed ({status})").into());
    }
    Ok(())
}

/// Reads a UTF-8 file on the target host, returning `None` if it is absent.
pub fn read_file(
    host: Option<SshTarget<'_>>,
    path: &Path,
) -> Result<Option<String>, Box<dyn Error>> {
    let path_text = path.to_str().ok_or("file path must be UTF-8")?;
    let quoted_path = shell_quote(path_text);
    let cmd = format!(
        "if [ ! -e {quoted_path} ] && [ ! -L {quoted_path} ]; then exit 44; fi; \
         test -f {quoted_path} && cat -- {quoted_path}"
    );
    let out = command(host, &cmd, false)
        .stderr(Stdio::inherit())
        .output()?;

    match out.status.code() {
        Some(0) => Ok(Some(String::from_utf8(out.stdout)?)),
        Some(44) => Ok(None),
        _ => Err(format!("could not read {} ({})", path.display(), out.status).into()),
    }
}

/// Atomically replaces a file on the target host as root with mode 0644.
pub fn write_file_atomic(
    host: Option<SshTarget<'_>>,
    path: &Path,
    contents: &str,
) -> Result<(), Box<dyn Error>> {
    let path = path.to_str().ok_or("file path must be UTF-8")?;
    let script = r#"
set -e
tmp=$(mktemp -- "$1.XXXXXX")
trap 'rm -f -- "$tmp"' 0
printf '%s' "$2" > "$tmp"
chmod 0644 "$tmp"
mv -fT -- "$tmp" "$1"
"#;
    let cmd = format!(
        "sudo sh -c {} sh {} {}",
        shell_quote(script),
        shell_quote(path),
        shell_quote(contents)
    );
    run(host, &cmd)
}

/// Removes a file on the target host as root.
pub fn remove_file(host: Option<SshTarget<'_>>, path: &Path) -> Result<(), Box<dyn Error>> {
    let path = path.to_str().ok_or("file path must be UTF-8")?;
    run(host, &format!("sudo rm -f -- {}", shell_quote(path)))
}

/// Whether a path exists on the target host.
pub fn exists(host: Option<SshTarget<'_>>, path: &Path) -> Result<bool, Box<dyn Error>> {
    let path_text = path.to_str().ok_or("file path must be UTF-8")?;
    let cmd = format!("test -e {}", shell_quote(path_text));
    let status = command(host, &cmd, false)
        .stderr(Stdio::inherit())
        .status()?;
    match status.code() {
        Some(0) => Ok(true),
        Some(1) => Ok(false),
        _ => Err(format!("could not check {} ({status})", path.display()).into()),
    }
}

pub fn shell_quote(value: &str) -> String {
    format!("'{}'", value.replace('\'', "'\\''"))
}

fn command(target: Option<SshTarget<'_>>, cmd: &str, tty: bool) -> Command {
    let Some(target) = target else {
        let mut command = Command::new("sh");
        command.args(["-c", cmd]);
        return command;
    };
    let mut command = Command::new("ssh");
    if tty {
        command.arg("-t");
    }
    if let Some(socket) = target.socket {
        command.args(SSH_REUSE_ARGS).arg(socket).arg("--");
    }
    command.args([target.host, cmd]);
    command
}
