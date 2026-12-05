use std::{
    error::Error,
    path::Path,
    process::{Command, Stdio},
};

/// Runs a shell command locally, or on `host` over ssh, and returns its stdout.
pub fn output(host: Option<&str>, cmd: &str) -> Result<String, Box<dyn Error>> {
    let out = command(host, cmd, false)
        .stderr(Stdio::inherit())
        .output()?;
    if !out.status.success() {
        return Err(format!("`{cmd}` failed ({})", out.status).into());
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

/// Like `output`, but prints straight to the terminal, and lets sudo ask for a password.
pub fn run(host: Option<&str>, cmd: &str) -> Result<(), Box<dyn Error>> {
    let status = command(host, cmd, true).status()?;
    if !status.success() {
        return Err(format!("`{cmd}` failed ({status})").into());
    }
    Ok(())
}

/// Reads a UTF-8 file on the target host, returning `None` if it is absent.
pub fn read_file(host: Option<&str>, path: &Path) -> Result<Option<String>, Box<dyn Error>> {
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
    host: Option<&str>,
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
pub fn remove_file(host: Option<&str>, path: &Path) -> Result<(), Box<dyn Error>> {
    let path = path.to_str().ok_or("file path must be UTF-8")?;
    run(host, &format!("sudo rm -f -- {}", shell_quote(path)))
}

/// Whether a path exists on the target host.
pub fn exists(host: Option<&str>, path: &Path) -> Result<bool, Box<dyn Error>> {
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

fn command(host: Option<&str>, cmd: &str, tty: bool) -> Command {
    let mut c = Command::new(if host.is_some() { "ssh" } else { "sh" });
    match host {
        Some(host) if tty => c.args(["-t", host, cmd]),
        Some(host) => c.args([host, cmd]),
        None => c.args(["-c", cmd]),
    };
    c
}
