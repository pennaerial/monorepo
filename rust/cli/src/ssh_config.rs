//! Run the bundled ssh alias script without requiring a checkout at runtime.

use std::error::Error;
use xshell::{Shell, cmd};

const SCRIPT: &str = include_str!("../scripts/ssh-config.sh");

pub fn run(remove: bool) -> Result<(), Box<dyn Error>> {
    let sh = Shell::new()?;
    let action = if remove { "remove" } else { "install" };
    cmd!(sh, "bash -s -- {action}")
        .stdin(SCRIPT)
        .quiet()
        .run()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cli::{Commands, PennairCli};
    use clap::Parser;
    use std::fs;

    fn run_in(home: &std::path::Path, action: &str) -> String {
        let sh = Shell::new().unwrap();
        let _env = sh.push_env("HOME", home);
        cmd!(sh, "bash -s -- {action}")
            .stdin(SCRIPT)
            .read()
            .unwrap()
    }

    #[test]
    fn parses_remove_flag() {
        for (argv, expected) in [
            (vec!["pennair", "ssh-config"], false),
            (vec!["pennair", "ssh-config", "--remove"], true),
        ] {
            let cli = PennairCli::try_parse_from(argv).unwrap();
            let Commands::SshConfig { remove } = cli.command else {
                panic!("expected ssh-config");
            };
            assert_eq!(remove, expected);
        }
    }

    #[test]
    fn embedded_script_parses_without_running_it() {
        let sh = Shell::new().unwrap();
        cmd!(sh, "bash -n").stdin(SCRIPT).run().unwrap();
    }

    #[test]
    fn install_is_idempotent_and_remove_restores_the_config() {
        let home = tempfile::tempdir().unwrap();
        let ssh = home.path().join(".ssh");
        fs::create_dir(&ssh).unwrap();
        let original = "Host 9\n  HostName 10.10.0.9\nHost work\n  User me\n";
        fs::write(ssh.join("config"), original).unwrap();

        let out = run_in(home.path(), "install");
        assert!(out.contains("unused and can be deleted: 9"), "{out}");
        run_in(home.path(), "install");

        let config = fs::read_to_string(ssh.join("config")).unwrap();
        let mut lines = config.lines();
        assert!(lines.next().unwrap().starts_with("# Added by pennair"));
        assert_eq!(lines.next(), Some("Include pennair.conf"));
        assert_eq!(config.matches("Include pennair.conf").count(), 1);
        assert!(config.ends_with(original));

        let generated = fs::read_to_string(ssh.join("pennair.conf")).unwrap();
        for line in [
            "Host 9eth\n    HostName 192.168.50.9\n",
            "Host 9usb\n    HostName 192.168.51.9\n",
            "Host 9mesh\n    HostName 10.10.0.9\n",
            "Match originalhost 9 exec \"nc -z -w 1 192.168.50.9 22 >/dev/null 2>&1\"\n",
            "Host 99 99eth 99usb 99mesh\n    HostName 10.10.0.99\n",
            "HostKeyAlias air-09\n",
        ] {
            assert!(generated.contains(line), "missing {line:?}");
        }

        run_in(home.path(), "remove");
        assert_eq!(fs::read_to_string(ssh.join("config")).unwrap(), original);
        assert!(!ssh.join("pennair.conf").exists());
    }
}
