//! Run the bundled laptop mesh script without requiring a checkout at runtime.

use clap::Subcommand;
use std::error::Error;
use xshell::{Shell, cmd};

const SCRIPT: &str = include_str!("../scripts/mesh.sh");

#[derive(Debug, Subcommand)]
pub enum MeshCommand {
    /// Join rosmesh
    Up {
        /// USB Wi-Fi adapter, required if multiple wlx* adapters are present
        #[arg(short, long)]
        adapter: Option<String>,

        /// Mesh frequency in MHz
        #[arg(
            short,
            long,
            env = "MESH_FREQ",
            default_value = "5745",
            value_parser = ["2437", "5745"]
        )]
        frequency: String,

        /// Laptop mesh IPv4 address
        #[arg(short, long, env = "MESH_IP", default_value = "10.10.0.254")]
        ip: String,
    },
    /// Leave rosmesh and return the adapter to NetworkManager
    Down {
        /// USB Wi-Fi adapter used to join the mesh
        #[arg(short, long)]
        adapter: Option<String>,
    },
}

pub fn run(command: MeshCommand) -> Result<(), Box<dyn Error>> {
    if !cfg!(target_os = "linux") {
        return Err("pennair mesh requires Linux".into());
    }
    let sh = Shell::new()?;
    let command = match command {
        MeshCommand::Up {
            adapter,
            frequency,
            ip,
        } => {
            let up = cmd!(sh, "sudo MESH_FREQ={frequency} MESH_IP={ip} bash -s -- up");
            up.args(adapter)
        }
        MeshCommand::Down { adapter } => cmd!(sh, "sudo bash -s -- down").args(adapter),
    };
    command.stdin(SCRIPT).quiet().run()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cli::{Commands, PennairCli};
    use clap::Parser;

    #[test]
    fn accepts_optional_adapter_for_both_actions() {
        for action in ["up", "down"] {
            PennairCli::try_parse_from(["pennair", "mesh", action]).unwrap();
            for flag in ["-a", "--adapter"] {
                let argv = ["pennair", "mesh", action, flag, "wlx1234"];
                PennairCli::try_parse_from(argv).unwrap();
            }
            let positional = ["pennair", "mesh", action, "wlx1234"];
            assert!(PennairCli::try_parse_from(positional).is_err());
        }
    }

    #[test]
    fn parses_short_and_long_mesh_options() {
        for (args, expected) in [
            ("-a wlx1234 -f 2437 -i 10.10.0.20", "2437"),
            ("--adapter wlx1234 --frequency 5745 --ip 10.10.0.20", "5745"),
        ] {
            let argv = ["pennair", "mesh", "up"]
                .into_iter()
                .chain(args.split_whitespace());
            let cli = PennairCli::try_parse_from(argv).unwrap();
            let Commands::Mesh(MeshCommand::Up {
                adapter,
                frequency,
                ip,
            }) = cli.command
            else {
                panic!("expected mesh up");
            };
            assert_eq!(adapter.as_deref(), Some("wlx1234"));
            assert_eq!(frequency, expected);
            assert_eq!(ip, "10.10.0.20");
        }
    }

    #[test]
    fn rejects_other_frequencies_before_running_the_script() {
        for frequency in ["2412", "5180", "5746", "5GHz"] {
            let argv = ["pennair", "mesh", "up", "-f", frequency];
            let err = PennairCli::try_parse_from(argv).unwrap_err();
            assert_eq!(err.kind(), clap::error::ErrorKind::InvalidValue);
        }
    }

    #[test]
    fn embedded_script_parses_without_running_it() {
        let sh = Shell::new().unwrap();
        cmd!(sh, "bash -n").stdin(SCRIPT).run().unwrap();
    }
}
