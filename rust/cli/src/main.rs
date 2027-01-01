use clap::Parser;
use cli::PennairCli;
use std::process::ExitCode;

mod apt;
mod auth;
mod cli;
mod config;
mod deps;
mod flash;
mod gateway;
mod mesh;
mod push;
mod python;
mod rootfs;
mod sh;
mod ssh_config;

fn main() -> ExitCode {
    let cli = PennairCli::parse();
    match cli.run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}
