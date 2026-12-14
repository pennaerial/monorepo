use clap::Parser;
use std::process::ExitCode;

mod apt;
mod cli;
mod config;
mod deps;
mod flash;
mod gateway;
mod push;
mod python;
mod sh;
use cli::PennairCli;
mod rootfs;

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
