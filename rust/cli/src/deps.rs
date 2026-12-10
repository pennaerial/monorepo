use crate::apt::RequiredAptIndex;
use crate::config::{Deb, MonorepoConfig, load_config};
use crate::{apt, python, sh};
use clap::{Args, Subcommand};
use pep440_rs::Version;
use pep508_rs::{PackageName, Requirement};
use std::collections::{BTreeMap, BTreeSet};
use std::error::Error;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

/// How far a host's clock can be from this machine's before sync sets it.
/// Further off and HTTPS downloads and apt fail.
const MAX_CLOCK_OFFSET_SECS: i64 = 120;

pub fn run_deps(args: DepsArgs, manifest: Option<&Path>) -> Result<(), Box<dyn Error>> {
    let (_, config) = load_config(manifest)?;
    let (dev, host) = match &args.command {
        DepsCommand::Check { dev, host, .. } | DepsCommand::Sync { dev, host, .. } => {
            (*dev, host.as_deref())
        }
    };
    let env_name = if dev { "dev" } else { "prod" };
    let session = match host {
        Some(host) => Some(sh::SshSession::connect(host)?),
        None => None,
    };
    let target = session.as_ref().map(sh::SshSession::target);
    match args.command {
        DepsCommand::Check { .. } => check(&config, env_name, target),
        DepsCommand::Sync { .. } => sync(&config, env_name, target),
    }
}

/// Fails if anything the environment needs isn't installed.
pub fn check(
    config: &MonorepoConfig,
    env_name: &str,
    host: Option<sh::SshTarget<'_>>,
) -> Result<(), Box<dyn Error>> {
    if let Some(offset) = clock_offset(host)? {
        println!(
            "clock is {}; deps sync sets it from this machine",
            describe_offset(offset)
        );
    }
    let missing = find_missing(config, env_name, host)?;
    if missing.count() > 0 {
        return Err(format!("{} missing dependencies", missing.count()).into());
    }
    println!("all dependencies installed");
    Ok(())
}

/// How many seconds `host`'s clock is ahead of this machine's, if it's off by too much.
/// Always `None` without a host: this machine is the reference.
fn clock_offset(host: Option<sh::SshTarget<'_>>) -> Result<Option<i64>, Box<dyn Error>> {
    let Some(host) = host else { return Ok(None) };
    let remote: i64 = sh::output(Some(host), "date -u +%s")?.trim().parse()?;
    let local = SystemTime::now().duration_since(UNIX_EPOCH)?.as_secs() as i64;
    let offset = remote - local;
    Ok((offset.abs() > MAX_CLOCK_OFFSET_SECS).then_some(offset))
}

/// "13 days behind", "5 minutes ahead"
fn describe_offset(offset: i64) -> String {
    let secs = offset.abs();
    let (amount, unit) = match secs {
        86400.. => (secs / 86400, "day"),
        3600.. => (secs / 3600, "hour"),
        _ => (secs / 60, "minute"),
    };
    let plural = if amount == 1 { "" } else { "s" };
    let direction = if offset < 0 { "behind" } else { "ahead" };
    format!("{amount} {unit}{plural} {direction}")
}

/// Sets a host's clock from this machine's. Pis have no hardware clock.
pub fn set_clock(host: sh::SshTarget<'_>) -> Result<(), Box<dyn Error>> {
    let now = SystemTime::now().duration_since(UNIX_EPOCH)?.as_secs();
    let cmd =
        format!("sudo date -u -s @{now} > /dev/null && sudo systemctl restart systemd-timesyncd");
    sh::run(Some(host), &cmd)
}

/// Installs missing apt and python packages, then checks again.
/// Needs internet and sudo only when something is missing.
pub fn sync(
    config: &MonorepoConfig,
    env_name: &str,
    host: Option<sh::SshTarget<'_>>,
) -> Result<(), Box<dyn Error>> {
    let missing = find_missing(config, env_name, host)?;

    if missing.count() == 0 {
        println!("all dependencies installed");
        return Ok(());
    }

    if let (Some(host), Some(offset)) = (host, clock_offset(host)?) {
        set_clock(host)?;
        println!(
            "clock was {}; set it from this machine",
            describe_offset(offset)
        );
    }

    // apt-get update refuses a repository whose key file is missing, so keys go first
    for name in &missing.apt_keys {
        apt::install_key(host, &config.apt.repositories[name])?;
    }

    // Group missing APT indexes by repository.
    let mut indexes_by_repo: BTreeMap<String, Vec<RequiredAptIndex>> = BTreeMap::new();

    for index in missing.apt_indexes {
        let name = index.repository_name.clone();
        indexes_by_repo.entry(name).or_default().push(index);
    }

    let mut source_file_updates: Vec<(&str, String)> = Vec::new();
    for (name, indexes) in &indexes_by_repo {
        // TOOD: make this helper function instead
        let repository = config
            .apt
            .repositories
            .get(name)
            .ok_or_else(|| format!("unknown APT repository '{name}'"))?;

        // TOOD: make this helper function instead
        let filename = repository
            .managed_source_file
            .as_deref()
            .ok_or_else(|| format!("APT repository '{name}' has no managed_source_file"))?;

        let planned_update = apt::plan_sources_file(repository, indexes)?;
        source_file_updates.push((filename, planned_update));
    }

    apply_source_file_updates(host, &source_file_updates)?;

    // apt packages (repositories and custom pennair debs)
    if !missing.apt.is_empty() || !missing.debs.is_empty() {
        // download each release tarball and check its .deb, then install everything with one apt call
        let mut cmd = String::from("set -e; cd $(mktemp -d); ");
        for deb in &missing.debs {
            let url = &deb.url;
            cmd += &format!("curl -fsSL {url} | tar -xz; sha256sum -c SHA256SUMS; ");
        }
        let debs = if missing.debs.is_empty() {
            ""
        } else {
            "./*.deb"
        };
        cmd += &format!(
            "sudo apt-get update && sudo apt-get install -y {} {debs}",
            missing
                .apt
                .iter()
                .map(String::as_str)
                .collect::<Vec<_>>()
                .join(" ")
        );
        sh::run(host, &cmd)?;
    } else if !source_file_updates.is_empty() || !missing.apt_keys.is_empty() {
        sh::run(host, "sudo apt-get update")?;
    }
    if !missing.python.is_empty() {
        // pip installs for the current user, or system-wide when run as root (the image build).
        // pin numpy to the apt version. Without the pin, pip installs numpy 2, which breaks ROS.
        let requirements: Vec<String> = missing.python.iter().map(|r| format!("'{r}'")).collect();
        sh::run(
            host,
            // TODO: Fix this numpy workaround
            &format!(
                "python3 -m pip install --break-system-packages {} \
                 \"numpy==$(python3 -c 'import numpy; print(numpy.__version__)')\"",
                requirements.join(" ")
            ),
        )?;
    }
    check(config, env_name, host)
}

/// What the environment needs that isn't installed.
struct Missing {
    apt_keys: Vec<String>,
    apt_indexes: Vec<apt::RequiredAptIndex>,
    apt: BTreeSet<String>,
    python: BTreeSet<Requirement>,
    debs: Vec<Deb>,
}

impl Missing {
    fn count(&self) -> usize {
        self.apt_keys.len()
            + self.apt_indexes.len()
            + self.apt.len()
            + self.python.len()
            + self.debs.len()
    }
}

/// Compares the environment's groups against what's installed and prints what's missing.
fn find_missing(
    config: &MonorepoConfig,
    env_name: &str,
    host: Option<sh::SshTarget<'_>>,
) -> Result<Missing, Box<dyn Error>> {
    println!(
        "checking {env_name} dependencies on {}",
        host.map(|target| target.host).unwrap_or("this machine")
    );
    let env = config
        .environments
        .get(env_name)
        .ok_or(format!("no [environments.{env_name}] in manifest"))?;

    let mut apt_required_packages = BTreeSet::new();
    let mut python_requirement_strings = BTreeSet::new();
    let mut debs = Vec::new();
    let mut apt_repository_names = BTreeSet::new();

    for name in &env.groups {
        let group = config.groups.get(name).ok_or(format!(
            "environment '{env_name}' uses unknown group '{name}'"
        ))?;

        // get all used apt repository ids (names)
        if let Some(repositories) = &group.repositories {
            apt_repository_names.extend(repositories.iter().map(String::as_str));
        }

        apt_required_packages.extend(group.packages.iter().cloned());
        python_requirement_strings.extend(group.python_packages.iter().cloned());
        debs.extend(group.debs.iter().cloned());
    }
    let architecture = sh::output(host, "dpkg --print-architecture")?;

    let required_indexes =
        required_apt_indexes(config, env_name, &apt_repository_names, architecture.trim())?;
    let configured_system_indexes = apt::query_apt_index_targets(host)?;

    // repositories whose signing key isn't on the host yet
    let mut missing_apt_keys = Vec::new();
    for &name in &apt_repository_names {
        if !sh::exists(host, Path::new(&config.apt.repositories[name].signed_by))? {
            missing_apt_keys.push(name.to_owned());
        }
    }

    let missing_apt_indexes =
        apt::find_missing_apt_indexes(&required_indexes, &configured_system_indexes);

    let apt_installed = apt::installed_packages(host)?;
    let missing_system_apt =
        apt::find_missing_system_packages(&apt_required_packages, &apt_installed);
    let unsatisfied_debs = apt::find_unsatisfied_custom_debs(&debs, &apt_installed);

    // Validate requirements before querying system
    let python_required = python::parse_requirements(&python_requirement_strings)?;
    let python_installed = python::installed_packages(host)?;
    let python_unsatisfied =
        python::find_unsatisfied_requirements(&python_required, &python_installed)?;

    // show status reports
    for name in &missing_apt_keys {
        println!(
            "apt key missing: {}",
            config.apt.repositories[name].signed_by
        );
    }
    report_apt_indexes(&required_indexes, &missing_apt_indexes);
    report_system_apt(&apt_required_packages, &missing_system_apt);
    report_custom_debs(&debs, &apt_installed, &unsatisfied_debs);
    report_python(&python_required, &python_installed, &python_unsatisfied);

    Ok(Missing {
        apt_keys: missing_apt_keys,
        apt_indexes: missing_apt_indexes,
        apt: missing_system_apt,
        python: python_unsatisfied,
        debs: unsatisfied_debs,
    })
}

fn required_apt_indexes(
    config: &MonorepoConfig,
    env_name: &str,
    repository_names: &BTreeSet<&str>,
    architecture: &str,
) -> Result<Vec<RequiredAptIndex>, Box<dyn Error>> {
    let mut indexes = Vec::new();

    for &name in repository_names {
        let repository = config.apt.repositories.get(name).ok_or_else(|| {
            format!("environment '{env_name}' references unknown APT repository '{name}'")
        })?;

        // skip repository source if arch doesn't match
        for source in &repository.sources {
            if !source.architectures.iter().any(|arch| arch == architecture) {
                continue;
            }

            // A flat repository has one Packages file, for every architecture
            if repository.components.is_empty() {
                indexes.push(RequiredAptIndex {
                    repository_name: name.to_owned(),
                    repo_uri: source.uri.clone(),
                    allowed_mirrors: source.allowed_mirrors.clone(),
                    release: "/".to_owned(),
                    component: String::new(),
                    architecture: String::new(),
                });
                continue;
            }

            for release in &source.suites {
                for component in &repository.components {
                    indexes.push(RequiredAptIndex {
                        repository_name: name.to_owned(),
                        repo_uri: source.uri.clone(),
                        allowed_mirrors: source.allowed_mirrors.clone(),
                        release: release.clone(),
                        component: component.clone(),
                        architecture: architecture.to_owned(),
                    });
                }
            }
        }
    }

    Ok(indexes)
}

/// Appends generated stanzas while preserving the existing source file.
fn append_source_stanzas(existing: &str, additions: &str) -> String {
    if additions.is_empty() {
        return existing.to_owned();
    }

    let separator = if existing.is_empty() || existing.ends_with("\n\n") {
        ""
    } else if existing.ends_with('\n') {
        "\n"
    } else {
        "\n\n"
    };

    format!("{existing}{separator}{additions}")
}

fn apply_source_file_updates(
    host: Option<sh::SshTarget<'_>>,
    updates: &[(&str, String)],
) -> Result<(), Box<dyn Error>> {
    if updates.is_empty() {
        return Ok(());
    }
    let sources_dir = Path::new("/etc/apt/sources.list.d");
    // saves current file states for rollback in case of invalid apt sources configuration
    let mut rollback_map: BTreeMap<&str, Option<String>> = BTreeMap::new();

    // build rollback_map
    for (filename, _) in updates {
        // TODO: Move this logic into custom config validation
        let valid_filename = filename.ends_with(".sources")
            && filename
                .bytes()
                .all(|byte| byte.is_ascii_alphanumeric() || matches!(byte, b'.' | b'_' | b'-'));

        if !valid_filename {
            return Err(format!("invalid managed APT source filename '{filename}'").into());
        }

        if rollback_map.contains_key(filename) {
            return Err(format!("duplicate managed APT source filename '{filename}'").into());
        }

        rollback_map.insert(filename, sh::read_file(host, &sources_dir.join(filename))?);
    }

    for &(filename, ref additions) in updates {
        let path = sources_dir.join(filename);
        let existing = rollback_map[filename].as_deref().unwrap_or_default();
        let updated = append_source_stanzas(existing, additions);
        sh::write_file_atomic(host, &path, &updated)?;
    }

    println!("Checking updated APT sources with apt-get indextargets...");
    let indexes = match apt::query_apt_index_targets(host) {
        Ok(indexes) => indexes,
        Err(error) => {
            eprintln!("APT source validation failed. Restoring original source files...");
            let mut rollback_errors = Vec::new();
            for (filename, original) in rollback_map {
                let path = sources_dir.join(filename);
                let restored = match original {
                    Some(contents) => sh::write_file_atomic(host, &path, &contents),
                    None => sh::remove_file(host, &path),
                };
                if let Err(restore_error) = restored {
                    rollback_errors.push(format!("{filename}: {restore_error}"));
                }
            }

            if rollback_errors.is_empty() {
                eprintln!("Original APT source files restored.");
                return Err(error);
            }
            return Err(format!(
                "{error}\nAPT source rollback failed:\n{}",
                rollback_errors.join("\n")
            )
            .into());
        }
    };
    println!(
        "APT accepted the source configuration ({} index targets).",
        indexes.len()
    );

    Ok(())
}

/// Reports required APT indexes that are missing from the host's configuration.
fn report_apt_indexes(required: &[RequiredAptIndex], missing: &[RequiredAptIndex]) {
    println!(
        "apt indexes: {}/{} configured",
        required.len() - missing.len(),
        required.len()
    );

    for index in missing {
        println!(
            "  missing: {} {} {} {}",
            index.repo_uri, index.release, index.component, index.architecture
        );
    }
}

/// Reports required system APT packages that are not installed.
fn report_system_apt(required: &BTreeSet<String>, missing: &BTreeSet<String>) {
    println!(
        "apt: {}/{} installed",
        required.len() - missing.len(),
        required.len()
    );

    for name in missing {
        println!("  missing: {name}");
    }
}

/// Reports missing or incompatible Python requirements.
fn report_python(
    required: &BTreeSet<Requirement>,
    installed: &BTreeMap<PackageName, Version>,
    unsatisfied: &BTreeSet<Requirement>,
) {
    println!(
        "python: {}/{} satisfied",
        required.len() - unsatisfied.len(),
        required.len()
    );

    for requirement in unsatisfied {
        match installed.get(&requirement.name) {
            Some(version) => {
                println!("  incompatible: {requirement} (installed: {version})");
            }
            None => println!("  missing: {requirement}"),
        }
    }
}

/// Reports missing or incompatible custom deb requirements.
fn report_custom_debs(required: &[Deb], installed: &BTreeMap<String, String>, unsatisfied: &[Deb]) {
    println!(
        "debs: {}/{} satisfied",
        required.len() - unsatisfied.len(),
        required.len()
    );
    for deb in unsatisfied {
        match installed.get(&deb.package) {
            Some(version) => println!(
                "  incompatible: {} {} (installed: {version})",
                deb.package, deb.version
            ),
            None => println!("  missing: {} {}", deb.package, deb.version),
        }
    }
}

#[derive(Args, Debug)]
pub struct DepsArgs {
    #[command(subcommand)]
    pub command: DepsCommand,
}

#[derive(Subcommand, Debug)]
pub enum DepsCommand {
    /// Check that everything monorepo.toml lists is installed
    Check {
        #[arg(long, conflicts_with = "prod", required_unless_present = "prod")]
        dev: bool,

        #[arg(long)]
        prod: bool,

        /// Check a remote machine over ssh, e.g. penn@air-03.local
        #[arg(long)]
        host: Option<String>,
    },
    /// Install missing apt and python packages listed in monorepo.toml
    Sync {
        #[arg(long, conflicts_with = "prod", required_unless_present = "prod")]
        dev: bool,

        #[arg(long)]
        prod: bool,

        /// Sync a remote machine over ssh, e.g. penn@air-03.local
        #[arg(long)]
        host: Option<String>,
    },
}

#[cfg(test)]
mod tests {
    use super::{BTreeSet, MonorepoConfig, required_apt_indexes};

    const ARM_URI: &str = "http://ports.ubuntu.com/ubuntu-ports";
    const TEST_MANIFEST: &str = r#"
[target]
ubuntu = "24.04"
architectures = ["amd64", "arm64"]

[groups]
[environments]

[apt.repositories.ubuntu]
prod_snapshot = "20261013T000000Z"
os = "ubuntu"
signed_by = "/usr/share/keyrings/ubuntu-archive-keyring.gpg"
components = ["main", "universe"]

[[apt.repositories.ubuntu.sources]]
architectures = ["arm64"]
uri = "http://ports.ubuntu.com/ubuntu-ports"
suites = ["noble", "noble-updates"]

[deploy]
paths = []
"#;

    #[test]
    fn required_apt_indexes_expands_suites_and_components() {
        let config: MonorepoConfig = toml::from_str(TEST_MANIFEST).expect("valid test manifest");
        let indexes = required_apt_indexes(&config, "prod", &BTreeSet::from(["ubuntu"]), "arm64")
            .expect("Ubuntu repository is defined");

        assert_eq!(indexes.len(), 4);
        let actual: BTreeSet<_> = indexes
            .iter()
            .map(|index| {
                (
                    index.repo_uri.as_str(),
                    index.release.as_str(),
                    index.component.as_str(),
                    index.architecture.as_str(),
                )
            })
            .collect();
        assert_eq!(
            actual,
            BTreeSet::from([
                (ARM_URI, "noble", "main", "arm64"),
                (ARM_URI, "noble", "universe", "arm64"),
                (ARM_URI, "noble-updates", "main", "arm64"),
                (ARM_URI, "noble-updates", "universe", "arm64"),
            ])
        );
    }

    #[test]
    fn required_apt_indexes_rejects_unknown_repository() {
        let config: MonorepoConfig = toml::from_str(TEST_MANIFEST).expect("valid test manifest");
        let names = BTreeSet::from(["unknown"]);

        assert!(required_apt_indexes(&config, "prod", &names, "arm64").is_err());
    }

    #[test]
    fn required_apt_indexes_returns_empty_for_no_repositories() {
        let config: MonorepoConfig = toml::from_str(TEST_MANIFEST).expect("valid test manifest");
        let indexes = required_apt_indexes(&config, "prod", &BTreeSet::new(), "arm64")
            .expect("an empty repository selection is valid");

        assert!(indexes.is_empty());
    }

    #[test]
    fn required_apt_indexes_selects_sources_for_host_architecture() {
        const AMD_URI: &str = "http://archive.ubuntu.com/ubuntu";
        const SHARED_URI: &str = "https://example.org/shared";
        let manifest = format!(
            r#"{TEST_MANIFEST}
[[apt.repositories.ubuntu.sources]]
architectures = ["amd64"]
uri = "{AMD_URI}"
suites = ["noble"]

[[apt.repositories.ubuntu.sources]]
architectures = ["amd64", "arm64"]
uri = "{SHARED_URI}"
suites = ["noble"]
"#
        );
        let config: MonorepoConfig = toml::from_str(&manifest).expect("valid test manifest");
        let names = BTreeSet::from(["ubuntu"]);

        for (architecture, native_uri, expected_count) in
            [("arm64", ARM_URI, 6), ("amd64", AMD_URI, 4)]
        {
            let indexes = required_apt_indexes(&config, "prod", &names, architecture)
                .expect("Ubuntu repository is defined");
            let actual: BTreeSet<_> = indexes
                .iter()
                .map(|index| (index.repo_uri.as_str(), index.architecture.as_str()))
                .collect();

            assert_eq!(indexes.len(), expected_count);
            assert_eq!(
                actual,
                BTreeSet::from([(native_uri, architecture), (SHARED_URI, architecture)])
            );
        }
    }
}
