use crate::config::{AptRepository, Deb};
use crate::sh;
use std::fmt::Write;
use std::{
    collections::{BTreeMap, BTreeSet},
    error::Error,
    path::Path,
};

const CMD_LIST_INSTALLED_PACKAGES: &str =
    r"dpkg-query -W -f='${Package} ${Version} ${db:Status-Abbrev}\n'";

// returned AptIndexTarget fields separated by tab characters for easy parsing
const CMD_LIST_APT_INDEXTARGETS: &str = concat!(
    "apt-get indextargets --no-release-info ",
    "--format '$(REPO_URI)\t$(RELEASE)\t$(COMPONENT)\t$(ARCHITECTURE)\t$(SOURCESENTRY)' ",
    "'Identifier: Packages'",
);

/// One package index required by the manifest for the target host.
#[derive(Clone)]
pub struct RequiredAptIndex {
    pub repository_name: String,
    pub repo_uri: String,
    pub allowed_mirrors: Vec<String>,
    pub release: String,
    pub component: String,
    pub architecture: String,
}

/// gets values returned from from 'apt-get indextargets'
pub struct AptIndexTarget {
    repo_uri: String,
    release: Option<String>,
    component: Option<String>,
    architecture: Option<String>,
    sources_entry: String,
}

impl AptIndexTarget {
    pub fn source_path(&self) -> Option<&Path> {
        let (path, line) = self.sources_entry.rsplit_once(':')?;
        if path.is_empty() || line.is_empty() || !line.bytes().all(|byte| byte.is_ascii_digit()) {
            return None;
        }

        Some(Path::new(path))
    }

    pub fn parse(line: &str) -> Result<Self, Box<dyn Error>> {
        let str_fields: Vec<&str> = line.split('\t').collect();
        let &[repo_uri, release, component, architecture, sources_entry] = str_fields.as_slice()
        else {
            return Err(format!(
                "expected 5 tab-separated APT fields, got {}",
                str_fields.len()
            )
            .into());
        };

        // repo_uri and sources_entry must be nonempty
        if repo_uri.is_empty() || repo_uri == "$(REPO_URI)" {
            return Err("missing required APT field REPO_URI".into());
        }

        if sources_entry.is_empty() || sources_entry == "$(SOURCESENTRY)" {
            return Err("missing required APT field SOURCESENTRY".into());
        }

        Ok(Self {
            repo_uri: repo_uri.to_owned(),
            release: (!release.is_empty() && release != "$(RELEASE)").then_some(release.to_owned()),
            component: (!component.is_empty() && component != "$(COMPONENT)")
                .then_some(component.to_owned()),
            architecture: (!architecture.is_empty() && architecture != "$(ARCHITECTURE)")
                .then_some(architecture.to_owned()),
            sources_entry: sources_entry.to_owned(),
        })
    }
}

pub fn query_apt_index_targets(
    host: Option<sh::SshTarget<'_>>,
) -> Result<Vec<AptIndexTarget>, Box<dyn Error>> {
    let out = sh::output(host, CMD_LIST_APT_INDEXTARGETS)?;
    let mut indextargets = Vec::new();

    for line in out.lines() {
        indextargets.push(AptIndexTarget::parse(line)?);
    }

    Ok(indextargets)
}

pub fn find_missing_apt_indexes(
    required: &[RequiredAptIndex],
    configured: &[AptIndexTarget], // already required system wide
) -> Vec<RequiredAptIndex> {
    let mut missing = Vec::new();

    for index in required {
        let canonical_uri = index.repo_uri.trim_end_matches('/');
        let is_configured = configured.iter().any(|target| {
            let uri = target.repo_uri.trim_end_matches('/');
            let uri_matches = uri == canonical_uri
                || index
                    .allowed_mirrors
                    .iter()
                    .any(|mirror| uri == mirror.trim_end_matches('/'));

            // For a flat repository, apt reports no release, component or architecture
            uri_matches
                && target.release.as_deref().unwrap_or("/") == index.release
                && target.component.as_deref().unwrap_or_default() == index.component
                && target.architecture.as_deref().unwrap_or_default() == index.architecture
        });

        if !is_configured {
            missing.push(index.clone());
        }
    }

    missing
}

/// Renders the complete contents of one managed APT source file.
/// Example TOML entry for one managed source file.
/// [apt.repositories.ubuntu]
/// managed_source_file = "pennair-ubuntu.sources"
/// prod_snapshot = "20261013T000000Z"
/// os = "ubuntu"
/// signed_by = "/usr/share/keyrings/ubuntu-archive-keyring.gpg"
/// components = ["main", "universe"]
pub fn plan_sources_file(
    repository: &AptRepository,
    indexes: &[RequiredAptIndex],
) -> Result<String, Box<dyn Error>> {
    let mut stanzas = BTreeMap::new();
    for index in indexes {
        // Require the URI, suite, and architecture to match the same source entry.
        let source_matches = repository.sources.iter().any(|source| {
            source.uri == index.repo_uri
                && source.suites.contains(&index.release)
                && (index.architecture.is_empty()
                    || source.architectures.contains(&index.architecture))
        });
        let component_matches = if repository.components.is_empty() {
            index.component.is_empty()
        } else {
            repository.components.contains(&index.component)
        };
        if !source_matches || !component_matches {
            return Err(format!(
                "APT index {} {} {} {} does not belong to the selected repository",
                index.repo_uri, index.release, index.component, index.architecture
            )
            .into());
        }

        // Combine components that share a URI, suite, and architecture.
        let key = (
            index.repo_uri.as_str(),
            index.release.as_str(),
            index.architecture.as_str(),
        );
        stanzas
            .entry(key)
            .or_insert_with(BTreeSet::new)
            .insert(index.component.as_str());
    }

    // Render each stanza with the repository's shared signing key.
    let signed_by = &repository.signed_by;
    let mut contents = String::new();
    for ((uri, suite, architecture), components) in stanzas {
        let components = components.into_iter().collect::<Vec<_>>().join(" ");
        if !contents.is_empty() {
            contents.push('\n');
        }
        if repository.components.is_empty() {
            // apt rejects Components when the suite is "/"
            writeln!(
                contents,
                "Types: deb\nURIs: {uri}\nSuites: {suite}\nSigned-By: {signed_by}"
            )?;
        } else {
            writeln!(
                contents,
                "Types: deb\nURIs: {uri}\nSuites: {suite}\nComponents: {components}\nArchitectures: {architecture}\nSigned-By: {signed_by}"
            )?;
        }
    }

    Ok(contents)
}

/// Downloads a repository's signing key to its `signed_by` path on the host.
pub fn install_key(
    host: Option<sh::SshTarget<'_>>,
    repository: &AptRepository,
) -> Result<(), Box<dyn Error>> {
    let path = &repository.signed_by;
    let url = repository
        .key_url
        .as_deref()
        .ok_or_else(|| format!("{path} is missing, and there's no key_url to download it from"))?;
    // Some keys are published as text and some as binary (ROS's is binary). apt wants
    // binary in a .gpg file, and `gpg --dearmor` converts text and leaves binary as is.
    // The key goes through a temp file because a shell variable would corrupt binary.
    let (url, path) = (sh::shell_quote(url), sh::shell_quote(path));
    let cmd = format!(
        "tmp=$(mktemp) && trap 'rm -f \"$tmp\"' EXIT && curl -fsSL {url} -o \"$tmp\" \
         && sudo gpg --batch --yes --dearmor -o {path} \"$tmp\""
    );
    sh::run(host, &cmd)
}

/// Fully installed APT packages and their versions.
pub fn installed_packages(
    host: Option<sh::SshTarget<'_>>,
) -> Result<BTreeMap<String, String>, Box<dyn Error>> {
    let out = sh::output(host, CMD_LIST_INSTALLED_PACKAGES)?;
    // "ii" means installed. Skip removed packages with leftover config files.
    Ok(out
        .lines()
        .filter_map(|line| {
            let mut fields = line.split(' ');
            let (name, version, status) = (fields.next()?, fields.next()?, fields.next()?);
            status
                .starts_with("ii")
                .then(|| (name.to_string(), version.to_string()))
        })
        .collect())
}

/// Returns missing packages and packages whose installed version differs from the pin.
pub fn find_missing_system_packages(
    required: &BTreeSet<String>,
    installed: &BTreeMap<String, String>,
) -> BTreeSet<String> {
    required
        .iter()
        .filter(|spec| {
            match spec.split_once('=') {
                // A pin must match the full installed version, just as it does in apt-get.
                Some((name, version)) => !installed
                    .get(name)
                    .is_some_and(|installed| installed == version),
                // Without a pin, any installed version satisfies the requirement.
                None => !installed.contains_key(*spec),
            }
        })
        .cloned()
        .collect()
}

/// Returns custom deb requirements that are missing or have an incompatible version.
pub fn find_unsatisfied_custom_debs(
    required: &[Deb],
    installed: &BTreeMap<String, String>,
) -> Vec<Deb> {
    required
        .iter()
        .filter(|deb| {
            !installed
                .get(&deb.package)
                .is_some_and(|version| version.starts_with(&deb.version))
        })
        .cloned()
        .collect()
}

#[cfg(test)]
mod tests {
    use super::{
        AptIndexTarget, RequiredAptIndex, find_missing_apt_indexes, find_missing_system_packages,
        plan_sources_file,
    };
    use crate::config::{AptRepository, AptSource};
    use std::collections::{BTreeMap, BTreeSet};

    const UBUNTU_ARCHIVE: &str = "http://archive.ubuntu.com/ubuntu";
    const UBUNTU_SECURITY: &str = "http://security.ubuntu.com/ubuntu";
    const ROS_ARCHIVE: &str = "http://packages.ros.org/ros2/ubuntu";
    const FLAT_URI: &str = "https://example.org/apt/";

    fn flat_index() -> RequiredAptIndex {
        RequiredAptIndex {
            architecture: String::new(),
            ..required_index(FLAT_URI, "/", "")
        }
    }

    fn repository(signed_by: &str, sources: &[(&str, &str)]) -> AptRepository {
        AptRepository {
            managed_source_file: None,
            prod_snapshot: String::new(),
            os: "ubuntu".to_owned(),
            signed_by: signed_by.to_owned(),
            key_url: None,
            components: vec!["main".to_owned(), "universe".to_owned()],
            sources: sources
                .iter()
                .map(|&(uri, suite)| AptSource {
                    architectures: vec!["amd64".to_owned()],
                    uri: uri.to_owned(),
                    allowed_mirrors: Vec::new(),
                    suites: vec![suite.to_owned()],
                })
                .collect(),
        }
    }

    fn required_index(uri: &str, suite: &str, component: &str) -> RequiredAptIndex {
        RequiredAptIndex {
            repository_name: "test".to_owned(),
            repo_uri: uri.to_owned(),
            allowed_mirrors: Vec::new(),
            release: suite.to_owned(),
            component: component.to_owned(),
            architecture: "amd64".to_owned(),
        }
    }

    #[test]
    fn pinned_packages_check_the_version() {
        let installed = BTreeMap::from([
            ("curl".to_string(), "8.5.0-2ubuntu10".to_string()),
            ("zenoh-bridge-ros2dds".to_string(), "1.8.0".to_string()),
        ]);
        let required = BTreeSet::from([
            "curl".to_string(),
            "curl=8.5".to_string(),
            "curl=8.5.0-2ubuntu10".to_string(),
            "zenoh-bridge-ros2dds=1.9.0".to_string(),
            "iw".to_string(),
        ]);
        let missing = find_missing_system_packages(&required, &installed);
        assert_eq!(
            missing,
            BTreeSet::from([
                "curl=8.5".to_string(),
                "iw".to_string(),
                "zenoh-bridge-ros2dds=1.9.0".to_string(),
            ])
        );
    }

    #[test]
    fn plan_sources_file_returns_empty_for_no_indexes() {
        let ubuntu = repository(
            "/usr/share/keyrings/ubuntu-archive-keyring.gpg",
            &[(UBUNTU_ARCHIVE, "noble")],
        );

        assert_eq!(plan_sources_file(&ubuntu, &[]).unwrap(), "");
    }

    #[test]
    fn plan_sources_file_rejects_indexes_from_different_repositories() {
        let ubuntu = repository(
            "/usr/share/keyrings/ubuntu-archive-keyring.gpg",
            &[(UBUNTU_ARCHIVE, "noble")],
        );
        let ros = repository(
            "/usr/share/keyrings/ros2-archive-keyring.gpg",
            &[(ROS_ARCHIVE, "noble")],
        );
        let ros_index = required_index(ROS_ARCHIVE, "noble", "main");

        assert!(plan_sources_file(&ros, std::slice::from_ref(&ros_index)).is_ok());
        let mixed = [required_index(UBUNTU_ARCHIVE, "noble", "main"), ros_index];
        assert!(plan_sources_file(&ubuntu, &mixed).is_err());
    }

    #[test]
    fn plan_sources_file_renders_each_stanza() {
        let ubuntu = repository(
            "/usr/share/keyrings/ubuntu-archive-keyring.gpg",
            &[
                (UBUNTU_ARCHIVE, "noble"),
                (UBUNTU_SECURITY, "noble-security"),
            ],
        );
        let indexes = [
            required_index(UBUNTU_SECURITY, "noble-security", "universe"),
            required_index(UBUNTU_ARCHIVE, "noble", "universe"),
            required_index(UBUNTU_ARCHIVE, "noble", "main"),
        ];

        let contents = plan_sources_file(&ubuntu, &indexes).unwrap();
        assert_eq!(
            contents,
            "Types: deb\n\
             URIs: http://archive.ubuntu.com/ubuntu\n\
             Suites: noble\n\
             Components: main universe\n\
             Architectures: amd64\n\
             Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg\n\
             \n\
             Types: deb\n\
             URIs: http://security.ubuntu.com/ubuntu\n\
             Suites: noble-security\n\
             Components: universe\n\
             Architectures: amd64\n\
             Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg\n"
        );
    }

    #[test]
    fn plan_sources_file_renders_flat_repository() {
        let mut flat = repository("/usr/share/keyrings/example.gpg", &[(FLAT_URI, "/")]);
        flat.components.clear();

        assert_eq!(
            plan_sources_file(&flat, &[flat_index()]).unwrap(),
            "Types: deb\n\
             URIs: https://example.org/apt/\n\
             Suites: /\n\
             Signed-By: /usr/share/keyrings/example.gpg\n"
        );
    }

    #[test]
    fn find_missing_matches_flat_repository() {
        // what apt-get indextargets prints for a "Suites: /" entry
        let line = format!(
            "{FLAT_URI}\t\t$(COMPONENT)\t$(ARCHITECTURE)\t/etc/apt/sources.list.d/flat.sources:1"
        );
        let configured = AptIndexTarget::parse(&line).unwrap();

        assert!(find_missing_apt_indexes(&[flat_index()], &[configured]).is_empty());
    }

    #[test]
    fn find_missing_repositories_returns_only_missing_index() {
        let required = ["main", "universe"].map(|component| RequiredAptIndex {
            repository_name: "ubuntu".to_owned(),
            repo_uri: "http://ports.ubuntu.com/ubuntu-ports".to_owned(),
            allowed_mirrors: vec!["https://example.org/ubuntu-ports".to_owned()],
            release: "noble".to_owned(),
            component: component.to_owned(),
            architecture: "arm64".to_owned(),
        });
        for uri in [
            "http://ports.ubuntu.com/ubuntu-ports/",
            "https://example.org/ubuntu-ports/",
        ] {
            let line = format!("{uri}\tnoble\tmain\tarm64\t/etc/apt/sources.list:1");
            let configured = AptIndexTarget::parse(&line).expect("valid configured APT index");
            let missing = find_missing_apt_indexes(&required, &[configured]);

            assert_eq!(missing.len(), 1, "configured URI {uri}");
            assert_eq!(missing[0].component, "universe");
        }
    }

    #[test]
    fn parse_accepts_ubuntu_repository() {
        let line = "http://ports.ubuntu.com/ubuntu-ports/\tnoble\tmain\tarm64\t/etc/apt/sources.list.d/ubuntu.sources:1";
        let target = AptIndexTarget::parse(line).expect("expected a valid Ubuntu repository");

        assert_eq!(target.repo_uri, "http://ports.ubuntu.com/ubuntu-ports/");
        assert_eq!(target.release.as_deref(), Some("noble"));
        assert_eq!(target.component.as_deref(), Some("main"));
        assert_eq!(target.architecture.as_deref(), Some("arm64"));
        assert_eq!(
            target.sources_entry,
            "/etc/apt/sources.list.d/ubuntu.sources:1"
        );
    }

    #[test]
    fn parse_accepts_flat_repository() {
        let line = "https://example.org/apt/\t\t$(COMPONENT)\t$(ARCHITECTURE)\t/etc/apt/sources.list.d/flat.list:1";
        let target = AptIndexTarget::parse(line).expect("expected a valid flat repository");

        assert_eq!(target.repo_uri, "https://example.org/apt/");
        assert_eq!(target.release, None);
        assert_eq!(target.component, None);
        assert_eq!(target.architecture, None);
        assert_eq!(target.sources_entry, "/etc/apt/sources.list.d/flat.list:1");
    }

    #[test]
    fn parse_rejects_unresolved_required_placeholders() {
        for line in [
            "$(REPO_URI)\tnoble\tmain\tarm64\t/etc/apt/sources.list:1",
            "http://ports.ubuntu.com/ubuntu-ports/\tnoble\tmain\tarm64\t$(SOURCESENTRY)",
        ] {
            assert!(AptIndexTarget::parse(line).is_err(), "{line:?}");
        }
    }

    #[test]
    fn parse_rejects_wrong_field_count() {
        for line in [
            "http://ports.ubuntu.com/ubuntu-ports/\tnoble\tmain\tarm64",
            "http://ports.ubuntu.com/ubuntu-ports/\tnoble\tmain\tarm64\t/etc/apt/sources.list:1\textra",
        ] {
            assert!(AptIndexTarget::parse(line).is_err(), "{line:?}");
        }
    }

    #[test]
    fn parse_rejects_missing_repo_uri() {
        let line = "\tnoble\tmain\tarm64\t/etc/apt/sources.list.d/ubuntu.sources:1";
        assert!(AptIndexTarget::parse(line).is_err());
    }

    #[test]
    fn parse_rejects_missing_sources_entry() {
        let line = "http://ports.ubuntu.com/ubuntu-ports/\tnoble\tmain\tarm64\t";
        assert!(AptIndexTarget::parse(line).is_err());
    }
}
