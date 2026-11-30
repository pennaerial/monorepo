use crate::config::Deb;
use crate::sh;
use std::{
    collections::{BTreeMap, BTreeSet},
    error::Error,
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

pub fn query_apt_index_targets(host: Option<&str>) -> Result<Vec<AptIndexTarget>, Box<dyn Error>> {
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
                || index.allowed_mirrors.iter().any(|mirror| uri == mirror.trim_end_matches('/'));

            uri_matches
                && target.release.as_deref() == Some(index.release.as_str())
                && target.component.as_deref() == Some(index.component.as_str())
                && target.architecture.as_deref() == Some(index.architecture.as_str())
        });

        if !is_configured {
            missing.push(index.clone());
        }
    }

    missing
}

/// Fully installed APT packages and their versions.
pub fn installed_packages(host: Option<&str>) -> Result<BTreeMap<String, String>, Box<dyn Error>> {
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

/// Returns required system package names that are not installed.
pub fn find_missing_system_packages(
    required: &BTreeSet<String>,
    installed: &BTreeMap<String, String>,
) -> BTreeSet<String> {
    required
        .iter()
        .filter(|name| !installed.contains_key(*name))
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
    use super::{AptIndexTarget, RequiredAptIndex, find_missing_apt_indexes};

    #[test]
    fn find_missing_repositories_returns_only_missing_index() {
        let required = ["main", "universe"].map(|component| RequiredAptIndex {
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
