#!/usr/bin/env bash

deploy_root_default() {
    printf '%s\n' "${DEPLOY_ROOT_DEFAULT:-$HOME/pennair-deploy}"
}

deploy_init_paths() {
    DEPLOY_ROOT="${DEPLOY_ROOT:-$(deploy_root_default)}"
    RELEASES_DIR="$DEPLOY_ROOT/releases"
    CURRENT_LINK="$DEPLOY_ROOT/current"
    PREVIOUS_LINK="$DEPLOY_ROOT/previous"
    CONFIG_DIR="$DEPLOY_ROOT/config"
    BIN_DIR="$DEPLOY_ROOT/bin"
    SYSTEMD_DIR="$DEPLOY_ROOT/systemd"
}

deploy_info() {
    printf '[INFO] %s\n' "$*"
}

deploy_warn() {
    printf '[WARN] %s\n' "$*" >&2
}

deploy_error() {
    printf '[ERROR] %s\n' "$*" >&2
    exit 1
}

deploy_require_cmds() {
    local missing=()
    local cmd
    for cmd in "$@"; do
        if ! command -v "$cmd" >/dev/null 2>&1; then
            missing+=("$cmd")
        fi
    done

    if ((${#missing[@]} > 0)); then
        deploy_error "Missing required commands: ${missing[*]}"
    fi
}

deploy_python_has_apriltag() {
    python3 -c "import apriltag" >/dev/null 2>&1
}

deploy_python_has_pydantic_v2() {
    python3 - <<'PY' >/dev/null 2>&1
try:
    import pydantic

    version = getattr(pydantic, "__version__", "0")
    major = int(version.split(".", 1)[0])
except Exception:
    raise SystemExit(1)

raise SystemExit(0 if major >= 2 else 1)
PY
}

deploy_clock_is_synchronized() {
    if ! command -v timedatectl >/dev/null 2>&1; then
        return 1
    fi

    local key value
    for key in NTPSynchronized SystemClockSynchronized; do
        value="$(timedatectl show -p "$key" --value 2>/dev/null || true)"
        if [[ "$value" == "yes" ]]; then
            return 0
        fi
    done

    return 1
}

deploy_fetch_http_time_epoch() {
    local url="$1"

    if command -v python3 >/dev/null 2>&1; then
        python3 - "$url" <<'PY'
import sys
import urllib.request
from email.utils import parsedate_to_datetime

url = sys.argv[1]
req = urllib.request.Request(url, method="GET")
with urllib.request.urlopen(req, timeout=5) as resp:
    date_header = resp.headers.get("Date")
    if not date_header:
        raise SystemExit(1)
    dt = parsedate_to_datetime(date_header)
    print(int(dt.timestamp()))
PY
        return $?
    fi

    return 1
}

deploy_http_time_fallback() {
    local runner="${1:-}"
    local urls="${HTTP_TIME_URLS:-http://connectivity-check.ubuntu.com/ http://ports.ubuntu.com/ubuntu-ports/ http://archive.ubuntu.com/ubuntu/}"
    local url epoch

    for url in $urls; do
        epoch="$(deploy_fetch_http_time_epoch "$url" 2>/dev/null || true)"
        if [[ -z "$epoch" ]]; then
            continue
        fi

        deploy_info "Setting system clock from HTTP Date header: $url"
        if [[ -n "$runner" ]]; then
            "$runner" timedatectl set-ntp false >/dev/null 2>&1 || true
            "$runner" date -u -s "@$epoch" >/dev/null
            "$runner" hwclock --systohc >/dev/null 2>&1 || true
            "$runner" timedatectl set-ntp true >/dev/null 2>&1 || true
            "$runner" systemctl restart systemd-timesyncd >/dev/null 2>&1 || true
        else
            timedatectl set-ntp false >/dev/null 2>&1 || true
            date -u -s "@$epoch" >/dev/null
            hwclock --systohc >/dev/null 2>&1 || true
            timedatectl set-ntp true >/dev/null 2>&1 || true
            systemctl restart systemd-timesyncd >/dev/null 2>&1 || true
        fi
        return 0
    done

    return 1
}

deploy_preflight_time_sync() {
    local runner="${1:-}"
    if ! command -v timedatectl >/dev/null 2>&1; then
        return 0
    fi

    deploy_info "Ensuring system clock is synchronized before apt operations"
    if [[ -n "$runner" ]]; then
        "$runner" timedatectl set-ntp true >/dev/null 2>&1 || true
        "$runner" systemctl restart systemd-timesyncd >/dev/null 2>&1 || true
    else
        timedatectl set-ntp true >/dev/null 2>&1 || true
        systemctl restart systemd-timesyncd >/dev/null 2>&1 || true
    fi

    local _attempt
    for _attempt in {1..10}; do
        if deploy_clock_is_synchronized; then
            deploy_info "System clock synchronized"
            return 0
        fi
        sleep 2
    done

    if deploy_http_time_fallback "$runner"; then
        deploy_warn "NTP did not synchronize the clock, but an HTTP Date fallback was applied. Continuing with the corrected system time."
        return 0
    fi

    deploy_warn "System clock is not yet reported as synchronized; apt may still fail until time is corrected."
    return 0
}

deploy_report_apt_failure() {
    local log_file="$1"
    local hints=()

    if grep -q "not valid yet" "$log_file"; then
        hints+=("Clock skew detected. On the Pi, run 'sudo timedatectl set-ntp true' and wait for time sync, or set the clock manually if the Pi has no NTP access.")
    fi

    if grep -q "NO_PUBKEY" "$log_file"; then
        hints+=("A third-party apt repository has a missing or stale signing key. On hardware Pis, sim-only repos such as Gazebo can usually be disabled if they are not needed.")
    fi

    if grep -q "packages.osrfoundation.org/gazebo" "$log_file"; then
        hints+=("Detected the Gazebo apt repository. If this Pi does not run local simulation, disable '/etc/apt/sources.list.d/gazebo-stable.list' and rerun provisioning.")
    fi

    if ((${#hints[@]} == 0)); then
        deploy_error "apt-get update failed. Review the apt output above and repair the Pi's package sources before rerunning this script."
    fi

    printf '[ERROR] apt-get update failed.\n' >&2
    local hint
    for hint in "${hints[@]}"; do
        printf '[ERROR] %s\n' "$hint" >&2
    done
    exit 1
}

deploy_apt_update() {
    local runner="${1:-}"
    local log_file
    log_file="$(mktemp)"

    if [[ -n "$runner" ]]; then
        if "$runner" apt-get update 2>&1 | tee "$log_file"; then
            rm -f "$log_file"
            return 0
        fi
    else
        if apt-get update 2>&1 | tee "$log_file"; then
            rm -f "$log_file"
            return 0
        fi
    fi

    deploy_report_apt_failure "$log_file"
}

deploy_run_with_runner() {
    local runner="${1:-}"
    shift
    if [[ -n "$runner" ]]; then
        "$runner" "$@"
    else
        "$@"
    fi
}

deploy_current_user() {
    id -un 2>/dev/null || printf '%s\n' "${USER:-}"
}

deploy_run_as_user() {
    local target_user="${1:-}"
    shift
    local current_user
    current_user="$(deploy_current_user)"

    if [[ -z "$target_user" || "$target_user" == "$current_user" ]]; then
        "$@"
        return $?
    fi

    if ! command -v sudo >/dev/null 2>&1; then
        return 1
    fi

    sudo -H -u "$target_user" "$@"
}

deploy_python_has_apriltag_for_user() {
    local target_user="${1:-}"
    if [[ -n "$target_user" ]]; then
        deploy_run_as_user "$target_user" python3 -c "import apriltag" >/dev/null 2>&1
    else
        deploy_python_has_apriltag
    fi
}

deploy_python_has_pydantic_v2_for_user() {
    local target_user="${1:-}"
    if [[ -n "$target_user" ]]; then
        deploy_run_as_user "$target_user" python3 - <<'PY' >/dev/null 2>&1
try:
    import pydantic

    version = getattr(pydantic, "__version__", "0")
    major = int(version.split(".", 1)[0])
except Exception:
    raise SystemExit(1)

raise SystemExit(0 if major >= 2 else 1)
PY
    else
        deploy_python_has_pydantic_v2
    fi
}

deploy_ensure_uav_python_runtime() {
    local apt_runner="${1:-}"
    local python_user="${2:-$(deploy_current_user)}"
    local needs_runtime=0

    if deploy_python_has_apriltag_for_user "$python_user"; then
        deploy_info "apriltag Python package already installed for ${python_user}"
    else
        deploy_warn "apriltag Python package not found for ${python_user}; installing it into the user site"
        needs_runtime=1
    fi

    if deploy_python_has_pydantic_v2_for_user "$python_user"; then
        deploy_info "pydantic>=2 Python package already installed for ${python_user}"
    else
        deploy_warn "pydantic>=2 Python package not found for ${python_user}; installing it into the user site"
        needs_runtime=1
    fi

    if [[ "$needs_runtime" == "0" ]]; then
        return 0
    fi

    if ! deploy_run_as_user "$python_user" python3 -m pip --version >/dev/null 2>&1; then
        deploy_info "Installing python3-pip and build prerequisites"
        deploy_preflight_time_sync "$apt_runner"
        deploy_apt_update "$apt_runner"
        deploy_run_with_runner "$apt_runner" apt-get install -y python3-pip build-essential cmake
    fi

    if ! deploy_run_as_user "$python_user" python3 -m pip install --user --upgrade apriltag "pydantic>=2,<3"; then
        deploy_info "Retrying Python runtime package install after ensuring build prerequisites"
        deploy_preflight_time_sync "$apt_runner"
        deploy_apt_update "$apt_runner"
        deploy_run_with_runner "$apt_runner" apt-get install -y build-essential cmake
        deploy_run_as_user "$python_user" python3 -m pip install --user --upgrade apriltag "pydantic>=2,<3"
    fi

    deploy_python_has_apriltag_for_user "$python_user" || deploy_error "apriltag install failed for ${python_user}"
    deploy_python_has_pydantic_v2_for_user "$python_user" || deploy_error "pydantic>=2 install failed for ${python_user}"
    deploy_info "UAV Python runtime packages are ready for ${python_user}"
}

deploy_ensure_source_build_prereqs() {
    local apt_runner="${1:-}"
    local python_user="${2:-$(deploy_current_user)}"
    local missing_tools=()
    local tool

    for tool in colcon cmake make gcc g++; do
        if ! command -v "$tool" >/dev/null 2>&1; then
            missing_tools+=("$tool")
        fi
    done

    if ((${#missing_tools[@]} > 0)); then
        deploy_info "Installing source-build prerequisites: ${missing_tools[*]}"
        deploy_preflight_time_sync "$apt_runner"
        deploy_apt_update "$apt_runner"
        deploy_run_with_runner "$apt_runner" apt-get install -y \
            python3-colcon-common-extensions \
            build-essential \
            cmake \
            python3-pip
    fi

    if ! deploy_python_has_pydantic_v2_for_user "$python_user"; then
        if ! deploy_run_as_user "$python_user" python3 -m pip --version >/dev/null 2>&1; then
            deploy_info "Installing python3-pip for ${python_user}"
            deploy_preflight_time_sync "$apt_runner"
            deploy_apt_update "$apt_runner"
            deploy_run_with_runner "$apt_runner" apt-get install -y python3-pip
        fi
        deploy_run_as_user "$python_user" python3 -m pip install --user --upgrade "pydantic>=2,<3"
    fi

    deploy_require_cmds colcon cmake make gcc g++
    deploy_python_has_pydantic_v2_for_user "$python_user" || deploy_error "pydantic>=2 install failed for ${python_user}"
    deploy_info "Source-build prerequisites are ready for ${python_user}"
}

deploy_detect_repo() {
    if [[ -n "${GITHUB_REPO:-}" ]]; then
        printf '%s\n' "$GITHUB_REPO"
        return 0
    fi

    local remote_url
    remote_url="$(git remote get-url origin 2>/dev/null || true)"
    if [[ "$remote_url" =~ github\.com[:/]([^/]+/[^/.]+) ]]; then
        printf '%s\n' "${BASH_REMATCH[1]}"
        return 0
    fi

    deploy_error "Could not detect GITHUB_REPO. Set GITHUB_REPO=org/repo."
}

deploy_github_api_base() {
    local repo="$1"
    printf 'https://api.github.com/repos/%s' "$repo"
}

deploy_fetch_release_list() {
    local repo="$1"
    curl -fsSL "$(deploy_github_api_base "$repo")/releases?per_page=100"
}

deploy_fetch_release_by_tag() {
    local repo="$1"
    local tag="$2"
    curl -fsSL "$(deploy_github_api_base "$repo")/releases/tags/$tag"
}

deploy_release_name_for_sha() {
    local sha="${1:-}"
    if [[ -z "$sha" ]]; then
        deploy_error "A release SHA is required."
    fi
    if [[ "$sha" == build-* ]]; then
        printf '%s\n' "$sha"
    else
        printf 'build-%s\n' "$sha"
    fi
}

deploy_release_name_from_json() {
    jq -r '.tag_name // empty'
}

deploy_release_asset_name_from_json() {
    jq -r '.assets[0].name // empty'
}

deploy_release_download_url_from_json() {
    jq -r '.assets[0].browser_download_url // empty'
}

deploy_release_list_from_json() {
    jq -r '
        .[]
        | select(.tag_name | startswith("build-"))
        | [.tag_name, (.published_at // ""), (.name // .tag_name)]
        | @tsv
    '
}

deploy_release_summary_from_json() {
    jq -r '
        [.tag_name, (.published_at // ""), (.name // .tag_name)]
        | @tsv
    '
}

deploy_prepare_root() {
    mkdir -p "$RELEASES_DIR" "$CONFIG_DIR" "$BIN_DIR" "$SYSTEMD_DIR"
}

deploy_current_target() {
    if [[ -L "$CURRENT_LINK" ]]; then
        readlink -f "$CURRENT_LINK" 2>/dev/null || true
        return 0
    fi

    if [[ -e "$CURRENT_LINK" ]]; then
        printf '%s\n' "$CURRENT_LINK"
    fi
}

deploy_previous_target() {
    if [[ -L "$PREVIOUS_LINK" ]]; then
        readlink -f "$PREVIOUS_LINK" 2>/dev/null || true
        return 0
    fi

    if [[ -e "$PREVIOUS_LINK" ]]; then
        printf '%s\n' "$PREVIOUS_LINK"
    fi
}

deploy_update_release_links() {
    local release_dir="$1"
    local current_target=""

    if [[ -L "$CURRENT_LINK" ]]; then
        current_target="$(readlink -f "$CURRENT_LINK" 2>/dev/null || true)"
    elif [[ -e "$CURRENT_LINK" ]]; then
        rm -rf "$PREVIOUS_LINK"
        mv "$CURRENT_LINK" "$PREVIOUS_LINK"
    fi

    if [[ -n "$current_target" && "$current_target" != "$release_dir" ]]; then
        ln -sfn "$current_target" "$PREVIOUS_LINK"
    fi

    # Replace the symlink in one operation so readers always see a workspace.
    python3 - "$release_dir" "$CURRENT_LINK" <<'PY'
import os
import sys
import tempfile
from pathlib import Path

release, current = map(Path, sys.argv[1:])
with tempfile.TemporaryDirectory(dir=current.parent) as staging:
    link = Path(staging) / "current"
    link.symlink_to(release)
    os.replace(link, current)
PY
}

deploy_release_dir_for_name() {
    local release_name="$1"
    printf '%s/%s' "$RELEASES_DIR" "$release_name"
}

deploy_install_archive() (
    local archive="$1" release_name="$2" runtime_helper="${3:-}" stage_dir release_dir
    if [[ ! -f "$archive" || ! -r "$archive" ]]; then
        deploy_error "Archive is not a readable file: $archive"
    fi
    if [[ ! "$release_name" =~ ^[a-zA-Z0-9][a-zA-Z0-9._-]*$ ]]; then
        deploy_error "Invalid release name: $release_name"
    fi

    deploy_require_cmds python3 gzip flock
    deploy_init_paths
    mkdir -p -- "$DEPLOY_ROOT"
    DEPLOY_ROOT="$(cd "$DEPLOY_ROOT" && pwd -P)"
    deploy_init_paths
    deploy_prepare_root
    # Link changes and reinstalling the same bundle are serialized per deploy root.
    exec 9>"$DEPLOY_ROOT/.install.lock"
    flock 9
    stage_dir="$(mktemp -d "${RELEASES_DIR}/.staging.XXXXXX")"
    trap 'rm -rf -- "$stage_dir"' EXIT

    deploy_info "Validating and extracting $archive"
    gzip -t < "$archive"
    python3 - "$archive" "$stage_dir" <<'PY'
import sys
import tarfile
from pathlib import Path

archive, destination = sys.argv[1:]
try:
    with tarfile.open(archive, "r:gz") as bundle:
        bundle.extractall(destination, filter="data")
except (OSError, tarfile.TarError) as error:
    sys.exit(f"Invalid deployment archive: {error}")

setup = Path(destination) / "install" / "setup.bash"
if not setup.is_file():
    sys.exit("Deployment archive is missing install/setup.bash")
PY

    if [[ -n "$runtime_helper" && -f "$runtime_helper" ]]; then
        deploy_install_runtime_helper "$runtime_helper"
    fi

    release_dir="$(deploy_release_dir_for_name "$release_name")"
    if [[ -e "$release_dir" || -L "$release_dir" ]]; then
        # A retry must leave the earlier release available for rollback.
        release_dir="$release_dir.${stage_dir##*.}"
    fi
    mv -- "$stage_dir" "$release_dir"
    deploy_update_release_links "$release_dir"
    deploy_info "Selected release $release_dir"
)

deploy_install_runtime_helper() {
    local source_file="${1:-}"
    if [[ -z "$source_file" ]]; then
        deploy_error "runtime helper source file is required"
    fi
    if [[ ! -f "$source_file" ]]; then
        deploy_error "runtime helper source file not found: $source_file"
    fi

    install -d "$BIN_DIR"
    install -m 0755 "$source_file" "$BIN_DIR/runtime_fleet"
}

deploy_status_lines() {
    local current_target previous_target
    current_target="$(deploy_current_target)"
    previous_target="$(deploy_previous_target)"

    printf 'Deploy root: %s\n' "$DEPLOY_ROOT"
    printf 'Current release: %s\n' "${current_target:-<none>}"
    printf 'Previous release: %s\n' "${previous_target:-<none>}"
    printf 'Runtime config: %s\n' "$CONFIG_DIR/runtime_fleet.yaml"
    printf 'Runtime helper: %s\n' "$BIN_DIR/runtime_fleet"
    printf 'Systemd unit: %s\n' "/etc/systemd/system/pennair-autonomy.service"
}
