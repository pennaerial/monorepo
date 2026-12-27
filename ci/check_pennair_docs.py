import argparse
import json
import os
import re
import subprocess
import sys
from pathlib import Path, PurePosixPath
from urllib.parse import quote

INVENTORY = "records/payload-modifications.md"
BEHAVIOR = "records/payload-behavior-map.md"
RECORDS = {INVENTORY, BEHAVIOR}
PAYLOAD_PATHS = (
    "payload_controller/",
    "ros_ws/src/sae/payload/",
    "ros_ws/src/sae/drone_costmap/",
    "gz-models/models/payload",
    "gz-models/models/advanced_aircraft/",
    "gz-models/models/AprilTag36h11/",
    "gz-models/worlds/payload_",
)
TEST_NAME = re.compile(r"(?:test_.+|.+(?:Test|Tests|_test|_tests))\.(?:c|cc|cpp|h|hpp|py)$")
EXEMPTION = re.compile(r"^Docs-exempt:[ \t]+\S.*$", re.MULTILINE)


def required_records(path):
    file = PurePosixPath(path)
    if file.suffix.lower() in {".md", ".rst"}:
        return set()
    if path.startswith("ci/test_payload_"):
        return {BEHAVIOR}
    if not path.startswith(PAYLOAD_PATHS):
        return set()
    if {"test", "tests"} & set(file.parts[1:-1]) or TEST_NAME.fullmatch(file.name):
        return {BEHAVIOR}
    return RECORDS


def git(*args):
    return subprocess.check_output(["git", *args])


def changed_paths(base, head):
    revisions = [base, head] if head else [base]
    paths = git("diff", "--no-renames", "--name-only", "-z", *revisions, "--")
    if not head:
        paths += git("ls-files", "--others", "--exclude-standard", "-z")
    return {os.fsdecode(name) for name in paths.split(b"\0") if name}


def record_text(path, revision):
    if revision:
        entry = git("ls-tree", revision, "--", path)
        if not entry.startswith((b"100644 ", b"100755 ")):
            return []
        return git("show", f"{revision}:{path}").split()
    file = Path(path)
    if file.is_symlink() or not file.is_file():
        return []
    return file.read_bytes().split()


def github(endpoint, *options):
    return json.loads(subprocess.check_output(["gh", "api", endpoint, *options]))


def reviewer_exemption(pr, reviews, permission):
    latest = {}
    for review in reviews:
        user = review.get("user") or {}
        if user.get("type") != "User" or user["id"] == pr["user"]["id"]:
            continue
        if review["state"] in {"APPROVED", "CHANGES_REQUESTED", "DISMISSED"}:
            latest[user["id"]] = review
    for review in latest.values():
        if review["state"] != "APPROVED" or review["commit_id"] != pr["head"]["sha"]:
            continue
        if EXEMPTION.search(review.get("body") or ""):
            login = review["user"]["login"]
            if permission(login) in {"write", "admin"}:
                return login
    return None


def approved_by(pr):
    repo = f"repos/{os.environ['GITHUB_REPOSITORY']}"
    pages = github(f"{repo}/pulls/{pr['number']}/reviews?per_page=100", "--paginate", "--slurp")

    def permission(login):
        return github(f"{repo}/collaborators/{quote(login, safe='')}/permission")["permission"]

    return reviewer_exemption(pr, (item for page in pages for item in page), permission)


def check(base, head=None, pr=None):
    paths = changed_paths(base, head)
    triggers = {}
    for path in sorted(paths):
        for record in required_records(path):
            triggers.setdefault(record, path)

    missing = []
    invalid = False
    for record in sorted(RECORDS):
        if record not in triggers and record not in paths:
            continue
        current = record_text(record, head)
        if not current:
            print(f"Restore {record} as a nonempty Markdown file.")
            invalid = True
            continue
        if record in triggers and current == record_text(record, base):
            missing.append(record)

    if invalid:
        return 1
    if not missing:
        print(
            "Documentation changes detected."
            if triggers
            else "No payload or test changes detected."
        )
        return 0
    if pr and os.environ.get("GH_TOKEN"):
        reviewer = approved_by(pr)
        if reviewer:
            print(f"Documentation exception approved by {reviewer} for {head}.")
            return 0
    for record in missing:
        print(f"Update {record} for changes including {ascii(triggers[record])}.")
    print("Describe the changed behavior, rationale and verification in the applicable records.")
    print("If a record is unaffected, a reviewer with write access can explain why in an")
    print(
        "approval of this revision on a separate line starting with Docs-exempt: followed by the reason."
    )
    return 1


def main():
    parser = argparse.ArgumentParser(
        description="Check Penn AiR payload documentation changes from the repository root."
    )
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--base",
        default="HEAD",
        help="Compare the working tree with the merge base of this ref and HEAD",
    )
    group.add_argument(
        "--pr", action="store_true", help="Use the GitHub PR event and check reviewer exceptions"
    )
    args = parser.parse_args()
    if git("rev-parse", "--show-prefix").strip():
        parser.error("Run the check from the payload repository root.")
    if args.pr:
        pr = json.loads(Path(os.environ["GITHUB_EVENT_PATH"]).read_text(encoding="utf-8"))[
            "pull_request"
        ]
        head = pr["head"]["sha"]
        base = git("merge-base", pr["base"]["sha"], head).decode().strip()
        return check(base, head, pr)
    base = git("merge-base", "--", args.base, "HEAD").decode().strip()
    return check(base)


if __name__ == "__main__":
    sys.exit(main())
