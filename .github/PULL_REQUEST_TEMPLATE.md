### Solved Problem
When ... I found that ...

Fixes #{Github issue ID}

### Solution
- Add ... for ...
- Refactor ...

### Changelog Entry
For release notes:
```
Feature/Bugfix XYZ
New parameter or topic: ...
Documentation: ...
```

### Alternatives
We could also ...

### Test coverage
- Unit/integration test: ...
- Simulation/hardware testing logs: ...

### Penn AiR documentation

Which behavior, evidence or source links changed? Point reviewers to the updated entries.

- For payload firmware, ROS, configuration or Gazebo changes, update `records/payload-modifications.md`
  and `records/payload-behavior-map.md` in this PR. For test-only changes, update the map.
- From the repo root, run `uv run --no-project ci/check_pennair_docs.py --base upstream/advanced/payload`
  using the actual target branch. Omit `--base` to check uncommitted work against HEAD.
- Reviewers verify accuracy. If an entry remains correct, a reviewer with write access can
  explain why each unchanged record still applies in an approval of the latest commit.
  Start a separate line with `Docs-exempt:` followed by the reason. A new commit needs a
  fresh exemption.

### Context
Related links, screenshot before/after, video

