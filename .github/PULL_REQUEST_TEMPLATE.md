<!--

Thank you for your contribution!

Get early feedback through
- Dronecode Discord: https://discord.gg/dronecode
- PX4 Discuss: http://discuss.px4.io/
- opening a draft pr and sharing the link

-->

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
New parameter: XYZ_Z
Documentation: Need to clarify page ... / done, read docs.px4.io/...
```

### Alternatives
We could also ...

### Test coverage
- Unit/integration test: ...
- Simulation/hardware testing logs: https://review.px4.io/

### Penn AiR documentation

Which behavior, evidence or source links changed? Point reviewers to the updated entries.

- For firmware, parameters, airframes or board changes, update `records/px4-modifications.md`
  and `records/aircraft-behavior-map.md` in this PR. For test-only changes, update the map.
- From the repo root, run `uv run Tools/ci/check_pennair_docs.py --base origin/advanced/flight`
  using the actual target branch. Omit `--base` to check uncommitted work against HEAD.
- Reviewers verify accuracy. If an entry remains correct, a reviewer with write access can
  explain why each unchanged record still applies in an approval of the latest commit.
  Start a separate line with `Docs-exempt:` followed by the reason. A new commit needs a
  fresh exemption.

### Context
Related links, screenshot before/after, video
