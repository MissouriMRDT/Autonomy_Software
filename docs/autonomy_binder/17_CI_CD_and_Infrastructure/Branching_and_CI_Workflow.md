# Branching Strategy, Rulesets, and CI/CD Workflow

`MissouriMRDT/Autonomy_Software` uses a two-tier integration model to keep rover-tested code separated from active feature work:

- `production` (default branch): Stable code that has been tested on the rover. Releases are tagged from this branch.
- `development` (staging branch): Integration branch where feature and topic pull requests land first for CI verification and field testing.
- `docs/autonomy-binder`: Isolated documentation branch holding the Autonomy Binder Markdown sources, Jekyll configuration, and Pandoc build outputs.

## How code moves between branches

Code progresses from feature branches to staging and finally to production:

1. Contributors branch off `development` (for example, `topic/<feature>` or `fix/<issue>`) and open pull requests targeting `development`.
2. After changes are integrated and tested on `development`, a maintainer opens a pull request from `development` into `production`.
3. Emergency fixes can branch from `production` using a `hotfix/<name>` branch and open a pull request directly into `production`. Once merged, `production` is synced back into `development` via pull request so both branches stay aligned.
4. When promoting `development` to `production` (or syncing `production` back to `development`), merge with **Create a merge commit** or **Rebase and merge** rather than squashing. Squashing rewrites commit hashes and causes repeated merge conflicts on future syncs.

## Branch protection and GitHub rulesets

Both `production` and `development` are protected by GitHub Rulesets under **Settings > Rules > Rulesets**.

### Rules for `production`

- **Require a pull request before merging**: Direct pushes are blocked.
- **Require status checks to pass**: Includes the normal CI checks plus `check-source-branch` from `.github/workflows/restrict-prod-prs.yml`.
- **Block force pushes and branch deletions**: Protects release history on the default branch.

### Rules for `development`

- **Require a pull request before merging**: Direct pushes are blocked, even when fast-forwarding locally.
- **Require status checks and code scanning**: Pull requests must pass all required CI checks and CodeQL analysis before merging.
- **Block force pushes and branch deletions**: Preserves shared staging history.

### Enforcing the PR source branch on `production`

The workflow in `.github/workflows/restrict-prod-prs.yml` runs on pull requests targeting `production` and fails `check-source-branch` unless the source branch is `development` or starts with `hotfix/`:

```yaml
name: Restrict PRs to production
on:
  pull_request:
    branches:
      - production

jobs:
  check-source-branch:
    runs-on: ubuntu-latest
    steps:
      - name: Verify source branch is development
        if: github.head_ref != 'development' && !startsWith(github.head_ref, 'hotfix/')
        run: |
          echo "Error: Pull requests to 'production' must come from 'development' or a 'hotfix/' branch."
          exit 1
```

Making `check-source-branch` a required status check in the `production` ruleset prevents anyone from merging a pull request that fails this check. If you want GitHub to always evaluate the version of the workflow stored on `production` regardless of what a pull request modifies, use `pull_request_target` instead of `pull_request` (this job does not check out pull request code, so it introduces no untrusted-code execution risk).

## GitHub Actions workflow triggers

Each workflow in `.github/workflows/` targets the branch role it serves:

| Workflow file | Trigger branches | Role in pipeline |
| :--- | :--- | :--- |
| `tests.yml` | `development`, `production` | Runs unit and integration test suites on PRs and pushes. |
| `coverage.yml` | `development`, `production` | Generates code coverage reports on PRs and pushes. |
| `clang_check.yml` | `development`, `production` | Checks C++ formatting with `clang-format` on PRs and pushes. |
| `codeql.yml` | `development`, `production` | Runs CodeQL static analysis on PRs and pushes. |
| `deploy_docker.yml` | `development`, `production` | Builds and pushes Jammy and JetPack container images and `.deb` packages when Dockerfiles or `tools/package-builders/` change (also supports `workflow_dispatch` on both branches). |
| `restrict-prod-prs.yml` | `production` | Blocks PRs to `production` that do not originate from `development` or `hotfix/*`. |
| `trigger-docs-hub.yml` | `production` | Triggers the `RoveSoDocs` hub rebuild when `production` updates. |
| `help_requester.yml` | Ignores `development`, `production` | Notifies leads on Discord for `LEAD` comments on topic branches without firing on staging or production merges. |
| `deploy_autonomy.yml` | `v*` tags | Publishes GitHub releases from `production` tags and opens a `topic/update-versions` PR targeting `development`. |

## Syncing `development` after a direct `production` change

Because `development` blocks direct pushes, you cannot run `git push origin development` after a hotfix or workflow update on `production`. Sync `development` through a pull request instead:

1. Push the updated `production` branch to `origin`:

   ```bash
   git push origin production
   ```

2. Open a pull request on GitHub with `development` as the base branch and `production` as the compare branch.
3. Wait for the required CI checks and CodeQL to pass, then merge using **Create a merge commit** or **Rebase and merge**.
4. Update your local `development` branch:

   ```bash
   git checkout development
   git pull origin development
   ```
