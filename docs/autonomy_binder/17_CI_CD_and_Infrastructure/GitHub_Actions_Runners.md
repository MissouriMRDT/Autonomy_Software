# GitHub Actions Self-Hosted Runners

This guide covers how to deploy, configure, start, and maintain the Dockerized GitHub Actions self-hosted runners for `MissouriMRDT/Autonomy_Software`.

The runner setup lives in `tools/action-runners/` and defines two services in `docker-compose.yml`:

- `jammy-runner` (`Jammy.dockerfile`): x86_64 Ubuntu 22.04 with CUDA, configured with 3 replicas by default.
- `jetpack-runner` (`JetPack.dockerfile`): ARM64 L4T JetPack for NVIDIA Jetson hosts, configured with 1 replica by default.

Both containers run `scripts/start.sh` at startup to request a registration token from the GitHub API, register the runner under a generated `Autonomy-<suffix>` name, and listen for workflow jobs.

## Prerequisites

Before deploying a runner host, confirm the following requirements:

- **Host architecture and runtime**: An x86_64 Linux machine (for `jammy-runner`) or ARM64 Jetson host (for `jetpack-runner`) with Docker Engine, Docker Compose v2, and the NVIDIA Container Toolkit installed. The NVIDIA Container Toolkit is required because `docker-compose.yml` reserves GPU capabilities for each container.
- **GitHub repository permissions**: Your GitHub account must have Admin access to `MissouriMRDT/Autonomy_Software`.
- **GitHub Personal Access Token (PAT)**: A Classic PAT with the full `repo` scope enabled. If organization policies block Classic PATs, create a Fine-grained PAT scoped to `MissouriMRDT/Autonomy_Software` with `Administration` repository permissions set to Read and write (this requires organization admin approval).

## Configure the `.env` file

Keep the GitHub PAT out of version control by storing it in a local `.env` file inside `tools/action-runners/`.

1. Navigate to the runner directory:

   ```bash
   cd ~/Documents/Autonomy_Software/tools/action-runners
   ```

2. Create an untracked `.env` file:

   ```bash
   nano .env
   ```

3. Add your token using the `GH_PAT` variable name with no spaces around `=`, no quotes, and no angle brackets:

   ```env
   GH_PAT=ghp_yourActualTokenHere
   ```

4. Restrict file permissions so only the file owner can read the token:

   ```bash
   chmod 600 .env
   ```

## Verify Docker Compose and Dockerfile settings

Before building and launching the containers, check three settings in `tools/action-runners/`.

1. **Inject the `.env` variable (`docker-compose.yml`)**: Confirm the `environment` block for `jammy-runner` (and `jetpack-runner` if used) references `${GH_PAT}` rather than a placeholder string:

   ```yaml
   environment:
     GH_TOKEN: "${GH_PAT}"
     GH_OWNER: MissouriMRDT
     GH_REPOSITORY: Autonomy_Software
   ```

2. **Enable automatic restarts (`docker-compose.yml`)**: Add `restart: unless-stopped` under the runner service so containers recover automatically after a crash or host reboot.
3. **Keep the runner binary current (`docker-compose.yml`, `Jammy.dockerfile`, `JetPack.dockerfile`)**: GitHub enforces a minimum runner version at registration time and requires runners to stay within roughly 30 to 63 days of the latest release. Set `RUNNER_VERSION` to a current release (for example, `"2.339.0"`) in both:

   - `docker-compose.yml` (`services.jammy-runner.build.args.RUNNER_VERSION` and `services.jetpack-runner.build.args.RUNNER_VERSION`)
   - `Jammy.dockerfile` and `JetPack.dockerfile` (`ARG RUNNER_VERSION="2.339.0"`)

## Build and start the runners

Always start the runners through Docker Compose from `tools/action-runners/`. Do not run `scripts/start.sh` directly on the host machine, because the script expects container-specific paths such as `/home/docker/actions-runner`.

1. Build the image and start only the x86_64 `jammy-runner` service (this skips the ARM64 `jetpack-runner` service on x86_64 hosts):

   ```bash
   cd ~/Documents/Autonomy_Software/tools/action-runners
   docker compose up -d --build jammy-runner
   ```

2. Follow the container logs to watch registration:

   ```bash
   docker compose logs -f jammy-runner
   ```

3. Confirm that all three replicas (`jammy-runner-1`, `jammy-runner-2`, and `jammy-runner-3`) print:

   - `Connected to GitHub`
   - `Runner successfully added`
   - `Listening for Jobs`

   Press `Ctrl + C` to exit the log stream. The containers continue running in the background.

If you are deploying on an ARM64 Jetson host, replace `jammy-runner` with `jetpack-runner` in the commands above.

## Troubleshooting and maintenance

To inspect how `.env` values resolve before starting containers, run `docker compose config` and check the `environment` block.

| Symptom or error | Cause | Fix |
| :--- | :--- | :--- |
| `WARN: The "GH_PAT" variable is not set` | Variable name mismatch in `.env` (such as `GH_TOKEN` instead of `GH_PAT`), or `.env` is in the wrong directory. | Rename the key in `.env` to `GH_PAT=...` inside `tools/action-runners/` and run `docker compose up -d --force-recreate jammy-runner`. |
| `Failed to retrieve registration token` | Token expired, missing `repo` scope (or `Administration: Read and write` for fine-grained PATs), or account lacks Admin access on the repository. | Regenerate the PAT with the required permissions and verify repository Admin access. |
| `ERROR: Your runner version is out of date` | Cached Docker image contains an older runner binary rejected by GitHub's API. | Update `RUNNER_VERSION` in `docker-compose.yml` and `Jammy.dockerfile` (or `JetPack.dockerfile`) to the latest GitHub Actions runner release and rebuild with `--build`. |
