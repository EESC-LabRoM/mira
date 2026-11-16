# RAPTOR development image: pinned RL-Tools MKL/GCC toolchain + locked Python tooling.
FROM rltools/rltools@sha256:9ade4aadd6f4d6dc862358f365be9580f772803061dac7acc1a5de6a0d0a105a

COPY --from=ghcr.io/astral-sh/uv:0.8.13@sha256:4de5495181a281bc744845b9579acf7b221d6791f99bcc211b9ec13f417c2853 /uv /uvx /usr/local/bin/

# jq is required by the upstream checkpoint ranking script (src/foundation_policy/extract_checkpoints.sh).
RUN apt-get update && apt-get install -y --no-install-recommends jq && rm -rf /var/lib/apt/lists/*

ENV UV_PROJECT_ENVIRONMENT=/opt/raptor-venv
WORKDIR /workspace
COPY pyproject.toml uv.lock .python-version ./
# Container entry points live next to this Dockerfile and land flat in /workspace.
COPY docker/policy_check.py ./
RUN uv sync --locked --group training --no-default-groups
