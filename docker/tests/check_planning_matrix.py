import json
import os
from pathlib import Path
import subprocess


REPO_ROOT = Path(__file__).resolve().parents[2]


def docker_json(*args, env=None):
    return json.loads(subprocess.check_output(["docker", *args], cwd=REPO_ROOT, env=env))


bake = docker_json(
    "buildx", "bake", "-f", "docker/docker-bake.hcl", "--print",
    "planning", "planning-gpu", "planning-dev", "all-dev-cpu", "all-deploy",
)
targets = bake["target"]
assert bake["group"]["planning"]["targets"] == ["planning-cpu"]
for variant in ("cpu", "gpu"):
    deploy = targets[f"planning-{variant}"]
    assert deploy["tags"][0].endswith(f"/planning:{variant}")
    for role in ("source", "deps"):
        context = f"planning-{role}-{variant}"
        assert deploy["contexts"][f"module-{role}"] == f"target:{context}"
        assert targets[context]["contexts"]["base"] == f"target:base-{variant}"
    assert targets[f"all-source-{variant}"]["contexts"]["planning-source"] == (
        f"target:planning-source-{variant}"
    )

asset_dirs = {asset: str(REPO_ROOT / "docker" / "tests" / asset) for asset in ("models", "maps")}
compose_env = dict(os.environ, **{
    f"AP1_PLANNING_{asset.upper()}_DIR": path for asset, path in asset_dirs.items()
})
services = docker_json(
    "compose", "-f", "modules/docker-compose.yaml", "-f", "modules/docker-compose.dev.yaml",
    "--profile", "*", "config", "--format", "json", env=compose_env,
)["services"]
cpu = services["planning-cpu"]
gpu = services["planning-gpu"]
assert set(cpu["profiles"]) == {"planning", "planning-cpu"}
assert gpu["profiles"] == ["planning-gpu"]
assert "gpus" not in cpu and gpu["gpus"]
assert gpu["command"] == services["all-planning"]["command"]
assert "planning.launch.py" in cpu["command"]
assert "execution_provider:=cpu" in cpu["command"]
assert "planning.launch.py" in gpu["command"]
assert "execution_provider:=cuda" in gpu["command"]
assert services["all-planning"]["profiles"] == ["all-deploy"]
assert services["planning-dev"]["profiles"] == ["planning-dev"]
for name in ("planning-cpu", "planning-gpu", "all-planning", "planning-dev"):
    mounts = {mount["target"]: mount for mount in services[name]["volumes"]}
    for asset, source in asset_dirs.items():
        mount = mounts[f"/opt/ap1/{asset}"]
        assert mount["type"] == "bind" and mount["read_only"], name
        assert mount["source"] == source, name
