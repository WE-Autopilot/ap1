// Build graph for AP1 images: a base image per hardware variant, then modules on top.
// Docker bake and HCL file reference: https://docs.docker.com/build/bake/reference/ 
//
// Run from the repo root:
//   docker buildx bake -f docker/docker-bake.hcl --load perception-cpu
//   docker buildx bake -f docker/docker-bake.hcl --print perception-gpu   # show resolved config
//
// Dockerfiles are connected through named contexts:
//   docker/<module>.Dockerfile  module sources and extra deps
//                               (<module>-source-<variant>, <module>-deps-<variant>)
//   docker/base.Dockerfile      base-<variant> (stage `base`), and the shared pipeline
//                               that turns a module into <module>-<variant> (stage `deploy`)
//                               and <module>-dev-<variant> (stage `develop`)
//   docker/all.Dockerfile       merges every module's sources for the all-modules
//                               images (all-deploy, all-dev-<variant>)

variable "AP1_REGISTRY" {
  default = "ghcr.io/we-autopilot/ap1"
}

variable "ROS_DISTRO" {
  default = "jazzy"
}

variable "GIT_SHA" {
  default = ""
}

// GitHub Actions sets CI=true, turns on the GitHub Actions layer cache
variable "CI" {
  default = false
}

// Hardware variants. TODO: add arm64 image for Jetson Orin deployment
variable "VARIANTS" {
  default = [
    { name = "cpu", image = "ubuntu:24.04", gpu = "0" },
    { name = "gpu", image = "nvidia/cuda:13.0.3-cudnn-runtime-ubuntu24.04", gpu = "1" },
  ]
}

// Each image target exports its own cache scope. mode=max includes every stage the
// image was built from, so the base and module stages are stored once per
// image instead of once per target (the repo's cache is capped at 10 GB).
// Every target imports the scopes of the images built on it.
function "cache_from" {
  params = [scopes]
  result = CI ? [for scope in scopes : "type=gha,scope=${scope}"] : []
}

function "cache_to" {
  params = [scope]
  result = CI ? ["type=gha,scope=${scope},mode=max"] : []
}

group "default" {
  targets = ["perception-cpu"]
}

// Every per-module deploy image in one command, to check each module builds on its own
group "modules" {
  targets = ["perception-cpu", "control", "planning", "localization", "mapping"]
}

############################ base ############################

# Each target defines a docker build invocation
target "base" {
  name       = "base-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "base"
  args = {
    GENERIC_IMAGE = v.image
    AP1_GPU       = v.gpu
    ROS_DISTRO    = ROS_DISTRO
  }
  tags       = ["${AP1_REGISTRY}/base:${ROS_DISTRO}-${v.name}"]
  cache-from = cache_from(v.name == "cpu" ? ["perception-cpu", "control", "planning"] : ["perception-gpu", "all-gpu"])
}

######################### perception #########################

target "perception-source" {
  name       = "perception-source-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/perception.Dockerfile"
  target     = "source"
  contexts   = { base = "target:base-${v.name}" }
  cache-from = cache_from(["perception-${v.name}", "all-${v.name}"])
}

target "perception-deps" {
  name       = "perception-deps-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/perception.Dockerfile"
  target     = "dependencies"
  contexts   = { base = "target:base-${v.name}" }
  cache-from = cache_from(["perception-${v.name}", "all-${v.name}"])
}

// Deploy image: what runs on the car / in integration tests
target "perception" {
  name       = "perception-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "deploy"
  contexts = {
    "module-source" = "target:perception-source-${v.name}"
    "module-deps"   = "target:perception-deps-${v.name}"
  }
  tags = compact([
    "${AP1_REGISTRY}/perception:${v.name}",
    notequal(GIT_SHA, "") ? "${AP1_REGISTRY}/perception:${v.name}-${GIT_SHA}" : "",
  ])
  cache-from = cache_from(["perception-${v.name}"])
  cache-to   = cache_to("perception-${v.name}")
}

// Dev image: dependencies + dev tools; source is mounted and built at runtime
target "perception-dev" {
  name       = "perception-dev-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "develop"
  contexts = {
    "module-source" = "target:perception-source-${v.name}"
    "module-deps"   = "target:perception-deps-${v.name}"
  }
  tags = ["${AP1_REGISTRY}/perception:${v.name}-dev"]
}

######################### control #########################
// CPU only.

target "control-source" {
  context    = "."
  dockerfile = "docker/control.Dockerfile"
  target     = "source"
  contexts   = { base = "target:base-cpu" }
  cache-from = cache_from(["control", "all-gpu"])
}

target "control-deps" {
  context    = "."
  dockerfile = "docker/control.Dockerfile"
  target     = "dependencies"
  contexts   = { base = "target:base-cpu" }
  cache-from = cache_from(["control"])
}

// Deploy image: what runs on the car / in integration tests
target "control" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "deploy"
  contexts = {
    "module-source" = "target:control-source"
    "module-deps"   = "target:control-deps"
  }
  tags = compact([
    "${AP1_REGISTRY}/control:cpu",
    notequal(GIT_SHA, "") ? "${AP1_REGISTRY}/control:cpu-${GIT_SHA}" : "",
  ])
  cache-from = cache_from(["control"])
  cache-to   = cache_to("control")
}

// Dev image: dependencies + dev tools; source is mounted and built at runtime
target "control-dev" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "develop"
  contexts = {
    "module-source" = "target:control-source"
    "module-deps"   = "target:control-deps"
  }
  tags = ["${AP1_REGISTRY}/control:cpu-dev"]
}

######################### planning #########################
// CPU only.

target "planning-source" {
  context    = "."
  dockerfile = "docker/planning.Dockerfile"
  target     = "source"
  contexts   = { base = "target:base-cpu" }
  cache-from = cache_from(["planning", "all-gpu"])
}

target "planning-deps" {
  context    = "."
  dockerfile = "docker/planning.Dockerfile"
  target     = "dependencies"
  contexts   = { base = "target:base-cpu" }
  cache-from = cache_from(["planning"])
}

// Deploy image: what runs on the car / in integration tests
target "planning" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "deploy"
  contexts = {
    "module-source" = "target:planning-source"
    "module-deps"   = "target:planning-deps"
  }
  tags = compact([
    "${AP1_REGISTRY}/planning:cpu",
    notequal(GIT_SHA, "") ? "${AP1_REGISTRY}/planning:cpu-${GIT_SHA}" : "",
  ])
  cache-from = cache_from(["planning"])
  cache-to   = cache_to("planning")
}

// Dev image: dependencies + dev tools; source is mounted and built at runtime
target "planning-dev" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "develop"
  contexts = {
    "module-source" = "target:planning-source"
    "module-deps"   = "target:planning-deps"
  }
  tags = ["${AP1_REGISTRY}/planning:cpu-dev"]
}

######################### localization #########################
// CPU only.

target "localization-source" {
  context    = "."
  dockerfile = "docker/localization.Dockerfile"
  target     = "source"
  contexts   = { base = "target:base-cpu" }
  cache-from = cache_from(["localization", "all-gpu"])
}

target "localization-deps" {
  context    = "."
  dockerfile = "docker/localization.Dockerfile"
  target     = "dependencies"
  contexts   = { base = "target:base-cpu" }
  cache-from = cache_from(["localization"])
}

// Deploy image: what runs on the car / in integration tests
target "localization" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "deploy"
  contexts = {
    "module-source" = "target:localization-source"
    "module-deps"   = "target:localization-deps"
  }
  tags = compact([
    "${AP1_REGISTRY}/localization:cpu",
    notequal(GIT_SHA, "") ? "${AP1_REGISTRY}/localization:cpu-${GIT_SHA}" : "",
  ])
  cache-from = cache_from(["localization"])
  cache-to   = cache_to("localization")
}

// Dev image: dependencies + dev tools; source is mounted and built at runtime
target "localization-dev" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "develop"
  contexts = {
    "module-source" = "target:localization-source"
    "module-deps"   = "target:localization-deps"
  }
  tags = ["${AP1_REGISTRY}/localization:cpu-dev"]
}

########################## mapping ##########################
// CPU only, not in the all-modules images: mapping runs offline, never on the car.
// LIO-SAM is built into mapping-deps (docker/mapping.Dockerfile).

target "mapping-source" {
  context    = "."
  dockerfile = "docker/mapping.Dockerfile"
  target     = "source"
  contexts   = { base = "target:base-cpu" }
  cache-from = cache_from(["mapping"])
}

target "mapping-deps" {
  context    = "."
  dockerfile = "docker/mapping.Dockerfile"
  target     = "dependencies"
  contexts   = { base = "target:base-cpu" }
  cache-from = cache_from(["mapping"])
}

// Deploy image: one-off mapping runs (docker compose run --rm mapping ...) and CI
target "mapping" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "deploy"
  contexts = {
    "module-source" = "target:mapping-source"
    "module-deps"   = "target:mapping-deps"
  }
  tags = compact([
    "${AP1_REGISTRY}/mapping:cpu",
    notequal(GIT_SHA, "") ? "${AP1_REGISTRY}/mapping:cpu-${GIT_SHA}" : "",
  ])
  cache-from = cache_from(["mapping"])
  cache-to   = cache_to("mapping")
}

// Dev image: dependencies (LIO-SAM included) + dev tools; source is mounted and built at runtime
target "mapping-dev" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "develop"
  contexts = {
    "module-source" = "target:mapping-source"
    "module-deps"   = "target:mapping-deps"
  }
  tags = ["${AP1_REGISTRY}/mapping:cpu-dev"]
}

// CARLA dev image, for recording (record_bag, map_carla): mapping-dev plus the
// CARLA client (AP1_CARLA=1). The client only has x86_64 wheels, so it's built
// for linux/amd64 and runs under Rosetta on Apple Silicon. Every stage it's built from is pinned to linux/amd64,
// starting with its own base (base-cpu is a matrix target, so it can't be inherited).
target "base-cpu-amd64" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "base"
  platforms  = ["linux/amd64"]
  args = {
    GENERIC_IMAGE = "ubuntu:24.04"
    AP1_GPU       = "0"
    ROS_DISTRO    = ROS_DISTRO
  }
  tags = ["${AP1_REGISTRY}/base:${ROS_DISTRO}-cpu-amd64"]
}

target "mapping-carla-source" {
  inherits  = ["mapping-source"]
  platforms = ["linux/amd64"]
  contexts  = { base = "target:base-cpu-amd64" }
}

target "mapping-carla-deps" {
  inherits  = ["mapping-deps"]
  platforms = ["linux/amd64"]
  contexts  = { base = "target:base-cpu-amd64" }
  args      = { AP1_CARLA = "1" }
}

target "mapping-carla-dev" {
  inherits  = ["mapping-dev"]
  platforms = ["linux/amd64"]
  contexts = {
    "module-source" = "target:mapping-carla-source"
    "module-deps"   = "target:mapping-carla-deps"
  }
  tags = ["${AP1_REGISTRY}/mapping:carla-dev"]
}

######################### all modules #########################
// Every module in one image. all.Dockerfile merges the module source stages.
// The module dependencies stages are stacked instead: each one is built with
// the previous module's stage as its `base`.
// Adding a module: a COPY line in all.Dockerfile, its source in all-source's
// contexts, and one more step in the all-deps stack (only if its dependencies
// stage installs something: localization's is empty, so it isn't stacked).
// Mapping is in all-dev only (all-dev-source, all-dev-deps): it never runs on the car.
// Both are matrixed so rosdep_scan resolves package.xml conditions with the
// variant's AP1_GPU (onnxruntime vs onnxruntime-gpu).

target "all-source" {
  name       = "all-source-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/all.Dockerfile"
  target     = "source"
  contexts = {
    base                = "target:base-${v.name}"
    "perception-source" = "target:perception-source-${v.name}"
    // CPU-only source targets can be reused across hardware variants.
    "control-source"      = "target:control-source"
    "planning-source"     = "target:planning-source"
    "localization-source" = "target:localization-source"
  }
  cache-from = cache_from(["all-${v.name}"])
}

target "all-control-deps" {
  name       = "all-control-deps-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/control.Dockerfile"
  target     = "dependencies"
  contexts   = { base = "target:perception-deps-${v.name}" }
  cache-from = cache_from(["all-${v.name}"])
}

target "all-deps" {
  name       = "all-deps-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/planning.Dockerfile"
  target     = "dependencies"
  contexts   = { base = "target:all-control-deps-${v.name}" }
  cache-from = cache_from(["all-${v.name}"])
}

// Deploy image: GPU only, like the car. Compose runs one container per module from it
target "all-deploy" {
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "deploy"
  contexts = {
    "module-source" = "target:all-source-gpu"
    "module-deps"   = "target:all-deps-gpu"
  }
  tags = compact([
    "${AP1_REGISTRY}/all:gpu",
    notequal(GIT_SHA, "") ? "${AP1_REGISTRY}/all:gpu-${GIT_SHA}" : "",
  ])
  cache-from = cache_from(["all-gpu"])
  cache-to   = cache_to("all-gpu")
}

// all-dev = all-source + mapping, and all-deps + mapping's dependencies (LIO-SAM)
target "all-dev-source" {
  name       = "all-dev-source-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/all.Dockerfile"
  target     = "dev-source"
  contexts = {
    base                = "target:base-${v.name}"
    "perception-source" = "target:perception-source-${v.name}"
    "control-source"      = "target:control-source"
    "planning-source"     = "target:planning-source"
    "localization-source" = "target:localization-source"
    "mapping-source"      = "target:mapping-source"
  }
  cache-from = cache_from(["all-${v.name}"])
}

target "all-dev-deps" {
  name       = "all-dev-deps-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/mapping.Dockerfile"
  target     = "dependencies"
  contexts   = { base = "target:all-deps-${v.name}" }
  cache-from = cache_from(["all-${v.name}"])
}

// Dev image: every module's dependencies (mapping's included) + dev tools; source is mounted and built at runtime
target "all-dev" {
  name       = "all-dev-${v.name}"
  matrix     = { v = VARIANTS }
  context    = "."
  dockerfile = "docker/base.Dockerfile"
  target     = "develop"
  contexts = {
    "module-source" = "target:all-dev-source-${v.name}"
    "module-deps"   = "target:all-dev-deps-${v.name}"
  }
  tags = ["${AP1_REGISTRY}/all:${v.name}-dev"]
}
