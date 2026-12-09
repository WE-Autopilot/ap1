#!/usr/bin/env bash
set -euo pipefail

# Fetch and verify the pinned PlanT 2.0 ONNX weights from Hugging Face Hub.
# Keeps binary weights out of git while guaranteeing exact version reproducibility.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

REPO_ID="${AP1_PLANT2_HF_REPO:-WEAP26/ap1-plant2-onnx}"
REVISION="${AP1_PLANT2_HF_REV:-v1.0.0}"
EXPECTED_SHA256="${AP1_PLANT2_SHA256:-ed4b7c3112004d9f11111ee2b45cd35817144646427bea22c7835d51b0826376}"
OUT_DIR="${1:-$REPO_ROOT/src/planning/models}"
MODEL_FILE="$OUT_DIR/plant2.onnx"

verify_sha() {
    local actual
    actual="$(sha256sum "$1" | awk '{print $1}')"
    [[ "$actual" == "$EXPECTED_SHA256" ]]
}

if [[ -f "$MODEL_FILE" ]] && verify_sha "$MODEL_FILE"; then
    echo "OK: $MODEL_FILE already present and matches pinned SHA-256 ($REVISION)."
    exit 0
fi

if ! command -v hf >/dev/null 2>&1; then
    echo "ERROR: 'hf' CLI not found. Install via: curl -LsSf https://hf.co/cli/install.sh | bash -s" >&2
    exit 1
fi

mkdir -p "$OUT_DIR"
echo "Downloading $REPO_ID@$REVISION -> $OUT_DIR ..."
hf download "$REPO_ID" --revision "$REVISION" --local-dir "$OUT_DIR"

if [[ ! -f "$MODEL_FILE" ]]; then
    echo "ERROR: Expected $MODEL_FILE after download, but file is missing." >&2
    exit 1
fi

if ! verify_sha "$MODEL_FILE"; then
    echo "ERROR: SHA-256 mismatch for $MODEL_FILE (expected $EXPECTED_SHA256)." >&2
    exit 1
fi

echo "OK: Verified $MODEL_FILE ($REPO_ID@$REVISION, sha256=${EXPECTED_SHA256:0:12}...)."
