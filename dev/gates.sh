#!/usr/bin/env bash
# Sounding's gate chain. Each gate is a discrete command whose output goes to
# tmp/gate_<tag>_<name>.log; the chain stops at the first gate that fails.
#
#   dev/gates.sh [tag]      tag names the log set (default: local)
set -u

cd "$(dirname "$0")/.." || exit 99

tag="${1:-local}"
mkdir -p tmp

gate() {
  local name="$1"; shift
  local log="tmp/gate_${tag}_${name}.log"
  "$@" >"$log" 2>&1
  local rc=$?
  echo "GATE ${name}: exit ${rc}  (${log})"
  if [ "$rc" -ne 0 ]; then
    echo "FAILED at ${name}; see ${log}"
    exit "$rc"
  fi
}

# Headless crates must not pull rendering in through feature unification (ARCHITECTURE.md).
headless() {
  local crate="$1" tree n
  tree=$(cargo tree -p "$crate") || return 2
  printf '%s\n' "$tree"
  n=$(printf '%s\n' "$tree" | grep -c -E 'bevy_render|bevy_winit|wgpu')
  echo "forbidden matches: ${n}"
  [ "$n" -eq 0 ]
}

echo "$(cargo --version) at $(git rev-parse --short HEAD)"
# A test module of 100 lines or more lives in its own file outside a crate root (WI 2982).
gate inline-tests env PYTHONDONTWRITEBYTECODE=1 python3 dev/extract_test_modules.py --check 100
# The assets taken from the catalogue are the ones their lockfile names (docs/assets.md).
gate assets     env PYTHONDONTWRITEBYTECODE=1 python3 dev/check_assets.py
gate assets-py  env PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev -p test_check_assets.py
gate fmt-check  cargo fmt --all --check
gate build      cargo build
gate build-dev  cargo build -p sounding --features dev
gate clippy     cargo clippy --all-targets -- -D warnings
gate clippy-dev cargo clippy -p sounding --features dev --all-targets -- -D warnings
gate test       cargo test --workspace
# The visual-test lane's own unit tests (WI 2991); the lane itself needs a GPU host (docs/visual-tests.md).
gate lane-py    env PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev/lane
# The multiplayer e2e harness's screenshot copy (WI 3068).
gate mp-e2e-py  env PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev -p test_mp_e2e.py
# The scripted fly-in's pilot and checks (WI 3326); the fly-in itself needs a GPU host (docs/multiplayer.md).
gate mp-flyin-py env PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev -p test_mp_flyin.py
# The dev MCP bridge's screenshot wait (WI 3069).
gate mcp-py     env PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s dev/mcp -p test_screenshot.py
# The bridge's stdio self-test; bounded, since a hung bridge blocks its reads.
gate mcp-bridge timeout -k 5 60 env PYTHONDONTWRITEBYTECODE=1 python3 dev/mcp/test_bridge.py
for crate in sounding_sim sounding_server sounding_netclient; do
  gate "tree-${crate}" headless "$crate"
done
gate goldens    git diff --exit-code --stat -- crates/sim/golden
echo "ALL GATES PASSED"
