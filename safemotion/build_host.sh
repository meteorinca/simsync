#!/usr/bin/env bash
set -euo pipefail

TARGET="all"
SKIP_TESTS=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --all)        TARGET="all"; shift ;;
    --linux)      TARGET="linux"; shift ;;
    --windows)    TARGET="windows"; shift ;;
    --skip-tests) SKIP_TESTS=1; shift ;;
    -h|--help)
      echo "Usage: ./build_host.sh [--all|--linux|--windows] [--skip-tests]"
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}/host"

echo "Running go vet..."
go vet ./...

if [[ "${SKIP_TESTS}" -eq 0 ]]; then
  echo "Running Go unit & simulated auto-calibration tests..."
  go test -v ./...
fi

build_target() {
  local os="$1" arch="$2" out="$3" label="$4"
  echo "Building ${label} (${os}/${arch}) -> ${SCRIPT_DIR}/${out}..."
  CGO_ENABLED=0 GOOS="${os}" GOARCH="${arch}" go build -trimpath -buildvcs=false -o "${SCRIPT_DIR}/${out}" ./cmd/safemotion
  if [[ "${os}" != "windows" ]]; then
    chmod +x "${SCRIPT_DIR}/${out}"
  fi
  echo "Built ${SCRIPT_DIR}/${out}"
}

if [[ "${TARGET}" == "all" || "${TARGET}" == "windows" ]]; then
  build_target "windows" "amd64" "safemotion.exe" "Windows Executable"
fi

if [[ "${TARGET}" == "all" || "${TARGET}" == "linux" ]]; then
  build_target "linux" "amd64" "safemotion" "Linux Executable"
fi
