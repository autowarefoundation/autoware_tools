#!/usr/bin/env bash
set -Eeuo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
case $(uname -m) in
x86_64) arch=amd64 ;;
aarch64) arch=arm64 ;;
armv7l) arch=arm ;;
*)
    echo "Unsupported architecture: $(uname -m)" >&2
    exit 1
    ;;
esac
mkdir -p "$script_dir/bin"
curl -fL "https://github.com/foxglove/mcap/releases/download/releases/mcap-cli/v0.3.0/mcap-linux-$arch" -o "$script_dir/bin/mcap"
chmod +x "$script_dir/bin/mcap"
"$script_dir/bin/mcap" --version
