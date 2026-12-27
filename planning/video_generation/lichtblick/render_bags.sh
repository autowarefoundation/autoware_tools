#!/usr/bin/env bash
set -Eeuo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output=render.mp4
layout="$script_dir/layouts/default_3d.json"
fps=30
size=1280x720
speed=0.2
sw_gl=0
keep_merged=0
assets_dir=
extension=
bags=()

usage() {
    cat <<'EOF'
Usage: render_bags.sh [options] bag1.mcap [bag2.mcap ...]
  --output FILE.mp4  --layout FILE.json  --fps N  --size WxH
  --speed FACTOR     --sw-gl             --assets-dir DIR
  --extension PATH   (.foxe file or extension source directory)
  --keep-merged      --help
EOF
}

while (($#)); do
    case "$1" in
    --output | --layout | --fps | --size | --speed | --assets-dir | --extension)
        (($# >= 2)) || {
            echo "Missing value for $1" >&2
            exit 2
        }
        case "$1" in
        --output) output=$2 ;; --layout) layout=$2 ;; --fps) fps=$2 ;;
        --size) size=$2 ;; --speed) speed=$2 ;; --assets-dir) assets_dir=$2 ;;
        --extension) extension=$2 ;;
        esac
        shift 2
        ;;
    --sw-gl)
        sw_gl=1
        shift
        ;;
    --keep-merged)
        keep_merged=1
        shift
        ;;
    --help)
        usage
        exit 0
        ;;
    --)
        shift
        bags+=("$@")
        break
        ;;
    -*)
        echo "Unknown option: $1" >&2
        exit 2
        ;;
    *)
        bags+=("$1")
        shift
        ;;
    esac
done

((${#bags[@]})) || {
    usage >&2
    exit 2
}
[[ -f $layout ]] || {
    echo "Layout not found: $layout" >&2
    exit 2
}
[[ $size =~ ^[0-9]+x[0-9]+$ ]] || {
    echo "Invalid size: $size" >&2
    exit 2
}
for command in docker ffmpeg ffprobe curl node; do
    command -v "$command" >/dev/null || {
        echo "Missing: $command" >&2
        exit 1
    }
done
mcap=${MCAP_BIN:-$script_dir/bin/mcap}
[[ -x $mcap ]] || mcap=$(command -v mcap || true)
[[ -x $mcap ]] || {
    echo "Install the MCAP CLI into $script_dir/bin/mcap" >&2
    exit 1
}
[[ -d $script_dir/node_modules/playwright ]] || {
    echo "Run npm install in $script_dir" >&2
    exit 1
}
for bag in "${bags[@]}"; do
    [[ -f $bag ]] || {
        echo "Bag not found: $bag" >&2
        exit 2
    }
done
if ((${#bags[@]} > 1)); then
    if ! "$mcap" info "${bags[0]}" | grep -q '/tf_static'; then
        echo 'WARNING: /tf_static is absent from the first bag; static transforms may be unavailable at playback start.' >&2
    fi
fi

work_dir=$(mktemp -d "${TMPDIR:-/tmp}/lichtblick-render.XXXXXXXX")
container=
cleanup() {
    local code=$?
    trap - EXIT INT TERM
    if [[ -n $container ]]; then docker stop "$container" || true; fi
    if ((keep_merged)); then
        if [[ -f $work_dir/merged.mcap ]]; then
            local saved="${output%.mp4}.merged.mcap"
            mv -- "$work_dir/merged.mcap" "$saved"
            echo "Kept merged MCAP: $saved" >&2
        fi
    fi
    rm -rf -- "$work_dir"
    exit "$code"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$mcap" merge -o "$work_dir/merged.mcap" "${bags[@]}"
extension_args=()
if [[ -n $extension ]]; then
    if [[ -f $extension && $extension == *.foxe ]]; then
        extension_args=(--extension "$(realpath "$extension")")
    elif [[ -d $extension ]]; then
        command -v pnpm >/dev/null || {
            echo "pnpm is required to package an extension source directory" >&2
            exit 1
        }
        [[ -d $extension/node_modules ]] || {
            echo "Run pnpm install in $extension first" >&2
            exit 1
        }
        stage="$work_dir/extension-source"
        mkdir -p "$stage"
        for file in package.json tsconfig.json README.md CHANGELOG.md LICENSE; do
            [[ -f $extension/$file ]] || {
                echo "Extension source is missing $file" >&2
                exit 1
            }
            cp -- "$extension/$file" "$stage/$file"
        done
        cp -R -- "$extension/src" "$stage/src"
        ln -s "$(realpath "$extension/node_modules")" "$stage/node_modules"
        (cd "$stage" && pnpm package)
        shopt -s nullglob
        packages=("$stage"/*.foxe)
        shopt -u nullglob
        ((${#packages[@]} == 1)) || {
            echo "Extension packaging did not create exactly one .foxe" >&2
            exit 1
        }
        extension_args=(--extension "${packages[0]}")
    else
        echo "--extension expects a .foxe file or extension source directory: $extension" >&2
        exit 2
    fi
fi
info=$("$mcap" info "$work_dir/merged.mcap")
start_ns=$(sed -n 's/^start:.*(\([0-9]*\)\.[0-9]*).*/\1/p' <<<"$info")
start_fraction=$(sed -n 's/^start:.*([0-9]*\.\([0-9]*\)).*/\1/p' <<<"$info")
end_ns=$(sed -n 's/^end:.*(\([0-9]*\)\.[0-9]*).*/\1/p' <<<"$info")
end_fraction=$(sed -n 's/^end:.*([0-9]*\.\([0-9]*\)).*/\1/p' <<<"$info")
[[ -n $start_ns && -n $end_ns ]] || {
    echo "Cannot read MCAP time bounds" >&2
    exit 1
}
start_ns="${start_ns}${start_fraction}"
end_ns="${end_ns}${end_fraction}"
cp -- "$layout" "$work_dir/layout.json"
mount_args=(-v "$work_dir:/src/data:ro" -v "$work_dir/layout.json:/lichtblick/default-layout.json" -v "$script_dir/Caddyfile:/etc/caddy/render.Caddyfile:ro")
if [[ -n $assets_dir ]]; then
    [[ -d $assets_dir ]] || {
        echo "Assets directory not found: $assets_dir" >&2
        exit 2
    }
    mount_args+=(-v "$(realpath "$assets_dir"):/src/assets:ro")
fi
container=$(docker run -d --rm -p 127.0.0.1::8080 "${mount_args[@]}" ghcr.io/lichtblick-suite/lichtblick:latest caddy run --config /etc/caddy/render.Caddyfile --adapter caddyfile)
host_port=$(docker port "$container" 8080/tcp | sed -n 's/.*:\([0-9]*\)$/\1/p' | head -1)
[[ -n $host_port ]] || {
    echo "Cannot determine Lichtblick port" >&2
    exit 1
}
base_url="http://127.0.0.1:$host_port"
for ((attempt = 0; attempt < 50; attempt++)); do
    if curl -fsS -o /dev/null "$base_url/"; then break; fi
    sleep 0.2
done
headers=$(curl -sI -H 'Range: bytes=0-1023' "$base_url/data/merged.mcap")
if ! grep -q ' 206 ' <<<"$headers"; then
    echo "MCAP server did not return 206 for a range request: $headers" >&2
    exit 1
fi
echo "Byte-range check: $(head -1 <<<"$headers" | tr -d '\r')" >&2
mkdir -p -- "$(dirname -- "$output")"
browser_args=()
if ((sw_gl)); then browser_args+=(--sw-gl); fi
if ! { command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; } && ! compgen -G '/dev/dri/renderD*' >/dev/null; then
    browser_args+=(--sw-gl)
fi
if [[ " ${browser_args[*]} " == *' --sw-gl '* ]]; then
    export LIBGL_ALWAYS_SOFTWARE=1
fi
screen_width=${size%x*}
screen_height=$((${size#*x} + 200))
env -u DISPLAY xvfb-run -a -s "-screen 0 ${screen_width}x${screen_height}x24" node "$script_dir/render_3d.mjs" \
    --url "$base_url/?ds=remote-file&ds.url=$(node -p 'encodeURIComponent(process.argv[1])' "$base_url/data/merged.mcap")&layoutUrl=$(node -p 'encodeURIComponent(process.argv[1])' "$base_url/data/layout.json")" \
    --output "$output" --fps "$fps" --size "$size" --speed "$speed" \
    --start-ns "$start_ns" --end-ns "$end_ns" "${browser_args[@]}" "${extension_args[@]}"
