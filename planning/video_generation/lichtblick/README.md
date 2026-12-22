# Lichtblick MCAP video renderer

Render one or more successive ROS 2 MCAP files into a canvas-only H.264 video. This pipeline does not source a ROS workspace or call `ros2 bag play`; the existing RViz generator remains available separately.

## Setup (Ubuntu 24.04)

Install Docker, FFmpeg, Xvfb, Node.js 22 or newer, Google Chrome, and curl. Make sure your user can run `docker info`. From this directory:

```bash
npm ci
./scripts/install_mcap.sh
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
docker pull ghcr.io/lichtblick-suite/lichtblick:latest
```

The official MCAP CLI is installed into `bin/`. Google Chrome is selected through `CHROME_BIN` if it is not at `/usr/bin/google-chrome`. A local Python environment is needed only to generate test data.

## Render

```bash
./render_bags.sh --output real_run.mp4 --layout layouts/default_3d.json \
  --fps 30 --size 1280x720 --speed 0.2 \
  /path/to/first.mcap /path/to/second.mcap
```

The default layout shows a single 3D panel with a grid. Supply a Lichtblick layout data JSON file with `--layout` for your own topics, camera, and frames. Use `--assets-dir /path/to/assets` to serve URDFs or meshes at `http://127.0.0.1:<temporary-port>/assets/`; use relative `/assets/...` URLs in your layout. `--keep-merged` saves `<output>.merged.mcap` next to the MP4 for inspection. MCAP input paths can be anywhere readable by the user.

### Autoware extension

The Docker image only serves the web app. Lichtblick extensions run in Chrome, so the renderer imports a `.foxe` package into its temporary browser session before capture. To build the current Autoware plugin source in an isolated temporary directory and import it automatically:

```bash
./render_bags.sh --extension /home/maximeclement/autoware/tools/AutowareLichtblickPlugins \
  --layout /home/maximeclement/autoware/tools/AutowareLichtblickPlugins/layouts/RealVehicle.json \
  --output autoware.mp4 /path/to/first.mcap /path/to/second.mcap
```

Run `pnpm install` once in the extension source directory if it has no `node_modules`. You can also pass an already packaged `.foxe` file to `--extension`. The Autoware layouts include several panels; the renderer captures the first 3D canvas. Choose a single-panel layout for a full-size 3D video.

The renderer picks hardware GPU mode when an NVIDIA driver or `/dev/dri/renderD*` is available. `--sw-gl` forces Mesa llvmpipe. Both modes run Chrome under Xvfb with WebGL2; the active renderer is logged. On machines with a GPU, use `--sw-gl` if the driver cannot create a WebGL2 context.

Lichtblick supports discrete playback speeds: `0.01`, `0.02`, `0.05`, `0.1`, `0.2`, `0.5`, `0.8`, `1`, `2`, `3`, and `5`. A lower speed gives the browser more time to draw each requested frame, especially for dense point clouds or video topics. The MP4 always plays at `--fps`, independent of the capture speed.

## Reproduce the synthetic check

```bash
.venv/bin/python scripts/generate_test_mcap.py --output-dir fixtures
./render_bags.sh --output test_render.mp4 --fps 30 --size 1280x720 \
  fixtures/part1.mcap fixtures/part2.mcap
ffprobe -v error -select_streams v:0 \
  -show_entries stream=codec_name,pix_fmt,width,height,r_frame_rate,duration,nb_frames \
  -of json test_render.mp4
```

The script refuses to render if the MCAP HTTP endpoint does not answer a byte-range request with `206 Partial Content`. Caddy serves the MCAP, layout, and assets from the same origin; unknown files return `404` rather than the app shell. The wrapper removes its temporary merged bag and Docker container on exit or signals.
