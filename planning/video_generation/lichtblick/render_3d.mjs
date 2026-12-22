import { chromium } from "playwright";
import { spawn } from "node:child_process";
import { once } from "node:events";

function parseArgs(argv) {
  const result = { swGl: false };
  for (let i = 0; i < argv.length; i++) {
    if (argv[i] === "--sw-gl") {
      result.swGl = true;
    } else if (argv[i].startsWith("--")) {
      const key = argv[i].slice(2).replace(/-([a-z])/g, (_, c) => c.toUpperCase());
      result[key] = argv[++i];
    } else {
      throw new Error(`Unexpected argument: ${argv[i]}`);
    }
  }
  for (const key of ["url", "output", "fps", "size", "speed", "startNs", "endNs"]) {
    if (!result[key])
      throw new Error(`Missing --${key.replace(/[A-Z]/g, (c) => `-${c.toLowerCase()}`)}`);
  }
  result.fps = Number(result.fps);
  result.speed = Number(result.speed);
  const dimensions = /^([0-9]+)x([0-9]+)$/.exec(result.size);
  if (!dimensions || !Number.isInteger(result.fps) || result.fps < 1 || result.fps > 120)
    throw new Error("Invalid --size or --fps");
  result.width = Number(dimensions[1]);
  result.height = Number(dimensions[2]);
  if (result.width < 320 || result.height < 240) throw new Error("Minimum size is 320x240");
  if (![0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 0.8, 1, 2, 3, 5].includes(result.speed))
    throw new Error(
      "Lichtblick supports playback speeds 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 0.8, 1, 2, 3, 5",
    );
  result.duration = Number(BigInt(result.endNs) - BigInt(result.startNs)) / 1e9;
  if (!(result.duration > 0)) throw new Error("MCAP must have a positive duration");
  return result;
}

const options = parseArgs(process.argv.slice(2));
let browser;
let ffmpeg;
let finished = false;
const stop = async () => {
  if (ffmpeg && !finished) ffmpeg.kill("SIGTERM");
  if (browser) await browser.close().catch(() => {});
};
for (const signal of ["SIGINT", "SIGTERM"]) {
  process.once(signal, () => {
    void stop().finally(() => process.exit(128 + (signal === "SIGINT" ? 2 : 15)));
  });
}

async function main() {
  const chromeArgs = ["--enable-gpu", "--use-gl=angle", "--ignore-gpu-blocklist"];
  if (options.swGl) chromeArgs.push("--use-angle=gl");
  else chromeArgs.push("--use-angle=gl-egl");
  browser = await chromium.launch({
    headless: false,
    executablePath: process.env.CHROME_BIN || "/usr/bin/google-chrome",
    args: chromeArgs,
  });
  const page = await browser.newPage({
    viewport: { width: options.width, height: options.height + 158 },
    deviceScaleFactor: 1,
    locale: "en-US",
    timezoneId: "UTC",
  });
  page.on("pageerror", (error) => console.error(`Browser error: ${error.message}`));
  await page.goto(options.url, { waitUntil: "domcontentloaded", timeout: 60_000 });
  if (options.extension) {
    await page
      .locator("input[data-puppeteer-file-upload]")
      .waitFor({ state: "attached", timeout: 30_000 });
    await page.locator("input[data-puppeteer-file-upload]").setInputFiles(options.extension);
    await page.waitForFunction(
      async () => {
        const databases = await indexedDB.databases();
        const name = databases
          .map((db) => db.name)
          .find((db) => db?.endsWith("lichtblick-extensions-local"));
        if (!name) return false;
        return await new Promise((resolve) => {
          const request = indexedDB.open(name);
          request.onerror = () => resolve(false);
          request.onsuccess = () => {
            const db = request.result;
            const tx = db.transaction("metadata", "readonly");
            const records = tx.objectStore("metadata").getAll();
            records.onerror = () => {
              db.close();
              resolve(false);
            };
            records.onsuccess = () => {
              const installed = records.result.length > 0;
              db.close();
              resolve(installed);
            };
          };
        });
      },
      null,
      { timeout: 60_000 },
    );
    console.error(`Installed browser extension: ${options.extension}`);
    await page.reload({ waitUntil: "domcontentloaded", timeout: 60_000 });
  }
  const canvas = page.locator('canvas[data-engine^="three.js"]').first();
  await canvas.waitFor({ state: "visible", timeout: 90_000 });
  await page.locator('[data-testid="play-button"]').waitFor({ timeout: 90_000 });
  await page
    .locator('[data-testid="playback-slider"] .mui-lnuvob-marker')
    .waitFor({ timeout: 90_000 });
  await page.locator('[data-testid="left-sidebar-button"]').click();
  const renderer = await canvas.evaluate((element) => {
    const gl = element.getContext("webgl2");
    if (!gl) return null;
    const info = gl.getExtension("WEBGL_debug_renderer_info");
    return info ? gl.getParameter(info.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER);
  });
  if (!renderer) throw new Error("WebGL2 did not initialize");
  console.error(`WebGL2 renderer: ${renderer}`);

  await page.locator('[data-testid="PlaybackSpeedControls-Dropdown"]').click();
  await page.getByRole("menuitem", { name: `${options.speed}×`, exact: true }).click();
  await page.locator('[data-testid="seek-backward-button"]').click();
  await page.waitForTimeout(350);
  await page.addStyleTag({
    content: `
    canvas[data-engine^="three.js"] + div { display: none !important; }
    [data-testid^="panel-mouseenter-container"] button,
    [data-testid^="panel-mouseenter-container"] [role="button"],
    .MuiSnackbar-root, [role="alert"] { visibility: hidden !important; }
  `,
  });
  const bounds = await canvas.boundingBox();
  if (!bounds) throw new Error("3D canvas has no bounding box");
  const clip = {
    x: Math.ceil(bounds.x),
    y: Math.ceil(bounds.y),
    width: Math.floor((bounds.width - Math.ceil(bounds.x) + bounds.x) / 2) * 2,
    height: Math.floor((bounds.height - Math.ceil(bounds.y) + bounds.y) / 2) * 2,
    scale: 1,
  };
  if (clip.width < 2 || clip.height < 2) throw new Error("3D canvas is too small");
  console.error(`Canvas clip: ${clip.width}x${clip.height} at ${clip.x},${clip.y}`);
  if (
    await page
      .locator("body")
      .innerText()
      .then((t) =>
        /Error creating WebGL context|This panel encountered an unexpected error/.test(t),
      )
  )
    throw new Error("Lichtblick reports a 3D panel error");

  ffmpeg = spawn(
    "ffmpeg",
    [
      "-hide_banner",
      "-loglevel",
      "error",
      "-y",
      "-f",
      "image2pipe",
      "-vcodec",
      "png",
      "-framerate",
      String(options.fps),
      "-i",
      "pipe:0",
      "-c:v",
      "libx264",
      "-preset",
      "slow",
      "-crf",
      "18",
      "-pix_fmt",
      "yuv420p",
      "-movflags",
      "+faststart",
      options.output,
    ],
    { stdio: ["pipe", "inherit", "inherit"] },
  );
  ffmpeg.on("error", (error) => console.error(`ffmpeg: ${error.message}`));
  const cdp = await page.context().newCDPSession(page);
  const frameCount = Math.round(options.duration * options.fps);
  if (frameCount < 2) throw new Error("Bag duration is too short for requested FPS");
  const progress = () =>
    page
      .locator('[data-testid="playback-slider"] .mui-lnuvob-marker')
      .evaluate((element) => Number.parseFloat(element.style.left) / 100);
  console.error(
    `Capturing ${frameCount} frames at ${options.fps} FPS over ${options.duration.toFixed(3)} bag seconds`,
  );

  let lastProgress = await progress();
  for (let index = 0; index < frameCount; index++) {
    if (index === 1) await page.locator('[data-testid="play-button"]').click();
    const target = index / (options.duration * options.fps);
    const deadline = Date.now() + Math.max(30_000, (options.duration / options.speed) * 4000);
    while (index > 0) {
      const current = await progress();
      if (current >= target - 0.001) {
        lastProgress = current;
        break;
      }
      if (Date.now() > deadline)
        throw new Error(
          `Playback stalled at ${(current * 100).toFixed(2)}% while waiting for frame ${index}`,
        );
      await page.waitForTimeout(5);
    }
    const screenshot = await cdp.send("Page.captureScreenshot", {
      format: "png",
      captureBeyondViewport: false,
      fromSurface: true,
      clip,
    });
    if (!ffmpeg.stdin.write(Buffer.from(screenshot.data, "base64")))
      await once(ffmpeg.stdin, "drain");
    if (index % Math.max(1, Math.round(options.fps * 2)) === 0 || index === frameCount - 1)
      console.error(
        `Frame ${index + 1}/${frameCount}, bag progress ${(lastProgress * 100).toFixed(1)}%`,
      );
  }
  ffmpeg.stdin.end();
  const [exitCode] = await once(ffmpeg, "close");
  finished = true;
  if (exitCode !== 0) throw new Error(`ffmpeg exited with ${exitCode}`);
  console.error(`Rendered ${options.output}`);
}

try {
  await main();
} catch (error) {
  console.error(error?.stack || error);
  process.exitCode = 1;
} finally {
  await stop();
}
