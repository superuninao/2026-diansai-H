const http = require("http");
const fs = require("fs");
const path = require("path");
const { spawn } = require("child_process");

const HOST = "127.0.0.1";
const PORT = Number(process.env.PORT || 8765);
const ROOT = __dirname;
const PUBLIC_DIR = path.join(ROOT, "public");

let activeRecording = null;
let previewState = null;
let startingLock = false;
let stoppingPromise = null;
let folderPickerPromise = null;
let shuttingDown = false;
const previewClients = new Set();
const history = [];

function sendJson(res, status, data) {
  const body = JSON.stringify(data, null, 2);
  res.writeHead(status, {
    "Content-Type": "application/json; charset=utf-8",
    "Content-Length": Buffer.byteLength(body),
  });
  res.end(body);
}

function sendText(res, status, text, contentType = "text/plain; charset=utf-8") {
  res.writeHead(status, {
    "Content-Type": contentType,
    "Content-Length": Buffer.byteLength(text),
  });
  res.end(text);
}

function validateOrigin(req) {
  const origin = req.headers.origin;
  if (!origin) return true;
  return (
    origin === `http://${HOST}:${PORT}` ||
    origin === `http://localhost:${PORT}`
  );
}

function validateRtspUrl(raw) {
  const value = String(raw || "").trim();
  if (!value || /\s/.test(value)) {
    throw new Error("RTSP_URL 不能为空且不能包含空格");
  }
  let parsed;
  try {
    parsed = new URL(value);
  } catch (error) {
    throw new Error("RTSP_URL 格式无效，示例：rtsp://192.168.137.100:8554/test");
  }
  if (parsed.protocol !== "rtsp:" || !parsed.hostname) {
    throw new Error("RTSP_URL 必须以 rtsp:// 开头并包含有效主机地址");
  }
  return value;
}

function readJson(req) {
  return new Promise((resolve, reject) => {
    let body = "";
    req.on("data", (chunk) => {
      body += chunk;
      if (body.length > 1024 * 1024) {
        reject(new Error("Request body too large"));
        req.destroy();
      }
    });
    req.on("end", () => {
      if (!body.trim()) {
        resolve({});
        return;
      }
      try {
        resolve(JSON.parse(body));
      } catch (error) {
        reject(new Error("Invalid JSON body"));
      }
    });
    req.on("error", reject);
  });
}

function sanitizeName(value) {
  return String(value || "")
    .trim()
    .replace(/[\\/:*?"<>|]/g, "_")
    .replace(/\s+/g, "_")
    .slice(0, 40) || "question";
}

function timestampForFile() {
  const now = new Date();
  const pad = (value, width = 2) => String(value).padStart(width, "0");
  return [
    now.getFullYear(),
    pad(now.getMonth() + 1),
    pad(now.getDate()),
    "_",
    pad(now.getHours()),
    pad(now.getMinutes()),
    pad(now.getSeconds()),
    "_",
    pad(now.getMilliseconds(), 3),
  ].join("");
}

function publicStatus(recording = activeRecording) {
  if (!recording) return null;
  return {
    id: recording.id,
    questionId: recording.questionId,
    questionName: recording.questionName,
    filePath: recording.filePath,
    startedAt: recording.startedAt,
    seconds: Math.max(0, Math.round((Date.now() - recording.startedMs) / 1000)),
  };
}

function previewStatus() {
  return {
    running: Boolean(previewState || activeRecording),
    mode: activeRecording ? "recording" : previewState ? "preview" : "idle",
    clients: previewClients.size,
  };
}

function broadcastPreview(chunk) {
  for (const res of Array.from(previewClients)) {
    if (res.destroyed || res.writableEnded) {
      previewClients.delete(res);
      continue;
    }
    if (res.writableNeedDrain) {
      continue;
    }
    try {
      res.write(chunk);
    } catch (error) {
      previewClients.delete(res);
    }
  }
}

function closePreviewClients() {
  for (const res of Array.from(previewClients)) {
    previewClients.delete(res);
    try {
      if (!res.destroyed && !res.writableEnded) {
        res.end();
      }
    } catch (error) {
      // Ignore already-closed client sockets.
    }
  }
}

function isProcessAlive(child) {
  return Boolean(child && child.exitCode === null && child.signalCode === null);
}

function gracefulStopChild(child, timeoutMs = 3000) {
  return new Promise((resolve) => {
    if (!isProcessAlive(child)) {
      resolve();
      return;
    }
    let finished = false;
    let timer = null;
    const done = () => {
      if (finished) return;
      finished = true;
      if (timer) clearTimeout(timer);
      resolve();
    };
    child.once("close", done);
    child.once("error", done);
    try {
      if (child.stdin && !child.stdin.destroyed) {
        child.stdin.write("q\n");
        child.stdin.end();
      }
    } catch (error) {
      // Fall through to timeout kill.
    }
    timer = setTimeout(() => {
      if (isProcessAlive(child)) {
        try {
          child.kill("SIGKILL");
        } catch (error) {
          // Process may have exited concurrently.
        }
      }
      done();
    }, timeoutMs);
  });
}

function getMime(filePath) {
  const ext = path.extname(filePath).toLowerCase();
  if (ext === ".html") return "text/html; charset=utf-8";
  if (ext === ".css") return "text/css; charset=utf-8";
  if (ext === ".js") return "application/javascript; charset=utf-8";
  if (ext === ".json") return "application/json; charset=utf-8";
  return "application/octet-stream";
}

function serveStatic(req, res) {
  let url;
  try {
    url = new URL(req.url, `http://${HOST}:${PORT}`);
  } catch (error) {
    sendText(res, 400, "Bad Request");
    return;
  }
  const requested = url.pathname === "/" ? "/index.html" : url.pathname;
  const filePath = path.resolve(PUBLIC_DIR, `.${requested}`);
  const rel = path.relative(PUBLIC_DIR, filePath);

  if (rel.startsWith("..") || path.isAbsolute(rel)) {
    sendText(res, 403, "Forbidden");
    return;
  }

  fs.stat(filePath, (statErr, stats) => {
    if (statErr || !stats.isFile()) {
      sendText(res, 404, "Not found");
      return;
    }
    fs.readFile(filePath, (error, data) => {
      if (error) {
        sendText(res, 404, "Not found");
        return;
      }
      res.writeHead(200, { "Content-Type": getMime(filePath) });
      res.end(data);
    });
  });
}

function chooseFolder() {
  if (folderPickerPromise) {
    return folderPickerPromise;
  }
  const script = [
    "Add-Type -AssemblyName System.Windows.Forms",
    "$owner = New-Object System.Windows.Forms.Form",
    "$owner.TopMost = $true",
    "$dialog = New-Object System.Windows.Forms.FolderBrowserDialog",
    "$dialog.Description = '选择录像保存文件夹'",
    "$dialog.ShowNewFolderButton = $true",
    "if ($dialog.ShowDialog($owner) -eq [System.Windows.Forms.DialogResult]::OK) {",
    "  [Console]::OutputEncoding = [System.Text.Encoding]::UTF8",
    "  Write-Output $dialog.SelectedPath",
    "} else {",
    "  exit 2",
    "}",
  ].join("; ");

  folderPickerPromise = new Promise((resolve, reject) => {
    const child = spawn("powershell", [
      "-NoProfile",
      "-STA",
      "-ExecutionPolicy",
      "Bypass",
      "-Command",
      script,
    ], {
      windowsHide: false,
    });

    let stdout = "";
    let stderr = "";
    const timer = setTimeout(() => {
      if (isProcessAlive(child)) {
        try { child.kill("SIGKILL"); } catch (e) {}
      }
    }, 5 * 60 * 1000);

    child.stdout.on("data", (chunk) => { stdout += chunk.toString("utf8"); });
    child.stderr.on("data", (chunk) => { stderr += chunk.toString("utf8"); });
    child.on("error", (err) => {
      clearTimeout(timer);
      reject(err);
    });
    child.on("close", (code) => {
      clearTimeout(timer);
      if (code === 2) {
        resolve("");
        return;
      }
      if (code !== 0) {
        reject(new Error(stderr.trim() || `Folder picker failed: ${code}`));
        return;
      }
      resolve(stdout.trim());
    });
  }).finally(() => {
    folderPickerPromise = null;
  });

  return folderPickerPromise;
}

function probeRecording(filePath) {
  return new Promise((resolve) => {
    const args = [
      "-v", "error",
      "-select_streams", "v:0",
      "-count_frames",
      "-show_entries",
      "stream=codec_name,width,height,avg_frame_rate,nb_read_frames:format=duration,size",
      "-of", "json",
      filePath,
    ];
    let settled = false;
    const finish = (result) => {
      if (settled) return;
      settled = true;
      if (timer) clearTimeout(timer);
      resolve(result);
    };

    const child = spawn("ffprobe", args, { windowsHide: true });
    let stdout = "";
    let stderr = "";
    const timer = setTimeout(() => {
      if (isProcessAlive(child)) {
        try { child.kill("SIGKILL"); } catch (e) {}
      }
      finish({ ok: false, error: "ffprobe timed out" });
    }, 15000);

    child.stdout.on("data", (chunk) => { stdout += chunk.toString("utf8"); });
    child.stderr.on("data", (chunk) => { stderr += chunk.toString("utf8"); });
    child.on("error", (error) => {
      finish({ ok: false, error: error.message || "ffprobe failed to start" });
    });
    child.on("close", (code) => {
      if (code !== 0) {
        finish({ ok: false, error: stderr.trim() || `ffprobe exited ${code}` });
        return;
      }
      try {
        const data = JSON.parse(stdout);
        const stream = data.streams && data.streams[0] ? data.streams[0] : {};
        const frames = Number(stream.nb_read_frames);
        const duration = Number(data.format && data.format.duration);
        const size = Number(data.format && data.format.size);
        finish({
          ok: true,
          codec: stream.codec_name || "",
          width: Number.isFinite(Number(stream.width)) ? Number(stream.width) : 0,
          height: Number.isFinite(Number(stream.height)) ? Number(stream.height) : 0,
          frames: Number.isFinite(frames) ? frames : 0,
          duration: Number.isFinite(duration) ? duration : 0,
          size: Number.isFinite(size) ? size : 0,
        });
      } catch (error) {
        finish({ ok: false, error: "Could not parse ffprobe output" });
      }
    });
  });
}

async function stopPreview(closeClients = true) {
  if (!previewState) {
    return { stopped: false };
  }
  const state = previewState;
  previewState = null;
  await gracefulStopChild(state.process, 3000);
  if (closeClients && !activeRecording) {
    closePreviewClients();
  }
  return { stopped: true };
}

async function startPreview(rtspUrl) {
  const url = validateRtspUrl(rtspUrl);
  if (activeRecording) {
    return previewStatus();
  }
  if (previewState) {
    if (previewState.rtspUrl === url) {
      return previewStatus();
    }
    await stopPreview(false);
  }

  const args = [
    "-hide_banner",
    "-loglevel", "warning",
    "-nostats",
    "-rtsp_transport", "udp",
    "-timeout", "15000000",
    "-fflags", "nobuffer",
    "-flags", "low_delay",
    "-i", url,
    "-an",
    "-vf", "fps=12,scale=960:-1",
    "-q:v", "7",
    "-f", "mpjpeg",
    "-boundary_tag", "frame",
    "pipe:1",
  ];

  const child = spawn("ffmpeg", args, {
    stdio: ["pipe", "pipe", "pipe"],
    windowsHide: true,
  });

  const state = {
    process: child,
    rtspUrl: url,
    stderr: "",
    startedMs: Date.now(),
  };
  previewState = state;

  child.stdout.on("data", broadcastPreview);
  child.stderr.on("data", (chunk) => {
    state.stderr += chunk.toString("utf8");
    if (state.stderr.length > 8000) {
      state.stderr = state.stderr.slice(-8000);
    }
  });
  child.on("close", () => {
    if (previewState === state) {
      previewState = null;
    }
  });
  child.on("error", () => {
    if (previewState === state) {
      previewState = null;
    }
  });

  return previewStatus();
}

async function startRecording(payload) {
  if (startingLock || activeRecording) {
    const label = activeRecording ? activeRecording.questionName : "上一任务";
    throw new Error(`已经在录制 ${label}，请先停止当前录制`);
  }

  const rtspUrl = validateRtspUrl(payload.rtspUrl);
  const outputDir = String(payload.outputDir || "").trim();
  const questionId = sanitizeName(payload.questionId || "Q");
  const questionName = String(payload.questionName || questionId).trim();

  if (!outputDir || !fs.existsSync(outputDir) || !fs.statSync(outputDir).isDirectory()) {
    throw new Error("保存文件夹不存在，请重新选择");
  }

  startingLock = true;
  try {
    // Wait for preview ffmpeg to exit before opening a second RTSP client to K230.
    await stopPreview(false);

    const fileName = `${questionId}_${timestampForFile()}.mkv`;
    const filePath = path.join(outputDir, fileName);

    const args = [
      "-hide_banner",
      "-loglevel", "warning",
      "-nostats",
      "-n",
      "-rtsp_transport", "udp",
      "-timeout", "15000000",
      "-buffer_size", "1048576",
      "-analyzeduration", "10000000",
      "-probesize", "10000000",
      "-i", rtspUrl,
      "-map", "0:v:0",
      "-c:v", "copy",
      "-an",
      "-f", "matroska",
      filePath,
      "-map", "0:v:0",
      "-an",
      "-vf", "fps=12,scale=960:-1",
      "-q:v", "7",
      "-f", "mpjpeg",
      "-boundary_tag", "frame",
      "pipe:1",
    ];

    const child = spawn("ffmpeg", args, {
      cwd: outputDir,
      stdio: ["pipe", "pipe", "pipe"],
      windowsHide: true,
    });

    const recording = {
      id: `${questionId}_${Date.now()}`,
      questionId,
      questionName,
      filePath,
      startedAt: new Date().toLocaleString(),
      startedMs: Date.now(),
      process: child,
      stderr: "",
      finalized: false,
    };
    activeRecording = recording;

    const finalizeHistory = async (code, errorMessage = "") => {
      if (recording.finalized) return;
      recording.finalized = true;
      if (activeRecording && activeRecording.id === recording.id) {
        activeRecording = null;
      }
      if (!previewState) {
        closePreviewClients();
      }
      const probe = errorMessage
        ? { ok: false, error: errorMessage }
        : fs.existsSync(filePath)
          ? await probeRecording(filePath)
          : { ok: false, error: "输出文件不存在" };
      history.unshift({
        id: recording.id,
        questionId,
        questionName,
        filePath,
        startedAt: recording.startedAt,
        stoppedAt: new Date().toLocaleString(),
        exitCode: code,
        probe,
        warning: errorMessage || (code === 0 ? "" : recording.stderr.trim()),
      });
      if (history.length > 20) history.pop();
    };

    child.stdout.on("data", broadcastPreview);
    child.stderr.on("data", (chunk) => {
      recording.stderr += chunk.toString("utf8");
      if (recording.stderr.length > 8000) {
        recording.stderr = recording.stderr.slice(-8000);
      }
    });
    child.on("close", (code) => { finalizeHistory(code); });
    child.on("error", (error) => { finalizeHistory(-1, error.message); });

    return publicStatus(recording);
  } finally {
    startingLock = false;
  }
}

function stopActiveRecording() {
  if (stoppingPromise) {
    return stoppingPromise;
  }
  if (!activeRecording) {
    return Promise.resolve({ stopped: false, message: "当前没有录制任务" });
  }

  const recording = activeRecording;
  stoppingPromise = gracefulStopChild(recording.process, 15000)
    .then(() => ({ stopped: true, filePath: recording.filePath }))
    .finally(() => {
      stoppingPromise = null;
    });
  return stoppingPromise;
}

async function handleApi(req, res) {
  try {
    if (req.method === "POST" && !validateOrigin(req)) {
      sendJson(res, 403, { error: "Cross-origin POST rejected" });
      return;
    }

    if (req.method === "GET" && req.url === "/api/status") {
      sendJson(res, 200, { active: publicStatus(), preview: previewStatus(), history });
      return;
    }

    if (req.method === "POST" && req.url === "/api/preview/start") {
      const payload = await readJson(req);
      const preview = await startPreview(payload.rtspUrl);
      sendJson(res, 200, { preview });
      return;
    }

    if (req.method === "POST" && req.url === "/api/preview/stop") {
      const result = await stopPreview(true);
      sendJson(res, 200, result);
      return;
    }

    if (req.method === "POST" && req.url === "/api/choose-folder") {
      const folder = await chooseFolder();
      sendJson(res, 200, { folder });
      return;
    }

    if (req.method === "POST" && req.url === "/api/start") {
      const payload = await readJson(req);
      const recording = await startRecording(payload);
      sendJson(res, 200, { recording });
      return;
    }

    if (req.method === "POST" && req.url === "/api/stop") {
      const result = await stopActiveRecording();
      sendJson(res, 200, result);
      return;
    }

    sendJson(res, 404, { error: "Unknown API route" });
  } catch (error) {
    sendJson(res, 400, { error: error.message });
  }
}

const server = http.createServer((req, res) => {
  if (req.url.startsWith("/api/")) {
    handleApi(req, res);
    return;
  }
  if (req.url.startsWith("/preview.mjpg")) {
    res.writeHead(200, {
      "Content-Type": "multipart/x-mixed-replace; boundary=frame",
      "Cache-Control": "no-store, no-cache, must-revalidate, private",
      "Pragma": "no-cache",
      "Connection": "close",
    });
    previewClients.add(res);
    const cleanup = () => { previewClients.delete(res); };
    req.on("close", cleanup);
    res.on("close", cleanup);
    res.on("error", cleanup);
    return;
  }
  serveStatic(req, res);
});

server.on("error", (error) => {
  console.error(`Server error on http://${HOST}:${PORT}: ${error.message}`);
  process.exit(1);
});

async function shutdown(signal) {
  if (shuttingDown) return;
  shuttingDown = true;
  console.log(`\nReceived ${signal}, stopping active ffmpeg processes...`);
  try {
    await Promise.all([stopPreview(true), stopActiveRecording()]);
  } catch (error) {
    // Best-effort cleanup during exit.
  }
  closePreviewClients();
  server.close(() => process.exit(0));
  setTimeout(() => process.exit(0), 2000).unref();
}

process.on("SIGINT", () => { shutdown("SIGINT"); });
process.on("SIGTERM", () => { shutdown("SIGTERM"); });

server.listen(PORT, HOST, () => {
  console.log(`H26 web recorder: http://${HOST}:${PORT}`);
});
