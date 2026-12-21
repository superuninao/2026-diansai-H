const http = require("http");
const fs = require("fs");
const path = require("path");
const { spawn } = require("child_process");

const HOST = "127.0.0.1";
const PORT = Number(process.env.PORT || 8765);
const ROOT = __dirname;
const PUBLIC_DIR = path.join(ROOT, "public");

let activeRecording = null;
let previewProcess = null;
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
  const pad = (value) => String(value).padStart(2, "0");
  return [
    now.getFullYear(),
    pad(now.getMonth() + 1),
    pad(now.getDate()),
    "_",
    pad(now.getHours()),
    pad(now.getMinutes()),
    pad(now.getSeconds()),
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
    running: Boolean(previewProcess || activeRecording),
    mode: activeRecording ? "recording" : previewProcess ? "preview" : "idle",
    clients: previewClients.size,
  };
}

function broadcastPreview(chunk) {
  for (const res of Array.from(previewClients)) {
    try {
      res.write(chunk);
    } catch (error) {
      previewClients.delete(res);
    }
  }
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
  const url = new URL(req.url, `http://${HOST}:${PORT}`);
  const requested = url.pathname === "/" ? "/index.html" : url.pathname;
  const filePath = path.normalize(path.join(PUBLIC_DIR, requested));

  if (!filePath.startsWith(PUBLIC_DIR)) {
    sendText(res, 403, "Forbidden");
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
}

function chooseFolder() {
  const script = [
    "Add-Type -AssemblyName System.Windows.Forms",
    "$dialog = New-Object System.Windows.Forms.FolderBrowserDialog",
    "$dialog.Description = '选择录像保存文件夹'",
    "$dialog.ShowNewFolderButton = $true",
    "if ($dialog.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) {",
    "  [Console]::OutputEncoding = [System.Text.Encoding]::UTF8",
    "  Write-Output $dialog.SelectedPath",
    "} else {",
    "  exit 2",
    "}",
  ].join("; ");

  return new Promise((resolve, reject) => {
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
    child.stdout.on("data", (chunk) => { stdout += chunk.toString("utf8"); });
    child.stderr.on("data", (chunk) => { stderr += chunk.toString("utf8"); });
    child.on("error", reject);
    child.on("close", (code) => {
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
  });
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
    const child = spawn("ffprobe", args, { windowsHide: true });
    let stdout = "";
    let stderr = "";
    child.stdout.on("data", (chunk) => { stdout += chunk.toString("utf8"); });
    child.stderr.on("data", (chunk) => { stderr += chunk.toString("utf8"); });
    child.on("close", (code) => {
      if (code !== 0) {
        resolve({ ok: false, error: stderr.trim() || `ffprobe exited ${code}` });
        return;
      }
      try {
        const data = JSON.parse(stdout);
        const stream = data.streams && data.streams[0] ? data.streams[0] : {};
        resolve({
          ok: true,
          codec: stream.codec_name || "",
          width: stream.width || 0,
          height: stream.height || 0,
          frames: Number(stream.nb_read_frames || 0),
          duration: Number(data.format && data.format.duration || 0),
          size: Number(data.format && data.format.size || 0),
        });
      } catch (error) {
        resolve({ ok: false, error: "Could not parse ffprobe output" });
      }
    });
  });
}

function startPreview(rtspUrl) {
  const url = String(rtspUrl || "").trim();
  if (!url.startsWith("rtsp://")) {
    throw new Error("RTSP_URL must start with rtsp://");
  }
  if (activeRecording) {
    return previewStatus();
  }
  if (previewProcess) {
    return previewStatus();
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

  previewProcess = {
    process: child,
    stderr: "",
    startedMs: Date.now(),
  };

  child.stdout.on("data", broadcastPreview);
  child.stderr.on("data", (chunk) => {
    previewProcess.stderr += chunk.toString("utf8");
    if (previewProcess.stderr.length > 8000) {
      previewProcess.stderr = previewProcess.stderr.slice(-8000);
    }
  });
  child.on("close", () => {
    if (previewProcess && previewProcess.process === child) {
      previewProcess = null;
    }
  });
  child.on("error", () => {
    if (previewProcess && previewProcess.process === child) {
      previewProcess = null;
    }
  });

  return previewStatus();
}

function stopPreview() {
  if (!previewProcess) {
    return { stopped: false };
  }
  const child = previewProcess.process;
  previewProcess = null;
  try {
    child.stdin.write("q\n");
    child.stdin.end();
  } catch (error) {
  }
  setTimeout(() => {
    if (!child.killed) child.kill("SIGKILL");
  }, 3000);
  return { stopped: true };
}

function startRecording(payload) {
  if (activeRecording) {
    throw new Error(`已经在录制 ${activeRecording.questionName}，请先停止当前录制`);
  }

  const rtspUrl = String(payload.rtspUrl || "").trim();
  const outputDir = String(payload.outputDir || "").trim();
  const questionId = sanitizeName(payload.questionId || "Q");
  const questionName = String(payload.questionName || questionId).trim();

  if (!rtspUrl.startsWith("rtsp://")) {
    throw new Error("RTSP_URL 必须以 rtsp:// 开头");
  }
  if (!outputDir || !fs.existsSync(outputDir) || !fs.statSync(outputDir).isDirectory()) {
    throw new Error("保存文件夹不存在，请重新选择");
  }

  const fileName = `${questionId}_${timestampForFile()}.mkv`;
  const filePath = path.join(outputDir, fileName);
  stopPreview();

  const args = [
    "-hide_banner",
    "-loglevel", "warning",
    "-nostats",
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
  };
  activeRecording = recording;

  child.stdout.on("data", broadcastPreview);
  child.stderr.on("data", (chunk) => {
    recording.stderr += chunk.toString("utf8");
    if (recording.stderr.length > 8000) {
      recording.stderr = recording.stderr.slice(-8000);
    }
  });

  child.on("close", async (code) => {
    if (activeRecording && activeRecording.id === recording.id) {
      activeRecording = null;
    }
    const probe = fs.existsSync(filePath) ? await probeRecording(filePath) : { ok: false, error: "输出文件不存在" };
    history.unshift({
      id: recording.id,
      questionId,
      questionName,
      filePath,
      startedAt: recording.startedAt,
      stoppedAt: new Date().toLocaleString(),
      exitCode: code,
      probe,
      warning: code === 0 ? "" : recording.stderr.trim(),
    });
    if (history.length > 20) history.pop();
  });

  child.on("error", (error) => {
    if (activeRecording && activeRecording.id === recording.id) {
      activeRecording = null;
    }
    history.unshift({
      id: recording.id,
      questionId,
      questionName,
      filePath,
      startedAt: recording.startedAt,
      stoppedAt: new Date().toLocaleString(),
      exitCode: -1,
      probe: { ok: false, error: error.message },
      warning: error.message,
    });
  });

  return publicStatus(recording);
}

function stopActiveRecording() {
  return new Promise((resolve, reject) => {
    if (!activeRecording) {
      resolve({ stopped: false, message: "当前没有录制任务" });
      return;
    }

    const recording = activeRecording;
    const child = recording.process;
    let done = false;

    const finish = () => {
      if (done) return;
      done = true;
      resolve({ stopped: true, filePath: recording.filePath });
    };

    child.once("close", finish);
    try {
      child.stdin.write("q\n");
      child.stdin.end();
    } catch (error) {
      // Fall through to timeout-based kill.
    }

    setTimeout(() => {
      if (!child.killed && activeRecording && activeRecording.id === recording.id) {
        child.kill("SIGKILL");
      }
      finish();
    }, 15000);
  });
}

async function handleApi(req, res) {
  try {
    if (req.method === "GET" && req.url === "/api/status") {
      sendJson(res, 200, { active: publicStatus(), preview: previewStatus(), history });
      return;
    }

    if (req.method === "POST" && req.url === "/api/preview/start") {
      const payload = await readJson(req);
      const preview = startPreview(payload.rtspUrl);
      sendJson(res, 200, { preview });
      return;
    }

    if (req.method === "POST" && req.url === "/api/preview/stop") {
      const result = stopPreview();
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
      const recording = startRecording(payload);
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
    req.on("close", () => {
      previewClients.delete(res);
    });
    return;
  }
  serveStatic(req, res);
});

server.listen(PORT, HOST, () => {
  console.log(`H26 web recorder: http://${HOST}:${PORT}`);
});
