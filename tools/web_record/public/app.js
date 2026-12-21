const questions = [
  { id: "Q1", name: "第一问" },
  { id: "Q2", name: "第二问" },
  { id: "Q3", name: "第三问" },
  { id: "Q4", name: "第四问" },
];

const rtspUrlInput = document.querySelector("#rtspUrl");
const outputDirInput = document.querySelector("#outputDir");
const chooseFolderBtn = document.querySelector("#chooseFolderBtn");
const startPreviewBtn = document.querySelector("#startPreviewBtn");
const stopPreviewBtn = document.querySelector("#stopPreviewBtn");
const previewImage = document.querySelector("#previewImage");
const previewFrame = document.querySelector(".preview-frame");
const previewPlaceholder = document.querySelector("#previewPlaceholder");
const questionsEl = document.querySelector("#questions");
const activeBadge = document.querySelector("#activeBadge");
const historyEl = document.querySelector("#history");
const logEl = document.querySelector("#log");

const MAX_LOG_LINES = 150;
const questionCards = new Map();

let active = null;
let preview = { running: false, mode: "idle", clients: 0 };
let actionBusy = false;
let pollInFlight = false;
let lastPollError = "";
const logLines = [];

function log(message) {
  const time = new Date().toLocaleTimeString();
  logLines.unshift(`[${time}] ${message}`);
  if (logLines.length > MAX_LOG_LINES) {
    logLines.length = MAX_LOG_LINES;
  }
  logEl.textContent = logLines.join("\n");
}

async function api(url, options = {}) {
  const response = await fetch(url, {
    method: options.method || "GET",
    headers: { "Content-Type": "application/json" },
    body: options.body ? JSON.stringify(options.body) : undefined,
  });
  const text = await response.text();
  let data = {};
  if (text.trim()) {
    try {
      data = JSON.parse(text);
    } catch (error) {
      if (!response.ok) {
        throw new Error(`HTTP ${response.status}: ${text.slice(0, 120)}`);
      }
      throw new Error("服务端返回了非 JSON 响应");
    }
  }
  if (!response.ok) {
    throw new Error(data.error || `HTTP ${response.status}`);
  }
  return data;
}

function saveLocalInputs() {
  localStorage.setItem("h26_rtsp_url", rtspUrlInput.value.trim());
  localStorage.setItem("h26_output_dir", outputDirInput.value.trim());
}

function loadLocalInputs() {
  rtspUrlInput.value = localStorage.getItem("h26_rtsp_url") || "";
  outputDirInput.value = localStorage.getItem("h26_output_dir") || "";
}

function initQuestionCards() {
  questionsEl.textContent = "";
  for (const question of questions) {
    const card = document.createElement("article");
    card.className = "question";

    const title = document.createElement("h2");
    title.textContent = question.name;

    const hintEl = document.createElement("div");
    hintEl.className = "hint";

    const btn = document.createElement("button");
    btn.type = "button";
    btn.addEventListener("click", () => {
      if (actionBusy) return;
      const isCurrentActive = Boolean(active && active.questionId === question.id);
      if (isCurrentActive) {
        stopRecording();
      } else {
        startRecording(question);
      }
    });

    card.append(title, hintEl, btn);
    questionsEl.appendChild(card);
    questionCards.set(question.id, { card, hintEl, btn, question });
  }
}

function renderQuestions() {
  for (const { card, hintEl, btn, question } of questionCards.values()) {
    const isActive = Boolean(active && active.questionId === question.id);
    const disabledByOther = Boolean(active && active.questionId !== question.id);

    card.className = `question${isActive ? " recording" : ""}`;
    hintEl.textContent = isActive
      ? `正在录制 ${active.seconds || 0} 秒`
      : disabledByOther
        ? `当前正在录制 ${active.questionName}`
        : "手动开始，完成本问后停止";
    btn.textContent = isActive ? "停止录制" : "开始录制";
    btn.disabled = actionBusy || disabledByOther;
  }
}

function renderActive() {
  if (!active) {
    activeBadge.className = "badge idle";
    activeBadge.textContent = "空闲";
    return;
  }
  activeBadge.className = "badge recording";
  activeBadge.textContent = `${active.questionName} ${active.seconds || 0}s`;
}

function renderPreview() {
  if (preview && preview.running) {
    previewPlaceholder.textContent =
      preview.mode === "recording" ? "录制中预览连接中..." : "实时预览连接中...";
    if (!previewImage.src || !previewImage.src.includes("/preview.mjpg")) {
      previewFrame.classList.remove("active");
      previewImage.src = `/preview.mjpg?ts=${Date.now()}`;
    }
  } else {
    previewFrame.classList.remove("active");
    previewImage.removeAttribute("src");
    previewPlaceholder.textContent = "未开始预览";
  }
}

function formatProbe(probe) {
  if (!probe) return "未校验";
  if (!probe.ok) return `校验失败：${probe.error || "unknown"}`;
  const dur = Number.isFinite(probe.duration) ? probe.duration.toFixed(1) : "0.0";
  const frames = Number.isFinite(probe.frames) ? probe.frames : 0;
  return `${probe.width || 0}x${probe.height || 0}, ${frames} frames, ${dur}s`;
}

function renderHistory(history) {
  if (!history || history.length === 0) {
    historyEl.className = "history empty";
    historyEl.textContent = "还没有录像记录";
    return;
  }

  historyEl.className = "history";
  historyEl.textContent = "";
  for (const item of history.slice(0, 8)) {
    const node = document.createElement("div");
    node.className = "history-item";

    const strong = document.createElement("strong");
    strong.textContent = `${item.questionName} ${item.probe && item.probe.ok ? "通过" : "待检查"}`;

    const pathMeta = document.createElement("div");
    pathMeta.className = "meta";
    pathMeta.textContent = item.filePath || "";

    const probeMeta = document.createElement("div");
    probeMeta.className = "meta";
    probeMeta.textContent = formatProbe(item.probe);

    node.append(strong, pathMeta, probeMeta);
    historyEl.appendChild(node);
  }
}

async function refreshStatus() {
  if (pollInFlight) return;
  pollInFlight = true;
  try {
    const data = await api("/api/status");
    lastPollError = "";
    active = data.active;
    preview = data.preview || { running: false, mode: "idle", clients: 0 };
    renderActive();
    renderPreview();
    renderQuestions();
    renderHistory(data.history);
  } catch (error) {
    if (error.message !== lastPollError) {
      lastPollError = error.message;
      log(`状态刷新失败：${error.message}`);
    }
  } finally {
    pollInFlight = false;
  }
}

function scheduleNextPoll() {
  setTimeout(async () => {
    await refreshStatus();
    scheduleNextPoll();
  }, 1000);
}

async function startPreview() {
  const rtspUrl = rtspUrlInput.value.trim();
  saveLocalInputs();
  if (!rtspUrl.startsWith("rtsp://")) {
    log("请先填入 K230 串口打印的 RTSP_URL");
    rtspUrlInput.focus();
    return;
  }

  startPreviewBtn.disabled = true;
  try {
    const data = await api("/api/preview/start", {
      method: "POST",
      body: { rtspUrl },
    });
    preview = data.preview;
    previewFrame.classList.remove("active");
    previewImage.src = `/preview.mjpg?ts=${Date.now()}`;
    renderPreview();
    log("实时预览已启动");
  } catch (error) {
    log(`启动预览失败：${error.message}`);
  } finally {
    startPreviewBtn.disabled = false;
  }
}

async function stopPreview() {
  stopPreviewBtn.disabled = true;
  try {
    const result = await api("/api/preview/stop", { method: "POST" });
    preview = { running: Boolean(active), mode: active ? "recording" : "idle", clients: 0 };
    if (!active) {
      previewImage.removeAttribute("src");
    }
    renderPreview();
    if (result.stopped) {
      log("实时预览已停止");
    } else if (active) {
      log("当前正在录制，画面将继续保持预览");
    } else {
      log("当前没有运行中的预览");
    }
  } catch (error) {
    log(`停止预览失败：${error.message}`);
  } finally {
    stopPreviewBtn.disabled = false;
  }
}

async function chooseFolder() {
  chooseFolderBtn.disabled = true;
  try {
    const data = await api("/api/choose-folder", { method: "POST" });
    if (data.folder) {
      outputDirInput.value = data.folder;
      saveLocalInputs();
      log(`已选择保存文件夹：${data.folder}`);
    } else {
      log("已取消选择文件夹");
    }
  } catch (error) {
    log(`选择文件夹失败：${error.message}`);
  } finally {
    chooseFolderBtn.disabled = false;
  }
}

async function startRecording(question) {
  const rtspUrl = rtspUrlInput.value.trim();
  const outputDir = outputDirInput.value.trim();
  saveLocalInputs();

  if (!rtspUrl.startsWith("rtsp://")) {
    log("请先填入 K230 串口打印的 RTSP_URL");
    rtspUrlInput.focus();
    return;
  }
  if (!outputDir) {
    log("请先选择保存文件夹");
    outputDirInput.focus();
    return;
  }

  actionBusy = true;
  renderQuestions();
  try {
    const data = await api("/api/start", {
      method: "POST",
      body: {
        rtspUrl,
        outputDir,
        questionId: question.id,
        questionName: question.name,
      },
    });
    active = data.recording;
    preview = { running: true, mode: "recording", clients: 0 };
    previewFrame.classList.remove("active");
    previewImage.src = `/preview.mjpg?ts=${Date.now()}`;
    renderPreview();
    log(`${question.name} 已开始录制：${active.filePath}`);
  } catch (error) {
    log(`开始录制失败：${error.message}`);
  } finally {
    actionBusy = false;
    await refreshStatus();
  }
}

async function stopRecording() {
  actionBusy = true;
  renderQuestions();
  try {
    const result = await api("/api/stop", { method: "POST" });
    if (result.stopped) {
      log(`已停止录制：${result.filePath}`);
    } else {
      log(result.message || "当前没有录制任务");
    }
  } catch (error) {
    log(`停止录制失败：${error.message}`);
  } finally {
    actionBusy = false;
    renderQuestions();
    setTimeout(refreshStatus, 800);
  }
}

previewImage.addEventListener("load", () => {
  if (preview && preview.running) {
    previewFrame.classList.add("active");
  }
});

previewImage.addEventListener("error", () => {
  previewFrame.classList.remove("active");
});

chooseFolderBtn.addEventListener("click", chooseFolder);
startPreviewBtn.addEventListener("click", startPreview);
stopPreviewBtn.addEventListener("click", stopPreview);
rtspUrlInput.addEventListener("change", saveLocalInputs);
outputDirInput.addEventListener("change", saveLocalInputs);

loadLocalInputs();
initQuestionCards();
renderQuestions();
refreshStatus().then(scheduleNextPoll);
