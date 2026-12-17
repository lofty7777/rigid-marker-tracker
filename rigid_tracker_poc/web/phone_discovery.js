/* Shared LAN phone discovery UI for the tracker, experiment and stereo pages. */
(function (global) {
  "use strict";

  function escapeHtml(value) {
    return String(value).replace(/[&<>"']/g, (character) => ({
      "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
    }[character]));
  }

  function formatSeconds(milliseconds) {
    return Number.isFinite(Number(milliseconds)) ? `${(Number(milliseconds) / 1000).toFixed(1)} 秒` : "—";
  }

  class PhoneFinder {
    constructor(options) {
      this.container = options.container;
      this.mode = options.mode === "dual" ? "dual" : "single";
      this.getPreferredUrls = options.getPreferredUrls || (() => []);
      this.canSelect = options.canSelect || (() => true);
      this.onSelect = options.onSelect;
      this.onLog = options.onLog || (() => {});
      this.cameras = [];
      this.pending = false;
      this.message = "手机亮屏并停留在 Marker Phone Camera 预览界面，然后点击发现。";
      this.container.innerHTML = `
        <div class="pf-shell">
          <div class="pf-head">
            <button type="button" class="primary pf-scan">发现同网络手机</button>
            <span class="pf-status">${escapeHtml(this.message)}</span>
          </div>
          <div class="pf-list"></div>
        </div>`;
      this.button = this.container.querySelector(".pf-scan");
      this.statusElement = this.container.querySelector(".pf-status");
      this.listElement = this.container.querySelector(".pf-list");
      this.button.addEventListener("click", () => this.scan());
      this.listElement.addEventListener("click", (event) => {
        const button = event.target.closest("button[data-pf-index]");
        if (button) this.select(Number(button.dataset.pfIndex), Number(button.dataset.pfSlot || 1));
      });
      this.render();
    }

    preferredUrls() {
      return (this.getPreferredUrls() || []).map((url) => String(url || "").trim());
    }

    async scan() {
      if (this.pending) return;
      this.pending = true;
      this.button.disabled = true;
      this.message = "正在扫描当前局域网 8080–8090 端口，通常需要 3–6 秒…";
      this.render();
      try {
        const response = await fetch("/api/cameras/discover", {cache: "no-store"});
        const payload = await response.json();
        if (!response.ok) throw new Error(payload.error || `HTTP ${response.status}`);
        this.cameras = payload.cameras || [];
        if (this.cameras.length) {
          this.message = `发现 ${this.cameras.length} 台手机，用时 ${formatSeconds(payload.duration_ms)}。${this.mode === "dual" ? "分别指定 Camera 1 / Camera 2。" : "选择要使用的手机。"}`;
          this.onLog(`发现摄像头：${this.cameras.map((camera) => camera.label).join("、")}`);
        } else {
          this.message = "没有发现摄像头。确认手机已打开 Marker Phone Camera、保持亮屏在同一 Wi‑Fi，更新到 App 1.2 后点击重试。";
          this.onLog("自动发现：同网络没有发现手机摄像头");
        }
      } catch (error) {
        this.cameras = [];
        this.message = `自动发现失败：${error.message}`;
        this.onLog(this.message);
      } finally {
        this.pending = false;
        this.button.disabled = false;
        this.render();
      }
    }

    select(index, slot) {
      const camera = this.cameras[index];
      if (!camera || !this.canSelect(slot)) return;
      this.onSelect(camera, slot, index);
      this.render();
    }

    render() {
      if (!this.button) return;
      this.button.disabled = this.pending;
      this.statusElement.textContent = this.message;
      this.statusElement.classList.toggle("pf-found", !this.pending && this.cameras.length > 0);
      if (this.pending) {
        this.listElement.innerHTML = '<div class="pf-empty"><span class="pf-spinner"></span>正在寻找同网络的手机摄像头…</div>';
        return;
      }
      if (!this.cameras.length) {
        this.listElement.innerHTML = "";
        return;
      }
      const preferred = this.preferredUrls();
      const selectable = this.canSelect(1);
      this.listElement.innerHTML = this.cameras.map((camera, index) => {
        const aliases = camera.aliases || [];
        const assignedSlots = preferred.map((url, slot) => aliases.includes(url) ? slot + 1 : 0).filter(Boolean);
        const role = this.mode === "dual" ? (assignedSlots.includes(1) ? "assigned1" : assignedSlots.includes(2) ? "assigned2" : "") : (assignedSlots.length ? "assigned1" : "");
        const roleBadge = this.mode === "dual"
          ? (assignedSlots.includes(1) ? '<span class="camera-role blue">当前 Camera 1</span>' : assignedSlots.includes(2) ? '<span class="camera-role orange">当前 Camera 2</span>' : "")
          : (assignedSlots.length ? '<span class="camera-role blue">当前选用</span>' : "");
        const stateBadge = camera.legacy
          ? '<span class="camera-state warn">旧版 App</span>'
          : camera.camera_active ? '<span class="camera-state good">摄像头在线</span>' : '<span class="camera-state warn">未在摄像头预览</span>';
        const detail = camera.legacy
          ? `${escapeHtml(camera.host)}:${camera.port} · ${escapeHtml(camera.app_version)} · 安装 1.2 后显示准确型号并支持断流重连`
          : `${escapeHtml(camera.host)}:${camera.port} · App ${escapeHtml(camera.app_version)}${camera.manufacturer ? " · " + escapeHtml(camera.manufacturer) : ""}`;
        let actions = "";
        if (this.mode === "dual") {
          const one = assignedSlots.includes(1), two = assignedSlots.includes(2);
          actions = `<button type="button" data-pf-index="${index}" data-pf-slot="1" class="${one ? "selected" : ""}" ${selectable ? "" : "disabled"}>${one ? "✓ Camera 1" : "设为 Camera 1"}</button>
            <button type="button" data-pf-index="${index}" data-pf-slot="2" class="${two ? "selected" : ""}" ${selectable ? "" : "disabled"}>${two ? "✓ Camera 2" : "设为 Camera 2"}</button>`;
        } else {
          const chosen = assignedSlots.length > 0;
          actions = `<button type="button" data-pf-index="${index}" data-pf-slot="1" class="${chosen ? "selected" : ""}" ${selectable ? "" : "disabled"}>${chosen ? "✓ 已选用" : "使用这台手机"}</button>`;
        }
        return `<article class="discovered-camera ${role}"><div class="camera-title"><strong>${escapeHtml(camera.label)}</strong>${stateBadge}${roleBadge}</div><div class="camera-detail">${detail}</div><div class="camera-actions">${actions}</div></article>`;
      }).join("");
      if (!selectable) {
        const hint = document.createElement("div");
        hint.className = "pf-locked-hint";
        hint.textContent = "摄像头正在使用。关闭摄像头后可以更换手机。";
        this.listElement.appendChild(hint);
      }
    }
  }

  global.PhoneCameraFinder = {create: (options) => new PhoneFinder(options)};
})(window);
