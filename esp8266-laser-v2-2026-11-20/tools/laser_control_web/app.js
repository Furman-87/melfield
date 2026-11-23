"use strict";

(function () {
  const BUSY_PHASES = ["connecting", "starting", "pulsing", "stopping"];
  const INITIAL_STATE = Object.freeze({ connected: false, phase: "disconnected", mode: "unknown", port: null });

  function pulseSnapshot(settings, requestId) {
    if (!Number.isInteger(settings.power) || settings.power < 0 || settings.power > 100) {
      throw new Error("PWM должен быть целым числом от 0 до 100%.");
    }
    if (!Number.isInteger(settings.duration_ms) || settings.duration_ms < 20 || settings.duration_ms > 10000) {
      throw new Error("Длительность должна быть целым числом от 20 до 10000 мс.");
    }
    if (settings.ready !== true) throw new Error("Подтвердите закрытый кожух и готовность фокуса.");
    return Object.freeze({ power: settings.power, duration_ms: settings.duration_ms, ready: true, request_id: requestId });
  }

  function createApiClient({ fetch: fetchFn, token }) {
    async function request(path, method, payload) {
      const options = { method, credentials: "same-origin", cache: "no-store" };
      const postOptions = method === "POST"
        ? { ...options, headers: { "Content-Type": "application/json", "X-Laser-Token": token }, body: JSON.stringify(payload) }
        : options;
      let response;
      try { response = await fetchFn(path, postOptions); }
      catch { throw new Error("Нет связи с локальным контроллером. Проверьте его состояние."); }
      let result;
      try { result = await response.json(); }
      catch { throw new Error("Контроллер вернул неожиданный ответ."); }
      if (!response.ok || result.ok === false) {
        throw new Error(typeof result.error === "string" ? result.error : "Контроллер отклонил запрос.");
      }
      return result;
    }
    return Object.freeze({ get: path => request(path, "GET"), post: (path, payload) => request(path, "POST", payload) });
  }

  function createController(api, { onChange = () => {}, onError = () => {}, uuid = () => crypto.randomUUID() } = {}) {
    let state = INITIAL_STATE;
    let pending = [];
    let revision = 0;
    const snapshot = () => Object.freeze({ state, busy: pending.length > 0 || BUSY_PHASES.includes(state.phase) });
    const emit = () => onChange(snapshot());

    async function refresh() {
      const observedRevision = revision;
      try {
        const result = await api.get("/api/state");
        if (observedRevision === revision) { state = Object.freeze({ ...result }); emit(); }
      } catch (error) {
        if (observedRevision === revision) {
          state = Object.freeze({ ...state, connected: false, phase: "fault", message: error.message });
          emit();
          onError(error.message);
        }
      }
    }

    async function action(path, payload) {
      const actionRevision = ++revision;
      pending = [...pending, actionRevision];
      emit();
      try {
        const result = await api.post(path, payload);
        if (actionRevision === revision) {
          if (result.state) state = Object.freeze({ ...result.state });
          revision += 1;
        }
        return result;
      } catch (error) {
        if (actionRevision === revision) revision += 1;
        onError(error.message);
        throw error;
      } finally {
        pending = pending.filter(item => item !== actionRevision);
        emit();
      }
    }

    async function pulse(settings) {
      if (settings.power === 0) return action("/api/stop", {});
      if (snapshot().busy || !state.connected || state.phase !== "idle") {
        throw new Error("Дождитесь состояния «Готов» перед новым импульсом.");
      }
      return action("/api/pulse", pulseSnapshot(settings, uuid()));
    }

    async function connect(port, confirmed) {
      if (confirmed !== true) throw new Error("Подтвердите, что питание лазера 24 В выключено.");
      if (snapshot().busy || state.connected) throw new Error("Подключение сейчас недоступно.");
      if (typeof port !== "string" || !port.trim()) throw new Error("Выберите порт.");
      return action("/api/connect", { port, power_off_confirmed: true });
    }

    async function disconnect(confirmed) {
      if (confirmed !== true) throw new Error("Подтвердите, что питание лазера 24 В выключено.");
      if (snapshot().busy || (!state.connected && state.phase !== "fault")) throw new Error("Отключение сейчас недоступно.");
      return action("/api/disconnect", { power_off_confirmed: true });
    }

    return Object.freeze({ snapshot, refresh, pulse, connect, disconnect, stop: () => action("/api/stop", {}) });
  }

  function startPage() {
    const element = id => document.getElementById(id);
    const power = element("power");
    const duration = element("duration");
    const ready = element("ready");
    const off = element("power-off");
    const port = element("port");
    const pulseButton = element("pulse");
    const api = createApiClient({ fetch: window.fetch.bind(window), token: document.querySelector('meta[name="laser-session-token"]').content });
    const phases = Object.freeze({ disconnected: "Отключён", connecting: "Подключение…", idle: "Готов", starting: "Запуск импульса…", pulsing: "Импульс активен", stopping: "Остановка…", fault: "Ошибка" });
    const showError = message => {
      element("error").textContent = message;
      element("error").hidden = false;
    };
    const controller = createController(api, { onChange: render, onError: showError });

    function render({ state, busy }) {
      const zeroPower = Number(power.value) === 0;
      element("phase").textContent = phases[state.phase] || "Статус неизвестен";
      element("status").dataset.phase = state.phase;
      element("state-message").textContent = state.message || "";
      element("connected-port").textContent = state.connected ? (state.port || "Подключён") : "Нет подключения";
      if (state.connected && state.port) port.value = state.port;
      const simulation = state.mode === "simulation";
      element("simulation").hidden = !simulation;
      element("mode").textContent = simulation ? "СИМУЛЯЦИЯ" : state.mode === "hardware" ? "ОБОРУДОВАНИЕ" : "ОЖИДАНИЕ СВЯЗИ";
      element("mode").dataset.mode = state.mode;
      port.disabled = busy || state.connected;
      off.disabled = busy;
      element("refresh-ports").disabled = busy || state.connected;
      element("connect").disabled = busy || state.connected || !off.checked || !port.value;
      element("disconnect").disabled = busy || (!state.connected && state.phase !== "fault") || !off.checked;
      power.disabled = busy;
      duration.disabled = busy;
      ready.disabled = busy || zeroPower;
      pulseButton.disabled = busy || (!zeroPower && (!state.connected || state.phase !== "idle" || !ready.checked));
      pulseButton.textContent = zeroPower ? "Остановить · PWM 0%" : "Дать один импульс";
      pulseButton.classList.toggle("zero-power", zeroPower);
      element("power-value").textContent = `${power.value}%`;
      element("duration-value").textContent = `${duration.value} мс`;
      renderPulse(state.pulse, state.phase);
      renderResult(state.last_result);
    }

    function renderPulse(pulse, phase) {
      const active = ["starting", "pulsing", "stopping"].includes(phase) && pulse && Number.isInteger(pulse.power) && Number.isInteger(pulse.duration_ms);
      element("active-pulse").hidden = !active;
      element("active-pulse").textContent = active ? `Текущий импульс: PWM ${pulse.power}% · ${pulse.duration_ms} мс` : "";
    }

    function renderResult(result) {
      const box = element("last-result");
      if (!result) { box.textContent = "Импульсов ещё не было"; return; }
      const translate = message => {
        if (typeof message !== "string") return "Результат получен";
        if (/\bDONE\b/.test(message)) return "Импульс завершён — выход выключен";
        if (/\bSTOPPED\b/.test(message)) return "Остановка подтверждена";
        if (/\bSTATUS\b/.test(message)) return "Контроллер подключён — выход выключен";
        return "Результат получен";
      };
      if (typeof result === "string") { box.textContent = translate(result); return; }
      const labels = { completed: "Завершён", stopped: "Остановлен", failed: "Ошибка", interrupted: "Прерван" };
      const parts = [labels[result.status] || translate(result.message)];
      if (Number.isInteger(result.power)) parts.push(`PWM ${result.power}%`);
      if (Number.isInteger(result.duration_ms)) parts.push(`${result.duration_ms} мс`);
      box.textContent = parts.join(" · ");
    }

    async function loadPorts() {
      try {
        const result = await api.get("/api/ports");
        const entries = Array.isArray(result.ports) ? result.ports : [];
        const previous = port.value;
        const options = entries.map(entry => {
          const value = typeof entry === "string" ? entry : entry.device || entry.port;
          if (typeof value !== "string") return null;
          const option = document.createElement("option");
          option.value = value;
          option.textContent = value === "SIMULATOR" ? "SIMULATOR — симуляция" : value + (entry.description ? ` — ${entry.description}` : "");
          return option;
        }).filter(Boolean);
        if (!options.length) {
          const option = document.createElement("option");
          option.value = "";
          option.textContent = "Порты не найдены";
          options.push(option);
        }
        port.replaceChildren(...options);
        if (options.some(option => option.value === previous)) port.value = previous;
        render(controller.snapshot());
      } catch (error) { showError(error.message); }
    }

    async function run(operation) {
      element("error").hidden = true;
      try { await operation(); }
      catch (error) { showError(error.message); }
    }

    power.addEventListener("input", () => render(controller.snapshot()));
    duration.addEventListener("input", () => render(controller.snapshot()));
    ready.addEventListener("change", () => render(controller.snapshot()));
    off.addEventListener("change", () => render(controller.snapshot()));
    port.addEventListener("change", () => render(controller.snapshot()));
    element("refresh-ports").addEventListener("click", loadPorts);
    element("connect").addEventListener("click", () => run(async () => {
      await controller.connect(port.value, off.checked);
      off.checked = false;
      render(controller.snapshot());
    }));
    element("disconnect").addEventListener("click", () => run(async () => {
      await controller.disconnect(off.checked);
      off.checked = false;
      ready.checked = false;
      render(controller.snapshot());
    }));
    pulseButton.addEventListener("click", () => run(() => {
      const settings = { power: Number(power.value), duration_ms: Number(duration.value), ready: ready.checked };
      ready.checked = false;
      return controller.pulse(settings);
    }));
    element("stop").addEventListener("click", () => run(() => {
      ready.checked = false;
      return controller.stop();
    }));
    render(controller.snapshot());
    loadPorts();
    async function poll() {
      await controller.refresh();
      window.setTimeout(poll, 250);
    }
    poll();
  }

  if (typeof module !== "undefined" && module.exports) {
    module.exports = { createApiClient, createController, pulseSnapshot };
  }
  if (typeof document !== "undefined") startPage();
}());
