import { rgbHue } from "./mission.mjs";
import { mountCamera } from "./camera.mjs";

const parameters = [["tolerance", "°"], ["area", "%"], ["frames", ""]];
const palette = [
  ["Красный", "#e53935"], ["Оранжевый", "#ef780b"], ["Жёлтый", "#e9c31d"],
  ["Зелёный", "#2c9b50"], ["Синий", "#2675d8"], ["Розовый", "#d62e83"],
];

export function profileForColor(hex) {
  const [red, green, blue] = hex.slice(1).match(/../g).map(channel => parseInt(channel, 16));
  const max = Math.max(red, green, blue);
  const saturation = max ? (max - Math.min(red, green, blue)) / max * 100 : 0;
  const value = max / 255 * 100;
  const dark = value < 18;
  const useHue = !dark && saturation >= 20;
  return {
    hex,
    hue: Math.round(rgbHue(red, green, blue) ?? 0) % 360,
    use_hue: useHue,
    min_saturation: useHue ? Math.max(12, Math.min(42, Math.round(saturation - 28))) : 0,
    max_saturation: dark || useHue ? 100 : 32,
    min_value: dark ? 0 : Math.max(10, Math.round(value - (useHue ? 47 : 27))),
    max_value: useHue ? 100 : Math.min(100, Math.round(value + (dark ? 26 : 28))),
  };
}

export function mountProfile(section, settings, onChange, onApplied) {
  const button = section.querySelector("#apply-profile");
  const status = section.querySelector("#profile-status");
  const swatch = section.querySelector("#profile-swatch");
  const range = section.querySelector("#profile-range");
  const picker = section.querySelector("#target-color");
  const camera = mountCamera(section, selectColor);
  const toleranceHelp = section.querySelector("#tolerance-help");
  const hueHelp = toleranceHelp.textContent;
  const chips = palette.map(([title, hex]) => {
    const chip = document.createElement("button");
    chip.type = "button";
    chip.dataset.color = hex;
    chip.style.setProperty("--swatch", hex);
    chip.textContent = title;
    chip.addEventListener("click", () => selectColor(hex));
    section.querySelector("#target-palette").append(chip);
    return chip;
  });
  const controls = parameters.map(([name, unit]) => ({
    name, unit, input: section.querySelector(`#${name}`), output: section.querySelector(`#${name}-value`),
  }));
  const format = new Intl.NumberFormat("ru", { maximumFractionDigits: 1 });
  let address = null;
  let boardGeneration = 0;
  let draftRevision = 0;
  let draft = null;
  let dirty = false;
  let saving = false;
  let locked = false;
  let message = "Выберите цвет цели.";

  function profile() {
    return draft && {
      ...draft, tolerance: settings.tolerance, area: settings.area, frames: settings.frames,
    };
  }

  function render() {
    camera.configure(locked ? null : address);
    button.disabled = !address || !draft || !dirty || saving || locked;
    status.textContent = message;
    picker.disabled = locked;
    for (const chip of chips) {
      chip.disabled = locked;
      chip.setAttribute("aria-pressed", chip.dataset.color === draft?.hex);
    }
    swatch.hidden = !draft;
    if (draft) swatch.style.backgroundColor = draft.hex;
    range.textContent = draft ?
      (draft.use_hue ? `H ${format.format(draft.hue)}° ± ${format.format(settings.tolerance)}°` :
        `Яркость ${draft.min_value}–${draft.max_value}%`) : "";
    const brightnessOnly = draft?.use_hue === false;
    toleranceHelp.textContent = brightnessOnly ? "Для этого цвета используется яркость. Размер пятна и число кадров можно настроить ниже." : hueHelp;
    for (const { name, unit, input, output } of controls) {
      input.disabled = locked || (name === "tolerance" && brightnessOnly);
      input.value = settings[name];
      output.textContent = `${format.format(input.valueAsNumber)}${unit}`;
      input.style.setProperty("--progress", `${100 * (input.value - input.min) / (input.max - input.min)}%`);
    }
  }

  function setDraft(next) {
    draft = next;
    if (draft) {
      picker.value = draft.hex;
      if (draft.tolerance !== undefined) settings.tolerance = draft.tolerance;
      if (draft.area !== undefined) settings.area = draft.area;
      if (draft.frames !== undefined) settings.frames = draft.frames;
    }
    onChange();
  }

  function selectColor(hex) {
    if (locked) return;
    draftRevision += 1;
    setDraft(profileForColor(hex));
    dirty = true;
    message = "Нажмите «Применить», чтобы ведущий искал этот цвет.";
    render();
  }

  picker.addEventListener("input", () => selectColor(picker.value));

  async function request(ip, action, settings) {
    const response = await fetch("/api/detector", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ ip, action, profile: settings }),
      signal: AbortSignal.timeout(24000),
    });
    if (response.status === 404) throw new Error("Перезапустите локальный сервер, чтобы сохранять диапазон на борту.");
    const result = await response.json();
    if (!response.ok) throw new Error(result.message || "Борт не ответил.");
    return result.profile;
  }

  for (const { name, input } of controls) {
    if (name === "tolerance") settings[name] = Math.max(1, settings[name]);
    input.addEventListener("input", () => {
      settings[name] = input.valueAsNumber;
      draftRevision += 1;
      if (draft) {
        dirty = true;
        message = "Диапазон изменён. Нажмите «Применить», чтобы сохранить на борту.";
      }
      onChange();
      render();
    });
  }

  button.addEventListener("click", async () => {
    if (button.disabled) return;
    const generation = boardGeneration;
    const revision = draftRevision;
    const pending = profile();
    saving = true;
    message = "Сохраняю диапазон на борту…";
    render();
    try {
      const confirmed = await request(address, "save", pending);
      if (generation !== boardGeneration) return;
      if (revision === draftRevision) {
        setDraft(confirmed);
        dirty = false;
        message = "Диапазон сохранён на ведущем борту.";
      } else {
        message = "На борту сохранён предыдущий диапазон. Примените новые изменения.";
      }
    } catch (error) {
      if (generation === boardGeneration) message = error.message;
      return;
    } finally {
      if (generation === boardGeneration) {
        saving = false;
        render();
      }
    }
    if (generation === boardGeneration) {
      try {
        await onApplied(address);
      } catch (error) {
        if (generation === boardGeneration) {
          message = `Цвет сохранён. ${error.message}`;
          render();
        }
      }
    }
  });

  render();
  return {
    setLocked(value) {
      if (locked === value) return;
      locked = value;
      render();
    },
    async configure(ip) {
      if (ip === address) return;
      address = ip;
      const generation = ++boardGeneration;
      const revision = ++draftRevision;
      saving = false;
      dirty = false;
      setDraft(null);
      message = ip ? "Читаю сохранённый диапазон с борта…" : "Выберите физический ведущий дрон.";
      render();
      if (!ip) return;
      try {
        const confirmed = await request(ip, "load");
        if (generation !== boardGeneration || revision !== draftRevision) return;
        setDraft(confirmed);
        message = confirmed ? "Загружен цвет с ведущего борта." : "Выберите цвет цели.";
      } catch (error) {
        if (generation !== boardGeneration || revision !== draftRevision) return;
        message = error.message;
      }
      render();
    },
  };
}
