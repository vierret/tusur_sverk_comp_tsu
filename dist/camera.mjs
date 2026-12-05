function sampleColor(context, x, y) {
  const { width, height } = context.canvas;
  const left = Math.max(0, x - 4);
  const top = Math.max(0, y - 4);
  const right = Math.min(width, x + 5);
  const bottom = Math.min(height, y + 5);
  const { data } = context.getImageData(left, top, right - left, bottom - top);
  const channels = [[], [], []];
  for (let index = 0; index < data.length; index += 4) {
    channels.forEach((values, channel) => values.push(data[index + channel]));
  }
  return "#" + channels.map(values => {
    values.sort((a, b) => a - b);
    return values[Math.floor(values.length / 2)].toString(16).padStart(2, "0");
  }).join("");
}

export function mountCamera(section, onColor) {
  const toggle = section.querySelector("#camera-toggle");
  const sample = section.querySelector("#camera-sample");
  const status = section.querySelector("#camera-status");
  const canvas = section.querySelector("#camera-frame");
  const context = canvas.getContext("2d");
  let address = null;
  let preview = null;
  let timer;

  function stop(message) {
    preview?.abort();
    preview = null;
    clearTimeout(timer);
    sample.hidden = true;
    toggle.textContent = "Включить камеру ведущего";
    status.textContent = message;
  }

  async function refresh(ip, session) {
    try {
      const response = await fetch("/api/camera", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ ip }),
        signal: AbortSignal.any([session.signal, AbortSignal.timeout(6000)]),
      });
      if (response.status === 404) throw new Error("Перезапустите локальный сервер, чтобы включить камеру.");
      if (!response.ok) {
        const result = await response.json();
        throw new Error(result.message || "Не удалось получить кадр с камеры.");
      }
      const frame = await createImageBitmap(await response.blob());
      try {
        if (session !== preview) return;
        if (canvas.width !== frame.width || canvas.height !== frame.height) {
          canvas.width = frame.width;
          canvas.height = frame.height;
        }
        context.drawImage(frame, 0, 0);
        if (sample.hidden) {
          sample.hidden = false;
          status.textContent = "Кликните по однотонному участку цели. С клавиатуры выбирается центр кадра.";
        }
      } finally {
        frame.close();
      }
      timer = setTimeout(() => refresh(ip, session), 500);
    } catch (error) {
      if (session !== preview) return;
      stop(error.name === "TimeoutError" ? "Камера не успела прислать кадр." : error.message);
    }
  }

  toggle.addEventListener("click", () => {
    if (preview) {
      stop("Предпросмотр выключен.");
      return;
    }
    if (!address || !context) return;
    preview = new AbortController();
    toggle.textContent = "Выключить камеру";
    status.textContent = "Жду кадр с ведущего…";
    refresh(address, preview);
  });

  sample.addEventListener("click", event => {
    if (!preview || sample.hidden) return;
    const rect = canvas.getBoundingClientRect();
    const axis = (position, start, size, pixels) =>
      Math.max(0, Math.min(pixels - 1, Math.floor((position - start) / size * pixels)));
    const x = event.detail ? axis(event.clientX, rect.left, rect.width, canvas.width) : canvas.width >> 1;
    const y = event.detail ? axis(event.clientY, rect.top, rect.height, canvas.height) : canvas.height >> 1;
    onColor(sampleColor(context, x, y));
  });

  return {
    configure(ip) {
      if (ip === address) return;
      address = ip;
      stop(ip ? "Включите камеру, чтобы выбрать цвет с кадра." : "Камера недоступна в текущем режиме.");
      toggle.disabled = !ip || !context;
    },
  };
}
