export function parseArucoMap(text) {
  const markers = text.split(/\r?\n/).flatMap(line => {
    const data = line.split("#")[0].trim();
    if (!data) return [];
    const columns = data.split(/\s+/).map(Number);
    const [id, size, x, y, z] = columns;
    if (columns.length !== 8 || !columns.every(Number.isFinite) ||
        !Number.isSafeInteger(id) || id < 0 || size <= 0) {
      throw new Error("Проверьте строки файла. Формат: id size x y z yaw pitch roll.");
    }
    return [{ id, x, y, z }];
  });

  if (markers.length !== 16 || new Set(markers.map(marker => marker.id)).size !== 16) {
    throw new Error("Для поля 4 × 4 нужны ровно 16 уникальных меток.");
  }

  const xs = [...new Set(markers.map(marker => marker.x))].sort((a, b) => a - b);
  const ys = [...new Set(markers.map(marker => marker.y))].sort((a, b) => a - b);
  const evenlySpaced = axis => axis.length === 4 && axis.slice(1).every((value, index) =>
    Math.abs(value - axis[0] - (index + 1) * (axis[1] - axis[0])) < 0.00001
  );
  if (!evenlySpaced(xs) || !evenlySpaced(ys) ||
      markers.some(marker => marker.z !== markers[0].z) ||
      new Set(markers.map(marker => `${marker.x},${marker.y}`)).size !== 16) {
    throw new Error("Поддерживается плоская сетка 4 × 4 с постоянным шагом по каждой оси.");
  }

  markers.sort((a, b) => b.y - a.y || a.x - b.x);
  return {
    ids: markers.map(marker => marker.id),
    origin: [xs[0], ys[0]],
    spacing: [xs[1] - xs[0], ys[1] - ys[0]],
  };
}
