"""Validation and atomic storage of the leading drone's detection profile."""

import json
import math
import os
from pathlib import Path
import re
import sys
import tempfile

PROFILE_PATH = Path.home() / ".config/obrik-snake/detector.json"


def validate_profile(profile):
    if not isinstance(profile, dict):
        raise ValueError("Сначала выберите цвет в палитре или на кадре камеры.")

    def number(key, low, high, default=None):
        value = profile.get(key, default)
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"Недопустимый параметр детекции: {key}")
        return value

    color = profile.get("hex")
    frames = profile.get("frames")
    if not isinstance(color, str) or not re.fullmatch(r"#[a-fA-F0-9]{6}", color):
        raise ValueError("Некорректный образец цвета.")
    if type(frames) is not int or not 1 <= frames <= 8:
        raise ValueError("Число кадров должно быть от 1 до 8.")
    validated = {
        "hex": color.lower(),
        "hue": number("hue", 0, 360) % 360,
        "tolerance": number("tolerance", 1, 60),
        "min_saturation": number("min_saturation", 0, 100),
        "max_saturation": number("max_saturation", 0, 100, 100),
        "min_value": number("min_value", 0, 100),
        "max_value": number("max_value", 0, 100, 100),
        "area": number("area", 0.1, 60),
        "frames": frames,
    }
    use_hue = profile.get("use_hue", True)
    if type(use_hue) is not bool:
        raise ValueError("Некорректный режим диапазона HSV.")
    if validated["min_saturation"] > validated["max_saturation"] or validated["min_value"] > validated["max_value"]:
        raise ValueError("Нижняя граница HSV должна быть меньше верхней.")
    return {**validated, "use_hue": use_hue}


def load_profile():
    try:
        with PROFILE_PATH.open(encoding="utf-8") as file:
            return validate_profile(json.load(file))
    except FileNotFoundError:
        return None


def save_profile(profile):
    profile = validate_profile(profile)
    directory = PROFILE_PATH.parent
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    file_path = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=directory, delete=False) as file:
            file_path = Path(file.name)
            json.dump(profile, file, indent=2)
            file.write("\n")
        file_path.replace(PROFILE_PATH)
    finally:
        if file_path is not None:
            file_path.unlink(missing_ok=True)
    return profile


if __name__ == "__main__":
    try:
        request = json.loads(sys.stdin.readline())
        profile = save_profile(request["profile"]) if request["action"] == "save" else load_profile()
        print(json.dumps({"profile": profile}))
    except (OSError, ValueError, KeyError) as error:
        print(json.dumps({"error": str(error)}))
        sys.exit(1)
