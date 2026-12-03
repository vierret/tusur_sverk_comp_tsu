# tusur_sverk_comp_tsu
Code Space for TUSUR competition w/ sverk obrik ros2

## Стенд «Змейка»

Стенд читает ArUco и цветные квадраты с кадра, моделирует миссию трёх дронов и показывает телеметрию в браузере. Стенд использует синтетическое поле и дискретную модель полёта.

### Запуск

Из корня репозитория с Python 3.10 или новее:

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt

python -m snake board /tmp/field.png
python -m snake observe /tmp/field.png
python -m snake simulate --marker 42 --colors red yellow --jsonl /tmp/mission.jsonl
python -m snake serve --marker 6 --colors yellow blue
```

Веб-монитор доступен по адресу <http://127.0.0.1:8765>. Отсчёт начинается при запуске сервера, последняя телеметрия остаётся видимой до его остановки. Ключ `--speed` меняет скорость воспроизведения.

Команда `board` показывает три доступных цвета. Команды `simulate` и `serve` принимают два разных цвета на запуск. Угловой ID выбирает фигуру. Конкретная раскладка меток, словарь, масштаб, стоянки и маршруты задаются в [конфигурации стенда](configs/demo.json). Для другого файла передайте `--field ПУТЬ` перед подкомандой.

```sh
python -m unittest discover -s tests -p 'test_snake*.py'
```

[Архитектура решения и подключение оборудования](docs/architecture.md)
