# Контрольний запуск ЛР2

Зберіть проєкт `make build`. Для штатного прогону використовуйте кореневу схему. Для контролю кнопки й ADC:

1. Підготуйте окрему папку та скопіюйте в неї `wokwi.toml`, `dial-key.chip.json`, `controls.diagram.json` під іменем `diagram.json`, а також поточні `firmware.elf` і `firmware.hex` із `firmware/build`.
2. Завантажте оригінальний [заголовок Wokwi](https://wokwi.com/api/chips/wokwi-api.h) у папку для збірки генератора. Зберіть `dial-key.chip.c` компілятором WASI SDK і покладіть результат `dial-key.chip.wasm` поруч зі схемою.

   ```sh
   "$WASI_SDK_PATH/bin/clang" --target=wasm32-unknown-wasi -O2 \
     -nostartfiles -Wl,--import-memory -Wl,--export-table -Wl,--no-entry \
     -I . dial-key.chip.c -o dial-key.chip.wasm
   ```

3. Відкрийте папку досліду у VS Code і запустіть Wokwi приблизно на 21 с часу симуляції. `LIVE` покаже три коди ADC та два `KEY`. Станьте на вкладку терміналу та надішліть `X`, якщо потрібно відтворити NACK. Після Stop відкрийте `controls.vcd`.

Початковий тиск у контрольній схемі — 98 000 Па, температура 15 °C. Генератор подає 0, 2,5 і 5 В за шкалою віртуального ADC. Окремі переходи TEST йдуть від 4,801 с, стале натискання від 4,818 с. Друге натискання починається о 7,200 с.

## SealSlope ЛР3

Штатна схема в корені репозиторію відтворює S1 та S2. Для S3 підготуйте окрему папку з `pressure-sequence.diagram.json` під назвою `diagram.json` та зберіть `pressure-sequence.chip.c` тією самою командою WASI, змінивши назву джерела та вихідного WASM. Скопіюйте `pressure-sequence.chip.json`, ELF і `wokwi-blank.hex`. Додайте у конфігурацію:

```toml
[wokwi]
version = 1
firmware = "wokwi-blank.hex"
elf = "firmware.elf"
rfc2217ServerPort = 48793
vcdFile = "native.vcd"

[[chip]]
name = "pressure-sequence"
binary = "pressure-sequence.chip.wasm"
```

Для часового запису S3 додайте `"bufferSize": "5000000"` до атрибутів аналізатора. Підключіть PA3, PA5, PA2, PC13, PA6, PA7 і PA8 відповідно до збереженої схеми в `docs/captures`. Для декодування BMP180 від'єднайте RX і залиште PB8/PB9. Схеми для всіх варіантів є поруч із трасами. Для повтору виберіть локальний вільний порт і WASM із відповідної версії джерела.

Встановіть PySerial в окреме середовище Python. Запустіть збір UART одразу після запуску симуляції, до першого LIVE. Збирач відлічує тривалість від першого LIVE за мітками MCU:

```sh
python3 tools/lab3_stimulus.py rfc2217://127.0.0.1:48793 firmware/build/firmware.elf s3-capture --mode s3 --seconds 334 --pages
```

Після завершення збережіть `native.vcd` у `s3-capture` та виконайте `python3 tools/measure_lab3.py s3-capture`. Якщо використовується запис з архіву, спочатку розпакуйте VCD. Докладні тривалості та умови порівняння є у `docs/baseline-lab4.md`.
