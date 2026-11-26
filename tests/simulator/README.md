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
