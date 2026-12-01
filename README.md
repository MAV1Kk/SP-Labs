# SealSlope

Навчальний стенд для оцінювання спаду тиску в камері. Плата NUCLEO-C031C6, STM32 HAL. Автор — Гарбузюк Максим Вікторович, ІО-36.

## Збірка та стенд ЛР2

1. Запустіть Docker і виконайте `make build` із кореня репозиторію. Результати — `firmware/build/firmware.elf`, `firmware.hex` та `firmware.bin`.
2. Відкрийте корінь репозиторію у VS Code з Wokwi. Виконайте **Wokwi: Start Simulator**. Після зміни прошивки перезапустіть симуляцію, щоб завантажити оновлений HEX.
3. UART Logger (USART2, 115200 8N1) показує `SELF`, виміри `BMP` і стан `LIVE`. TEST перемикає PA5 після антибрязкоту. Команда `X` перевіряє помилкову адресу 0x76. Після Stop захоплення зберігається в `wokwi.vcd`.

Конфігурацію CubeMX збережено у `firmware/firmware.ioc`. [Вимоги](docs/PRD.md), [компоненти](docs/hardware-components.md), [план](docs/lab-plan.md).

Стартові файли SP-Boilerplate містять HAL/CMSIS, startup, linker script і налаштування Nucleo. Ліцензії знаходяться в `LICENSE` та `firmware/Drivers`. ADC-модуль додано з [STM32C0 HAL v1.0.1](https://github.com/STMicroelectronics/stm32c0xx-hal-driver/tree/24999b605d0b9da3e4675c4c884036ae724bb59f).

## Перевірки

Команда `make test sanitize` запускає хостові тести. [Розводка](docs/pinout.md), [шари](docs/architecture.md), [записи](docs/captures/lab2.md), [контрольна схема](tests/simulator/README.md).
