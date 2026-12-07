# SealSlope

Навчальний стенд для оцінювання спаду тиску в камері. Плата NUCLEO-C031C6, STM32 HAL. Автор — Гарбузюк Максим Вікторович, ІО-36.

## Збірка і запуск

1. Ініціалізуйте залежність командою `git submodule update --init`. Виконайте `make build` із кореня репозиторію з працюючим Docker і Python 3. Ціль збирає QP/C на FreeRTOS. Результати ELF, HEX, BIN та HEX із порожніми сторінками модельного журналу зберігаються у `firmware/build-qp-1000-0-0-2`.
2. Відкрийте корінь у VS Code з Wokwi. Виконайте **Wokwi: Start Simulator**. Після успішного `SENSOR … ready=1` натисніть TEST або надішліть `START`.
3. `STATUS` показує стан і межу, `CANCEL` скасовує сеанс, `DUMP` експортує до 32 записів. Після Stop VCD зберігається в `wokwi.vcd`.

Конфігурацію CubeMX збережено у `firmware/firmware.ioc`. [Вимоги](docs/PRD.md), [компоненти](docs/hardware-components.md), [план](docs/lab-plan.md).

Стартові файли SP-Boilerplate містять HAL/CMSIS, startup, linker script і налаштування Nucleo. Ліцензії знаходяться в `LICENSE` та `firmware/Drivers`. ADC-модуль додано з [STM32C0 HAL v1.0.1](https://github.com/STMicroelectronics/stm32c0xx-hal-driver/tree/24999b605d0b9da3e4675c4c884036ae724bb59f).

## Перевірки

[Задачі та сценарії ЛР3](docs/tasks.md) · [Базова лінія](docs/baseline-lab4.md). Команда `make test sanitize` запускає хостові тести. [Розводка](docs/pinout.md), [шари](docs/architecture.md), [записи](docs/captures/lab2.md), [контрольна схема](tests/simulator/README.md).

[Звіт ЛР3 і файли вимірювань](docs/lab3-report.md)

[Звіт і випробування ЛР4](docs/lab4-report.md) · [Архітектура FreeRTOS](docs/rtos-design.md)

[Звіт і випробування ЛР5](docs/lab5-report.md) · [Активні об’єкти QP/C](docs/qp-design.md)
