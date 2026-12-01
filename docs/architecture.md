# Шари прошивки SealSlope

```mermaid
flowchart LR
  Core[Core та ініціалізація STM32] --> App[App: опитування і фільтрація]
  App --> Devices[Devices: BMP180]
  App --> Platform[Platform: адаптер плати]
  Devices --> Bus[I²C контракт: читання та запис]
  Platform -. реалізує .-> Bus
  Platform --> HAL[STM32 HAL та CMSIS]
```

`Devices/bmp180.c` знає формат регістрів і алгоритм компенсації, а транзакції отримує через `Bmp180Bus`. `App/pressure_cycle.c` відокремлює час конверсії від роботи з шиною. Між командами і читанням повертає керування циклу, щоб ADC та кнопка продовжували опитування. `App/inputs.c` має антибрязкіт і обчислення межі, які не залежать від плати. `Platform` відповідає за піни, HAL, UART і реалізацію I²C. Власний код живе поза файлами генератора. Точка входу в `main.c` викликає `sensor_check_run()` у секції USER CODE.

Перевірка `make check-layers` забороняє HAL-заголовки в App/Devices та посилання Devices на функції плати або верхніх шарів. `make test sanitize` перевіряє компенсацію, регістрову послідовність, помилки, часову машину й органи керування. Для власних ARM-файлів збірка вмикає `-Wall -Wextra`. GitHub Actions запускає ці перевірки та Docker-збірку на pull request.

Спільні залежності — STM32CubeC0/CMSIS зі SP-Boilerplate та STM32C0 HAL 1.0.1. Версія HAL і додані ADC-файли зафіксовані в README. Бізнес-логіка й тестові дані розроблені для SealSlope.
