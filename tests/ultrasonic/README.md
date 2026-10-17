# Ultrasonic capture regression tests

These host tests compile the real `Core/Src/ultrasonic.c` against a small HAL
register model. They exercise dual pending captures, overcapture, incomplete
echoes, timeout races, counter/tick wraparound, and measurement lifecycle guards.
They do not simulate acoustic reflection, electrical noise, or real timer timing.

Run from the repository root in PowerShell with a native GCC on PATH:

```powershell
New-Item -ItemType Directory -Force tmp/ultrasonic-tests | Out-Null
gcc -std=c11 -Wall -Wextra -Werror -Itests/ultrasonic/mocks -ICore/Inc Core/Src/ultrasonic.c tests/ultrasonic/test_ultrasonic.c -o tmp/ultrasonic-tests/test_ultrasonic.exe
./tmp/ultrasonic-tests/test_ultrasonic.exe
```

Hardware requirements: ARR 0xFFFFFFFF, CH2 direct TI2/rising,
CH1 indirect TI2/falling, TIM2 IRQ enabled. `Ultrasonic_Init()` derives the
prescaler from the APB1 clock (including the timer clock doubling when APB1 is
divided), then reinitializes the time base at 1 MHz. At 170 MHz this is PSC 169;
at 16 MHz it is PSC 15. CubeMX's generated prescaler is overridden at runtime.
Only CH1
interrupts are armed by the driver. ECHO connects to PA1; no second ECHO wire
is needed. The driver keeps the counter free-running and gates both capture
channels between measurements.

On the board, check a TRIG high pulse of at least 10 us and use fixed targets at
10/20/30/50 cm. Distance is pulse width in microseconds divided by 58.3;
a 1166 us echo should produce 20 cm. With ECHO disconnected, a measurement
should finish as invalid after 40 ms and allow another trigger after 60 ms.
