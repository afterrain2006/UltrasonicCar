# Application integration tests

Compile the real `app.c` with mocked motor, ultrasonic, OLED and HAL dependencies:

```powershell
New-Item -ItemType Directory -Force tmp/app-tests | Out-Null
$env:TMPDIR = Join-Path $PWD 'tmp/app-tests'
gcc -std=c11 -Wall -Wextra -Werror -save-temps=obj -Itests/app/mocks -ICore/Inc Core/Src/app.c Core/Src/distance_pid.c tests/app/test_app.c -lm -o tmp/app-tests/test_app.exe
./tmp/app-tests/test_app.exe
```

Checks startup stop, PID ramping, target crossing, short/long measurement loss,
stale-result stop, recovery, one consumption per result, failure statistics,
first command timestamp, OLED failure isolation and tick wraparound.
These tests do not validate physical motor or sensor behavior.
