# Distance PID tests

```powershell
New-Item -ItemType Directory -Force tmp/pid-tests | Out-Null
$env:TMPDIR = Join-Path $PWD 'tmp/pid-tests'
gcc -std=c11 -Wall -Wextra -Werror -save-temps=obj -ICore/Inc Core/Src/distance_pid.c tests/pid/test_distance_pid.c -lm -o tmp/pid-tests/test_distance_pid.exe
./tmp/pid-tests/test_distance_pid.exe
```

Tests control sign, saturation, integral anti-windup, output slew, stopping band,
filter/derivative behavior, target crossing, stale history and tick wraparound.
These are numerical tests, not a validated vehicle dynamics model.
