# Motor control regression test

Compile the actual motor driver against mocked compare registers:

```powershell
New-Item -ItemType Directory -Force tmp/motor-tests | Out-Null
gcc -std=c11 -Wall -Wextra -Werror -Itests/motor/mocks -ICore/Inc Core/Src/motor.c tests/motor/test_motor.c -o tmp/motor-tests/test_motor.exe
./tmp/motor-tests/test_motor.exe
```

The test checks that speed percentages follow the actual ARR register at three
different periods, four PWM channels start at zero, direction changes clear
the opposite input, inputs are clamped, and stopping clears all compare values.
It does not validate physical GPIO levels or motor-driver outputs.
