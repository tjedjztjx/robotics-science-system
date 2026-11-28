# Speed sweep of DigitalTwin_MapPark3_SpeedSweep: runs the twin once per drive PWM, batch mode.
# Usage (PowerShell, in this folder):  .\run_sweep.ps1 -ProcessingJava "C:\path\to\processing-java.exe"
param([string]$ProcessingJava = "processing-java")
$sketch = $PSScriptRoot
foreach ($pwm in 50, 60, 80, 100, 120) {
  @("motor_set=mappark_v1", "variant=3b", "trials=trials_speed.csv", "fast=200", "exit=1", "drive_pwm=$pwm") |
    Set-Content -Encoding ascii (Join-Path $sketch "run_config.txt")
  & $ProcessingJava --sketch="$sketch" --run
}
Remove-Item (Join-Path $sketch "run_config.txt")
