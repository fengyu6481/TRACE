param([string]$FlagPath)
Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
public static class TraceAwake1115 {
  [DllImport("kernel32.dll")] public static extern uint SetThreadExecutionState(uint flags);
}
'@
$taskAwake = [uint32]::Parse('80000003', [Globalization.NumberStyles]::HexNumber)
$taskContinuous = [uint32]::Parse('80000000', [Globalization.NumberStyles]::HexNumber)
try {
    [void][TraceAwake1115]::SetThreadExecutionState($taskAwake)
    while (Test-Path -LiteralPath $FlagPath) { Start-Sleep -Seconds 10 }
} finally {
    [void][TraceAwake1115]::SetThreadExecutionState($taskContinuous)
}
