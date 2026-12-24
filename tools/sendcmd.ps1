# sendcmd.ps1 - send one serial command and show device response (no Python needed)
# Usage: sendcmd.bat <command>    e.g. sendcmd.bat pgain 0.7
param([Parameter(ValueFromRemainingArguments=$true)]$CmdArgs)
$Cmd = ($CmdArgs -join " ").Trim()
$PortName = "COM9"; $Baud = 115200
if (!$Cmd) {
    Write-Host "Usage: sendcmd.bat <command>    e.g. sendcmd.bat pgain 0.7" -ForegroundColor Yellow
    exit 1
}
try {
    $p = New-Object System.IO.Ports.SerialPort $PortName, $Baud, "None", 8, "One"
    $p.ReadTimeout = 1000
    $p.Open()
    Write-Host "Sending: $Cmd" -ForegroundColor Cyan
    $p.WriteLine($Cmd)
    Start-Sleep -Milliseconds 700
    try { $r = $p.ReadExisting(); if ($r) { [Console]::Out.Write($r) } } catch {}
    $p.Close()
} catch {
    Write-Host "Send failed: $_" -ForegroundColor Red
}
