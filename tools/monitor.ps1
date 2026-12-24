<#
 monitor.ps1 - XIAO ESP32-S3 serial monitor (Windows PowerShell, no Python needed)
 Double-click monitor.bat -> auto-connect COM9/115200, auto "preview on", live ASCII art + status.
 Stays open (resident) until you close the window, press Ctrl+C, or unplug the device.
 IMPORTANT: when launched by double-click, Windows gives PowerShell a non-console stdin,
 so typing into this window is NOT available. To SEND tuning commands, use sendcmd.bat
 in a SEPARATE window, e.g.:  sendcmd.bat pgain 0.7
 Usage: monitor.bat [port] [baud]    default COM9 115200
#>
param([string]$PortName="COM9", [int]$BaudRate=115200)

$ErrorActionPreference = "Continue"

# Global trap: if anything fatal happens, write it to a log file we can inspect.
trap {
    $msg = "FATAL at line $($_.InvocationInfo.ScriptLineNumber): $($_.Exception.GetType().Name): $($_.Exception.Message)"
    try { $msg | Out-File -FilePath 'H:\WorkSpace\WorkBuddy\esp-pet\monitor_err.log' -Append -Encoding ascii } catch {}
    exit 1
}

$port = $null

function Cleanup {
    try { if ($port -and $port.IsOpen) { $port.Close() } } catch {}
}

try {
    $port = New-Object System.IO.Ports.SerialPort $PortName, $BaudRate, "None", 8, "One"
    $port.ReadTimeout = 50
    $port.WriteTimeout = 1000
    $port.Open()
} catch {
    Write-Host "Cannot open ${PortName} @ $BaudRate : $_" -ForegroundColor Red
    Write-Host "Check: 1) device plugged in  2) correct COM port (Device Manager)  3) port not used by another app (e.g. another monitor window already open)" -ForegroundColor Yellow
    exit 1
}

Write-Host "=== Connected $PortName @ $BaudRate ===" -ForegroundColor Cyan
Write-Host "Live ASCII preview + status below. Window stays open until you close it, Ctrl+C, or unplug." -ForegroundColor Cyan
Write-Host "To SEND tuning commands, use sendcmd.bat in another window (e.g. sendcmd.bat pgain 0.7)." -ForegroundColor Gray
Write-Host "Commands: preview on/off  pgain N  tgain N  gain N  psign  tsign  pan N  tilt N  status  help" -ForegroundColor Gray

# Auto-enable the headless ASCII preview so a double-click shows the picture immediately.
try { Start-Sleep -Milliseconds 300; $port.WriteLine("preview on") } catch {}

# Single-thread blocking read loop: reads the SerialPort stream (NOT the console stdin),
# so it stays resident naturally and there is no background thread writing to the console
# (which crashes PowerShell under a non-interactive host). Exits only when the port closes.
try {
    while ($port.IsOpen) {
        try {
            $data = $port.ReadExisting()
            if ($data.Length -gt 0) {
                [Console]::Out.Write($data)
            } else {
                Start-Sleep -Milliseconds 20
            }
        } catch {
            # transient read error (e.g. device unplugged): break out and exit cleanly
            break
        }
    }
} finally {
    Cleanup
}
