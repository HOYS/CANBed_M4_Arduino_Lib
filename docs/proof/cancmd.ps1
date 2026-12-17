# Send commands to the can_timing_probe sketch and print the replies.
# Usage: powershell -File cancmd.ps1 "n 500000" "f 500000 2000000"
# The serial port is COM5 unless the CANBED_PORT environment variable says otherwise.
param([Parameter(ValueFromRemainingArguments = $true)][string[]]$Commands)
$port = if ($env:CANBED_PORT) { $env:CANBED_PORT } else { 'COM5' }
$p = New-Object System.IO.Ports.SerialPort $port, 115200
$p.DtrEnable = $true
$p.NewLine = "`n"
$p.ReadTimeout = 30000
$p.Open()
Start-Sleep -Milliseconds 300
$null = $p.ReadExisting()
foreach ($c in $Commands) {
    $p.WriteLine($c)
    while ($true) {
        try { $l = $p.ReadLine().TrimEnd() } catch { Write-Output '(timeout)'; break }
        Write-Output $l
        if ($l -eq 'done') { break }
    }
}
$p.Close()
