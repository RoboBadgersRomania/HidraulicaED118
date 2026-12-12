# masoara_senzor.ps1 - measure the noise of the UNO distance sensor over USB (debug port).
#
# Usage (Windows PowerShell 5.1 or PowerShell 7):
#   powershell -ExecutionPolicy Bypass -File scripts\masoara_senzor.ps1 -Port COM5
#   powershell -ExecutionPolicy Bypass -File scripts\masoara_senzor.ps1 -Port COM5 -Label sus -OutCsv sus.csv
#
# Reads -Lines debug lines at 115200 baud, takes the first decimal number of each line
# ("Realtime Dist: 55.3 cm" -> 55.3, "d=55.31 adc=560.2" -> 55.31) and prints
# mean, standard deviation, peak-to-peak and the number of valid lines.
# Lines starting with "invalid" (new firmware, out of range) are counted but not used.

param(
    [Parameter(Mandatory = $true)][string]$Port,
    [int]$Baud = 115200,
    [int]$Lines = 300,
    [string]$Label = '',
    [string]$OutCsv = ''
)

$ErrorActionPreference = 'Stop'
$inv = [System.Globalization.CultureInfo]::InvariantCulture
$re = [regex]'-?\d+\.\d+'

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, ([System.IO.Ports.Parity]::None), 8, ([System.IO.Ports.StopBits]::One)
$sp.NewLine = "`n"
$sp.ReadTimeout = 2000
$sp.DtrEnable = $true          # DTR pulse on open resets the UNO (same as the Arduino IDE)

$values = New-Object System.Collections.Generic.List[double]
$invalid = 0
$noNumber = 0
$timeouts = 0

try {
    $sp.Open()
    Start-Sleep -Seconds 3     # opening the port resets the UNO: wait for the bootloader and setup()
    $sp.DiscardInBuffer()      # drop what accumulated while waiting
    [void]$sp.ReadLine()       # the first line may be truncated

    $read = 0
    while ($read -lt $Lines) {
        try {
            $line = $sp.ReadLine().Trim()
        } catch [System.TimeoutException] {
            $timeouts++
            if ($timeouts -ge 5) { throw "No data on $Port after $timeouts timeouts of $($sp.ReadTimeout) ms." }
            continue
        }
        $read++
        if ($line.StartsWith('invalid')) { $invalid++; continue }
        $m = $re.Match($line)
        if (-not $m.Success) { $noNumber++; continue }
        $values.Add([double]::Parse($m.Value, $inv))
    }
}
finally {
    if ($sp.IsOpen) { $sp.Close() }
    $sp.Dispose()
}

$n = $values.Count
if ($n -lt 2) { throw "Only $n valid lines - nothing to compute." }

$mean = ($values | Measure-Object -Average).Average
$sumSq = 0.0
foreach ($v in $values) { $sumSq += ($v - $mean) * ($v - $mean) }
$std = [math]::Sqrt($sumSq / ($n - 1))          # sample standard deviation
$min = ($values | Measure-Object -Minimum).Minimum
$max = ($values | Measure-Object -Maximum).Maximum

$result = [pscustomobject]@{
    Label     = $Label
    Port      = $Port
    Lines     = $Lines
    Valid     = $n
    Invalid   = $invalid
    NoNumber  = $noNumber
    Mean_cm   = [math]::Round($mean, 3)
    Std_cm    = [math]::Round($std, 3)
    P2P_cm    = [math]::Round($max - $min, 3)
    Min_cm    = $min
    Max_cm    = $max
}
$result | Format-List

if ($OutCsv) {
    # raw values, one per line, for later comparison (before / after)
    $values | ForEach-Object { $_.ToString($inv) } | Set-Content -Path $OutCsv -Encoding ascii
    Write-Host "Raw values saved to $OutCsv"
}
