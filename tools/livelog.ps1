param([string]$Out, [int]$Seconds = 180)
# Каждую секунду - новый вид (огибающая / частота / индекс), строки с отметкой времени;
# каждую 4-ю секунду - итог и общее состояние (i), вид при этом не меняется
$p = New-Object System.IO.Ports.SerialPort COM12, 38400
$p.Open()
$p.DiscardInBuffer()
$sw = [Diagnostics.Stopwatch]::StartNew()
$w = New-Object System.IO.StreamWriter($Out, $false)
$views = @('e', 'n', 'k', 'i')
$k = 0
while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
  $v = $views[$k % 4]
  $p.Write($v)
  Start-Sleep -Milliseconds 1000
  $t = [math]::Round($sw.Elapsed.TotalSeconds, 1)
  $txt = $p.ReadExisting()
  foreach ($line in ($txt -split "`n")) {
    $line = $line.Trim()
    if ($line) { $w.WriteLine("$t`t$v`t$line") }
  }
  $k++
}
$p.Write('i'); Start-Sleep -Milliseconds 500
$p.Write('t'); Start-Sleep -Milliseconds 300
$p.Write('e'); Start-Sleep -Milliseconds 300
foreach ($line in ($p.ReadExisting() -split "`n")) { if ($line -match '^#') { $w.WriteLine("end`t-`t" + $line.Trim()) } }
$w.Close()
$p.Close()
"saved"
