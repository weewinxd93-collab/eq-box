# eqbox-watcher.ps1 — เปิดหน้ามิกเซอร์ EQ Box เองเมื่อคอมเชื่อมบลูทูธกับ "EQ-Box"
#
# - เสิร์ฟ eq-mixer.html (ไฟล์ข้าง ๆ สคริปต์นี้) ที่ http://localhost:8770/ เฉพาะเครื่องนี้
#   (ใช้ localhost แทน file:// เพื่อให้ Edge จำสิทธิ์พอร์ตไว้ หน้าเว็บจึงเชื่อมกล่องเองได้ครั้งต่อไป)
# - เช็กทุก 2 วินาทีว่าลำโพง "EQ-Box" ของ Windows เปลี่ยนเป็นใช้งานได้หรือยัง
#   ถ้าเพิ่งเชื่อม และยังไม่มีหน้าต่างมิกเซอร์เปิดอยู่ จะเปิด Edge แบบหน้าต่างแอป
# ถอนการติดตั้ง: ลบทางลัด "EQ Box watcher" ในโฟลเดอร์ Startup แล้วลบโฟลเดอร์นี้

$ErrorActionPreference = 'Continue'
$dir  = Split-Path -Parent $MyInvocation.MyCommand.Path
$page = Join-Path $dir 'eq-mixer.html'
$port = 8770
$url  = "http://localhost:$port/"
$name = 'EQ-Box'

# ทำงานได้ทีละตัว
$created = $false
$mutex = New-Object System.Threading.Mutex($true, 'Local\EQBoxWatcher', [ref]$created)
if (-not $created) { exit }

$http = New-Object System.Net.HttpListener
$http.Prefixes.Add($url)
$http.Start()
$pending = $http.GetContextAsync()

$renderKey = 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\MMDevices\Audio\Render'
function Get-EqBoxActive {
  foreach ($k in Get-ChildItem $renderKey -ErrorAction SilentlyContinue) {
    $p = Get-ItemProperty -Path "$($k.PSPath)\Properties" -ErrorAction SilentlyContinue
    if (-not $p) { continue }
    $label = "$($p.'{a45c254e-df1c-4efd-8020-67d146a850e0},2') $($p.'{b3f8fa53-0004-438e-9003-51a46e139bfc},6')"
    if ($label -like "*$name*") {
      if ((Get-ItemProperty $k.PSPath -ErrorAction SilentlyContinue).DeviceState -eq 1) { return $true }
    }
  }
  return $false
}

function Open-Mixer {
  $open = Get-Process msedge -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowTitle -like 'EQ Box Mixer*' }
  if ($open) { return }
  $edge = @("${env:ProgramFiles(x86)}\Microsoft\Edge\Application\msedge.exe", "$env:ProgramFiles\Microsoft\Edge\Application\msedge.exe") |
          Where-Object { Test-Path $_ } | Select-Object -First 1
  if ($edge) { Start-Process $edge "--app=$url" } else { Start-Process $url }
}

$was = Get-EqBoxActive          # ตอนเริ่มถ้าเชื่อมอยู่แล้วไม่เด้ง (เด้งเฉพาะตอนเพิ่งเชื่อม)
$nextCheck = [DateTime]::Now
while ($true) {
  if ($pending.Wait(250)) {
    $ctx = $pending.Result
    $pending = $http.GetContextAsync()
    try {
      $bytes = [System.IO.File]::ReadAllBytes($page)
      $ctx.Response.ContentType = 'text/html; charset=utf-8'
      $ctx.Response.Headers.Add('Cache-Control', 'no-store')
      $ctx.Response.ContentLength64 = $bytes.Length
      $ctx.Response.OutputStream.Write($bytes, 0, $bytes.Length)
    } catch { $ctx.Response.StatusCode = 500 }
    finally { $ctx.Response.Close() }
  }
  if ([DateTime]::Now -ge $nextCheck) {
    $nextCheck = [DateTime]::Now.AddSeconds(2)
    $now = Get-EqBoxActive
    if ($now -and -not $was) { Open-Mixer }
    $was = $now
  }
}
