# install-watcher.ps1 — ติดตั้งตัวเปิดหน้ามิกเซอร์อัตโนมัติของ EQ Box
#   คัดลอก eq-mixer.html + eqbox-watcher.ps1 ไปที่ %LOCALAPPDATA%\EQBox
#   สร้างทางลัด "EQ Box watcher" ในโฟลเดอร์ Startup (เริ่มเองทุกครั้งที่เข้าวินโดวส์) แล้วเริ่มทำงานทันที
# ถอนการติดตั้ง: รันสคริปต์นี้พร้อม -Uninstall

param([switch]$Uninstall)
$root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$dst = Join-Path $env:LOCALAPPDATA 'EQBox'
$lnk = Join-Path ([Environment]::GetFolderPath('Startup')) 'EQ Box watcher.lnk'

# หยุดตัวที่ทำงานอยู่ (ถ้ามี)
Get-CimInstance Win32_Process -Filter "Name='powershell.exe'" |
  Where-Object { $_.CommandLine -match 'eqbox-watcher\.ps1' } |
  ForEach-Object { Stop-Process -Id $_.ProcessId -Force -Confirm:$false }

if ($Uninstall) {
  Remove-Item $lnk -Force -ErrorAction SilentlyContinue
  Remove-Item $dst -Recurse -Force -ErrorAction SilentlyContinue
  Write-Host 'ถอนการติดตั้งแล้ว'
  return
}

New-Item -ItemType Directory -Force $dst | Out-Null
Copy-Item (Join-Path $root 'eq-mixer.html') $dst -Force
# PowerShell 5.1 ต้องมี BOM ถึงจะอ่านภาษาไทยในสคริปต์ถูก
$src = Get-Content (Join-Path $root 'tools\eqbox-watcher.ps1') -Raw -Encoding UTF8
[IO.File]::WriteAllText((Join-Path $dst 'eqbox-watcher.ps1'), $src, (New-Object Text.UTF8Encoding $true))

$ps = "$env:SystemRoot\System32\WindowsPowerShell\v1.0\powershell.exe"
$argList = "-NoProfile -WindowStyle Hidden -ExecutionPolicy Bypass -File `"$dst\eqbox-watcher.ps1`""
$sc = (New-Object -ComObject WScript.Shell).CreateShortcut($lnk)
$sc.TargetPath = $ps; $sc.Arguments = $argList; $sc.WorkingDirectory = $dst
$sc.Description = 'Open EQ Box mixer when EQ-Box Bluetooth connects'
$sc.Save()
Start-Process $ps -ArgumentList $argList -WindowStyle Hidden
Write-Host "ติดตั้งแล้วที่ $dst และตั้งให้เริ่มเองตอนเปิดคอม"
Write-Host 'หน้ามิกเซอร์: http://localhost:8770/'
