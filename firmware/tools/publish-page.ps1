# publish-page.ps1 — อัปเดตหน้ามิกเซอร์ทั้งบนคอม (%LOCALAPPDATA%\EQBox) และ GitHub Pages
param([string]$Owner = 'weewinxd93-collab', [string]$Repo = 'eq-box', [string]$Message = 'Update EQ Box mixer page')
$root = Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path)
$page = Join-Path $root 'eq-mixer.html'
$gh = 'C:\Program Files\GitHub CLI\gh.exe'

# 1) หน้าที่ติดตั้งบนคอม
$local = Join-Path $env:LOCALAPPDATA 'EQBox\eq-mixer.html'
if (Test-Path (Split-Path $local)) { Copy-Item $page $local -Force; Write-Host "PC: updated $local" }

# 2) GitHub Pages (ต้องส่ง sha ของไฟล์เดิมเมื่ออัปเดต)
$sha = & $gh api "repos/$Owner/$Repo/contents/index.html" --jq .sha 2>$null
$body = @{ message = $Message; content = [Convert]::ToBase64String([IO.File]::ReadAllBytes($page)); branch = 'main' }
if ($sha) { $body.sha = $sha }
$tmp = Join-Path $env:TEMP 'eqbox_put.json'
[IO.File]::WriteAllText($tmp, ($body | ConvertTo-Json -Compress))
& $gh api -X PUT "repos/$Owner/$Repo/contents/index.html" --input $tmp --jq '.commit.sha' | ForEach-Object { Write-Host "GitHub: commit $_" }
Remove-Item $tmp -ErrorAction SilentlyContinue
Write-Host "https://$Owner.github.io/$Repo/ (อัปเดตภายใน ~1 นาที)"
