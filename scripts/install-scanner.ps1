$ErrorActionPreference = 'Stop'
Set-Location (Join-Path $PSScriptRoot '..')
$release = '8.30.1'
$sha256 = 'd29144deff3a68aa93ced33dddf84b7fdc26070add4aa0f4513094c8332afc4e'
$archive = ".local/gitleaks_$release.zip"
$tools = '.local/scanner'
New-Item -ItemType Directory -Path '.local' -Force | Out-Null
Invoke-WebRequest -Uri "https://github.com/gitleaks/gitleaks/releases/download/v$release/gitleaks_${release}_windows_x64.zip" -OutFile $archive
if ((Get-FileHash -Algorithm SHA256 -LiteralPath $archive).Hash -ne $sha256) {
    throw 'Scanner archive integrity check failed.'
}
Expand-Archive -LiteralPath $archive -DestinationPath $tools -Force
& "$tools/gitleaks.exe" version
if ($LASTEXITCODE -ne 0) { throw 'Scanner verification failed.' }
Remove-Item -LiteralPath $archive
