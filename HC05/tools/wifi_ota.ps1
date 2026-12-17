[CmdletBinding()]
param(
    [string]$Firmware = "",
    [string]$DeviceIp = ""
)

$ErrorActionPreference = 'Stop'
$ProjectDir = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path

# Defaults for this PC. Environment variables and .vscode/settings.json win.
$IdfPath = if ($env:IDF_PATH) { $env:IDF_PATH } else { 'D:\Espressif\frameworks\esp-idf-v5.1.2' }
$ToolsPath = if ($env:IDF_TOOLS_PATH) { $env:IDF_TOOLS_PATH } else { 'D:\Espressif' }

$settingsPath = Join-Path $ProjectDir '.vscode\settings.json'
if (Test-Path -LiteralPath $settingsPath) {
    try {
        $settings = Get-Content -LiteralPath $settingsPath -Raw | ConvertFrom-Json
        if ($settings.'idf.espIdfPathWin') { $IdfPath = $settings.'idf.espIdfPathWin' }
        if ($settings.'idf.toolsPathWin') { $ToolsPath = $settings.'idf.toolsPathWin' }
    } catch {
        Write-Warning "Could not read .vscode/settings.json: $($_.Exception.Message)"
    }
}

$PythonEnv = if ($env:IDF_PYTHON_ENV_PATH) {
    $env:IDF_PYTHON_ENV_PATH
} else {
    Join-Path $ToolsPath 'python_env\idf5.1_py3.11_env'
}
$Python = Join-Path $PythonEnv 'Scripts\python.exe'
$IdfPy = Join-Path $IdfPath 'tools\idf.py'
$Uploader = Join-Path $PSScriptRoot 'ota_upload.py'

if (-not (Test-Path -LiteralPath $Python)) { throw "ESP-IDF Python not found: $Python" }
if (-not (Test-Path -LiteralPath $IdfPy)) { throw "idf.py not found: $IdfPy" }

$env:IDF_PATH = $IdfPath
$env:IDF_TOOLS_PATH = $ToolsPath
$env:IDF_PYTHON_ENV_PATH = $PythonEnv

# Populate PATH and tool variables the same way the ESP-IDF export script does,
# so idf.py can find cmake, ninja, ccache and the compiler toolchain.
$IdfToolsPy = Join-Path $IdfPath 'tools\idf_tools.py'
$exportLines = @(& $Python $IdfToolsPy export --format key-value 2>$null)
if ($LASTEXITCODE -ne 0) {
    throw "idf_tools.py export failed with exit code $LASTEXITCODE"
}
foreach ($line in $exportLines) {
    $text = [string]$line
    $eq = $text.IndexOf('=')
    if ($eq -le 0) {
        continue
    }
    $name = $text.Substring(0, $eq)
    $value = $text.Substring($eq + 1)
    if ($name -ieq 'PATH') {
        $value = $value.Replace('%PATH%', $env:PATH).Replace('$PATH', $env:PATH)
    }
    Set-Item -Path ("Env:" + $name) -Value $value
}

Push-Location -LiteralPath $ProjectDir
try {
    Write-Host '============================================================'
    Write-Host '  WiFi OTA: build first, then discover and upload over WiFi'
    Write-Host '============================================================'

    & $Python $IdfPy build
    if ($LASTEXITCODE -ne 0) {
        throw "Build failed with exit code $LASTEXITCODE"
    }

    $uploadArgs = @($Uploader)
    if ($Firmware) { $uploadArgs += @('--file', $Firmware) }
    if ($DeviceIp) { $uploadArgs += @('--ip', $DeviceIp) }

    & $Python @uploadArgs
    if ($LASTEXITCODE -ne 0) {
        exit $LASTEXITCODE
    }
} finally {
    Pop-Location
}
