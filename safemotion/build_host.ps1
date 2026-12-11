[CmdletBinding()]
param(
    [ValidateSet('all', 'windows', 'linux')]
    [string]$Target = 'all',
    [switch]$SkipTests
)

$ErrorActionPreference = "Stop"
$HostDir = Join-Path $PSScriptRoot "host"

function Build-Target {
    param(
        [string]$OS,
        [string]$Arch,
        [string]$OutName,
        [string]$Label
    )
    $outPath = Join-Path $PSScriptRoot $OutName
    Write-Host "Building $Label ($OS/$Arch) -> $outPath..." -ForegroundColor Cyan

    $prevGOOS = $env:GOOS
    $prevGOARCH = $env:GOARCH
    $prevCGO = $env:CGO_ENABLED
    try {
        $env:GOOS = $OS
        $env:GOARCH = $Arch
        $env:CGO_ENABLED = "0"
        go build -trimpath -buildvcs=false -o $outPath ./cmd/safemotion
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        $sizeMB = [math]::Round((Get-Item -LiteralPath $outPath).Length / 1MB, 2)
        Write-Host "Built $outPath ($sizeMB MB)" -ForegroundColor Green
    } finally {
        $env:GOOS = $prevGOOS
        $env:GOARCH = $prevGOARCH
        $env:CGO_ENABLED = $prevCGO
    }
}

Push-Location $HostDir
try {
    Write-Host "Running go vet..." -ForegroundColor Cyan
    go vet ./...
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    if (-not $SkipTests) {
        Write-Host "Running Go unit & simulated auto-calibration tests..." -ForegroundColor Cyan
        go test -v ./...
        if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    }

    if ($Target -in @('all', 'windows')) {
        Build-Target -OS "windows" -Arch "amd64" -OutName "safemotion.exe" -Label "Windows Executable"
    }
    if ($Target -in @('all', 'linux')) {
        Build-Target -OS "linux" -Arch "amd64" -OutName "safemotion" -Label "Linux Executable"
    }
} finally {
    Pop-Location
}
