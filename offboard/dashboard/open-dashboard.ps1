param([switch]$NoBrowser)

$ErrorActionPreference = 'Stop'
$dashboardUrl = 'http://127.0.0.1:8765/'
$logFolder = Join-Path (Split-Path $PSScriptRoot -Parent) 'logs'
$scriptWinPath = Join-Path $PSScriptRoot 'run.sh'
$wsl = Join-Path $env:SystemRoot 'System32\wsl.exe'

Add-Type -AssemblyName System.Net.Http
$httpHandler = [System.Net.Http.HttpClientHandler]::new()
$httpHandler.UseProxy = $false
$http = [System.Net.Http.HttpClient]::new($httpHandler)
$http.Timeout = [TimeSpan]::FromMilliseconds(1200)
$startup = [Threading.Mutex]::new($false, 'Local\TRACE-Dashboard-8765')
$ownsLock = $false

function Test-Dashboard {
    try {
        $payload = $http.GetStringAsync($dashboardUrl + 'api/telemetry').GetAwaiter().GetResult() | ConvertFrom-Json
        return ($null -ne $payload -and $null -ne $payload.camera -and
            $payload.PSObject.Properties.Name -contains 'gate' -and
            $payload.PSObject.Properties.Name -contains 'pose' -and
            $payload.PSObject.Properties.Name -contains 'map')
    } catch {
        return $false
    }
}

try {
    try {
        $ownsLock = $startup.WaitOne(60000)
    } catch [Threading.AbandonedMutexException] {
        $ownsLock = $true
    }
    if (-not $ownsLock) { throw 'Another TRACE dashboard launcher is still starting.' }

    if (-not (Test-Dashboard)) {
        Write-Host 'Starting TRACE dashboard...'
        $env:WSL_UTF8 = '1'
        $scriptWslPath = & $wsl -d TRACE-Humble -- wslpath -a $scriptWinPath
        if ($LASTEXITCODE -ne 0 -or -not $scriptWslPath) {
            throw 'Could not start the TRACE-Humble WSL distribution or locate run.sh.'
        }
        $scriptWslPath = $scriptWslPath.Trim()
        [void][IO.Directory]::CreateDirectory($logFolder)
        $stdout = Join-Path $logFolder 'dashboard-launcher.stdout.log'
        $stderr = Join-Path $logFolder 'dashboard-launcher.stderr.log'
        $process = Start-Process -FilePath $wsl `
            -ArgumentList ('-d TRACE-Humble -- bash "{0}"' -f $scriptWslPath) `
            -WindowStyle Hidden -RedirectStandardOutput $stdout -RedirectStandardError $stderr -PassThru
        $deadline = [Diagnostics.Stopwatch]::StartNew()
        while (-not (Test-Dashboard)) {
            if ($process.HasExited -or $deadline.Elapsed.TotalSeconds -ge 45) {
                throw "TRACE dashboard did not start. See $stderr"
            }
            Start-Sleep -Milliseconds 350
        }
    }
    Write-Host $dashboardUrl
    if (-not $NoBrowser) { Start-Process -FilePath $dashboardUrl }
} catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
    exit 1
} finally {
    if ($ownsLock) { $startup.ReleaseMutex() }
    $startup.Dispose()
    $http.Dispose()
}
