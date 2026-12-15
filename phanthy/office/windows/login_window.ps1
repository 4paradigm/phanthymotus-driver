# Open the dedicated Edge window from its own scheduled task, so it survives
# the worker that asked for it. Start-Process -Wait keeps the task alive while
# Edge is open: the operator's page (and the username/password typed into it)
# stays across jobs, which is what leaves only the verification code to enter
# when the site ends the session.
param([Parameter(Mandatory = $true)][string]$DataDir)
$ErrorActionPreference = 'Stop'
$config = Get-Content -LiteralPath (Join-Path $DataDir 'login_window.json') -Raw | ConvertFrom-Json
$url = if ($config.url) { $config.url } else { 'about:blank' }
$arguments = @(
    "--user-data-dir=$($config.profile)",
    '--no-first-run',
    '--disable-session-crashed-bubble',
    '--kiosk-printing',
    '--remote-debugging-port=0',
    $url
)
Start-Process -FilePath 'msedge' -ArgumentList $arguments -Wait
