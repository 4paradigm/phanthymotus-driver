<#
.SYNOPSIS
Motus Remote Screen — Zero-dependency PC Standby Agent (Windows PowerShell 5.1+ / PowerShell 7+).

.DESCRIPTION
Runs quietly in the background on a user's PC with zero third-party modules,
no admin privileges, and no SSH. While in standby the desktop remains untouched.
When the robot casts to this screen, the agent launches an isolated fullscreen
browser window (--kiosk with a dedicated temporary --user-data-dir). When the
robot disconnects or the user presses Ctrl+C, ONLY that browser window and its
temporary profile directory are closed and cleaned up.

Supports optional user-level boot autostart (HKCU:\Software\Microsoft\Windows\CurrentVersion\Run)
with persistent config.json so every reboot re-registers using the exact same
screen_id already paired on the robot.
#>

[CmdletBinding()]
param(
    [string]$Server = "",

    [string]$Name = "",

    [string]$Code = "",

    [string]$ScreenId = "",

    [string]$Browser = "",

    [string]$CertSha256 = "",

    [string]$SpkiSha256 = "",

    [switch]$Insecure,

    [string]$ConfigFile = "",

    [switch]$AutoStart,

    [switch]$NoAutoStart,

    [switch]$Background,

    [switch]$Uninstall
)

try {
    [Console]::OutputEncoding = [System.Text.Encoding]::UTF8
} catch {
}

$script:PollTimeoutSec = 25
$script:HttpTimeoutSec = 10
$script:PollHttpTimeoutSec = $script:PollTimeoutSec + 10
$script:UnregisterTimeoutSec = 3
$script:BackoffMinSec = 1
$script:BackoffMaxSec = 15
$script:NoBrowserError = "未找到 Edge 或 Chrome 浏览器"
$script:WindowsRunRegPath = "HKCU:\Software\Microsoft\Windows\CurrentVersion\Run"
$script:WindowsRunValueName = "MotusRemoteScreen"

$script:IsPsCore = ($PSVersionTable.PSVersion.Major -ge 6)
$script:AgentToken = ""
$script:BrowserProc = $null
$script:BrowserProfileDir = $null
$script:BrowserName = ""
$script:PreviousCertCallback = $null
$script:CertCallbackChanged = $false
$script:PinnedHttpHandler = $null
$script:PinnedHttpClient = $null
$script:PersistConfigPath = ""
$script:PidFilePath = ""

function Write-AgentLog {
    param([string]$Message)
    $ts = Get-Date -Format "HH:mm:ss"
    Write-Host ("[{0}] [屏幕代理] {1}" -f $ts, $Message)
}

function Get-AgentPlatform {
    if ($script:IsPsCore) {
        if ($IsMacOS) { return "darwin" }
        if ($IsLinux) { return "linux" }
    }
    return "windows"
}

function Get-DefaultInstallDir {
    $plat = Get-AgentPlatform
    if ($plat -eq "windows") {
        $base = if (-not [string]::IsNullOrWhiteSpace($env:LOCALAPPDATA)) {
            $env:LOCALAPPDATA
        } else {
            Join-Path $HOME "AppData\Local"
        }
        return (Join-Path $base "MotusRemoteScreen")
    }
    return (Join-Path (Join-Path (Join-Path $HOME ".local") "share") "motus-remote-screen")
}

function Get-DefaultHostName {
    if (-not [string]::IsNullOrWhiteSpace($env:COMPUTERNAME)) {
        return $env:COMPUTERNAME.Trim()
    }
    try {
        return [System.Net.Dns]::GetHostName()
    } catch {
        return "PC"
    }
}

function New-PairCode {
    # Random code this PC displays for the operator to type into the card settings.
    $alphabet = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789"  # 32 characters, no 0/O or 1/I
    $bytes = New-Object byte[] 8
    $rng = [System.Security.Cryptography.RandomNumberGenerator]::Create()
    try { $rng.GetBytes($bytes) } finally { $rng.Dispose() }
    $chars = -join ($bytes | ForEach-Object { $alphabet[$_ % 32] })
    return ("{0}-{1}" -f $chars.Substring(0, 4), $chars.Substring(4))
}

function Normalize-CertSha256 {
    param([string]$Raw)
    if ([string]::IsNullOrWhiteSpace($Raw)) {
        return ""
    }
    $cleaned = ($Raw.Trim() -replace '[\s:]+', '').ToLowerInvariant()
    if ($cleaned -notmatch '^[0-9a-f]{64}$') {
        throw "无效的 -CertSha256 指纹：必须为 64 位十六进制 SHA-256"
    }
    return $cleaned
}

function Normalize-SpkiSha256 {
    param([string]$Raw)
    if ([string]::IsNullOrWhiteSpace($Raw)) {
        return ""
    }
    $cleaned = $Raw.Trim()
    if ($cleaned -notmatch '^[A-Za-z0-9+/]{43}=$') {
        throw "无效的 -SpkiSha256 指纹：必须为标准 Base64 编码的 32 字节 SHA-256"
    }
    try {
        $bytes = [System.Convert]::FromBase64String($cleaned)
    } catch {
        throw ("无效的 -SpkiSha256 Base64 编码: {0}" -f $_.Exception.Message)
    }
    if ($bytes.Length -ne 32) {
        throw "无效的 -SpkiSha256 指纹：解码长度必须为 32 字节"
    }
    return $cleaned
}

function Read-AgentConfig {
    param([string]$Path)
    if ([string]::IsNullOrWhiteSpace($Path) -or (-not (Test-Path -LiteralPath $Path -PathType Leaf))) {
        return $null
    }
    $raw = [System.IO.File]::ReadAllText($Path, [System.Text.Encoding]::UTF8)
    if ([string]::IsNullOrWhiteSpace($raw)) {
        return $null
    }
    return ($raw | ConvertFrom-Json)
}

function Save-AgentConfig {
    param(
        [string]$Path,
        [hashtable]$ConfigData
    )
    $parent = Split-Path -Path $Path -Parent
    if (-not [string]::IsNullOrWhiteSpace($parent) -and (-not (Test-Path -LiteralPath $parent))) {
        New-Item -ItemType Directory -Path $parent -Force | Out-Null
    }
    $payload = [ordered]@{
        server      = [string]$ConfigData.server
        name        = [string]$ConfigData.name
        screen_id   = [string]$ConfigData.screen_id
        code        = [string]$ConfigData.code
        browser     = [string]$ConfigData.browser
        cert_sha256 = [string]$ConfigData.cert_sha256
        spki_sha256 = [string]$ConfigData.spki_sha256
        insecure    = [bool]$ConfigData.insecure
    }
    $json = ($payload | ConvertTo-Json -Depth 4) + "`n"
    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($Path, $json, $utf8NoBom)
}

function Get-CurrentConfigHashtable {
    return @{
        server      = $script:ServerBase
        name        = $script:AgentName
        screen_id   = $script:CurrentScreenId
        code        = $script:PairCode
        browser     = $script:ExplicitBrowser
        cert_sha256 = $script:PinnedCertSha256
        spki_sha256 = $script:PinnedSpkiSha256
        insecure    = [bool]$script:AllowInsecure
    }
}

function Save-ConfigIfConfigured {
    if (-not [string]::IsNullOrWhiteSpace($script:PersistConfigPath)) {
        try {
            Save-AgentConfig -Path $script:PersistConfigPath -ConfigData (Get-CurrentConfigHashtable)
        } catch {
        }
    }
}

function Stop-TrackedPidFile {
    param([string]$PidPath)
    if ([string]::IsNullOrWhiteSpace($PidPath) -or (-not (Test-Path -LiteralPath $PidPath -PathType Leaf))) {
        return
    }
    try {
        $rawPid = ([System.IO.File]::ReadAllText($PidPath, [System.Text.Encoding]::UTF8)).Trim()
        $targetPid = 0
        if ([int]::TryParse($rawPid, [ref]$targetPid) -and $targetPid -gt 0 -and $targetPid -ne $PID) {
            $p = Get-Process -Id $targetPid -ErrorAction SilentlyContinue
            if ($null -ne $p -and ($p.ProcessName -match '^(powershell|pwsh|python|pythonw)$')) {
                if ((Get-AgentPlatform) -eq "windows") {
                    & taskkill.exe /PID $targetPid /T /F 2>$null | Out-Null
                } else {
                    Stop-Process -Id $targetPid -Force -ErrorAction SilentlyContinue
                }
            }
        }
    } catch {
    }
    Remove-Item -LiteralPath $PidPath -Force -ErrorAction SilentlyContinue
}

function Write-OwnPidFile {
    param([string]$PidPath)
    if ([string]::IsNullOrWhiteSpace($PidPath)) {
        return
    }
    try {
        $parent = Split-Path -Path $PidPath -Parent
        if (-not [string]::IsNullOrWhiteSpace($parent) -and (-not (Test-Path -LiteralPath $parent))) {
            New-Item -ItemType Directory -Path $parent -Force | Out-Null
        }
        [System.IO.File]::WriteAllText($PidPath, [string]$PID, (New-Object System.Text.UTF8Encoding($false)))
    } catch {
    }
}

function Clear-OwnPidFile {
    param([string]$PidPath)
    if ([string]::IsNullOrWhiteSpace($PidPath) -or (-not (Test-Path -LiteralPath $PidPath -PathType Leaf))) {
        return
    }
    try {
        $rawPid = ([System.IO.File]::ReadAllText($PidPath, [System.Text.Encoding]::UTF8)).Trim()
        if ($rawPid -eq [string]$PID) {
            Remove-Item -LiteralPath $PidPath -Force -ErrorAction SilentlyContinue
        }
    } catch {
    }
}

function Remove-TempDirWithRetries {
    param(
        [string]$DirPath,
        [int]$Retries = 8,
        [int]$DelayMs = 250
    )
    if ([string]::IsNullOrWhiteSpace($DirPath) -or (-not (Test-Path -LiteralPath $DirPath))) {
        return
    }
    for ($i = 0; $i -lt $Retries; $i++) {
        try {
            Remove-Item -LiteralPath $DirPath -Recurse -Force -ErrorAction Stop
            return
        } catch {
            if ($i + 1 -lt $Retries) {
                Start-Sleep -Milliseconds $DelayMs
            }
        }
    }
    Remove-Item -LiteralPath $DirPath -Recurse -Force -ErrorAction SilentlyContinue
}

function Install-ScreenAutoStart {
    param(
        [hashtable]$ConfigData,
        [string]$InstallDir = "",
        [switch]$SkipRegistry
    )

    $targetDir = if (-not [string]::IsNullOrWhiteSpace($InstallDir)) { $InstallDir } else { Get-DefaultInstallDir }
    if (-not (Test-Path -LiteralPath $targetDir)) {
        New-Item -ItemType Directory -Path $targetDir -Force | Out-Null
    }

    $installedScript = Join-Path $targetDir "screen_agent.ps1"
    $srcPath = $PSCommandPath
    if (-not [string]::IsNullOrWhiteSpace($srcPath) -and (Test-Path -LiteralPath $srcPath -PathType Leaf)) {
        $srcResolved = (Resolve-Path -LiteralPath $srcPath).Path
        $dstResolved = if (Test-Path -LiteralPath $installedScript) { (Resolve-Path -LiteralPath $installedScript).Path } else { "" }
        if ($srcResolved -ne $dstResolved) {
            Copy-Item -LiteralPath $srcPath -Destination $installedScript -Force
        }
    }

    $cfgPath = Join-Path $targetDir "config.json"
    Save-AgentConfig -Path $cfgPath -ConfigData $ConfigData

    $artifact = ""
    if ((Get-AgentPlatform) -eq "windows") {
        $psExe = if ($script:IsPsCore) { "pwsh.exe" } else { "powershell.exe" }
        $cmdLine = '{0} -NoProfile -WindowStyle Hidden -ExecutionPolicy Bypass -File "{1}" -ConfigFile "{2}" -Background' -f $psExe, $installedScript, $cfgPath
        $artifact = "{0}\{1}" -f $script:WindowsRunRegPath, $script:WindowsRunValueName
        if (-not $SkipRegistry) {
            if (-not (Test-Path -Path $script:WindowsRunRegPath)) {
                New-Item -Path $script:WindowsRunRegPath -Force | Out-Null
            }
            Set-ItemProperty -Path $script:WindowsRunRegPath -Name $script:WindowsRunValueName -Value $cmdLine -Type String
        }
    }

    return @{
        InstallDir        = $targetDir
        InstalledScript   = $installedScript
        ConfigPath        = $cfgPath
        AutoStartArtifact = $artifact
    }
}

function Uninstall-ScreenAutoStart {
    param(
        [string]$InstallDir = "",
        [switch]$SkipRegistry
    )

    $targetDir = if (-not [string]::IsNullOrWhiteSpace($InstallDir)) { $InstallDir } else { Get-DefaultInstallDir }
    $removed = New-Object System.Collections.Generic.List[string]

    Stop-TrackedPidFile -PidPath (Join-Path $targetDir "agent.pid")

    if (((Get-AgentPlatform) -eq "windows") -and (-not $SkipRegistry)) {
        try {
            if (Test-Path -Path $script:WindowsRunRegPath) {
                $props = Get-ItemProperty -Path $script:WindowsRunRegPath -ErrorAction SilentlyContinue
                if ($null -ne $props -and $null -ne $props.PSObject.Properties[$script:WindowsRunValueName]) {
                    Remove-ItemProperty -Path $script:WindowsRunRegPath -Name $script:WindowsRunValueName -ErrorAction Stop
                    $removed.Add(("{0}\{1}" -f $script:WindowsRunRegPath, $script:WindowsRunValueName))
                }
            }
        } catch {
        }
    }

    if (Test-Path -LiteralPath $targetDir) {
        Remove-TempDirWithRetries -DirPath $targetDir -Retries 4 -DelayMs 150
        if (-not (Test-Path -LiteralPath $targetDir)) {
            $removed.Add($targetDir)
        }
    }

    return @{
        Ok         = $true
        Removed    = $removed.ToArray()
        InstallDir = $targetDir
    }
}

function Start-BackgroundAgentProcess {
    param(
        [string]$InstalledScript,
        [string]$ConfigPath
    )
    $targetDir = Split-Path -Path $InstalledScript -Parent
    Stop-TrackedPidFile -PidPath (Join-Path $targetDir "agent.pid")

    $psExe = if ($script:IsPsCore) { "pwsh.exe" } else { "powershell.exe" }
    $argString = '-NoProfile -WindowStyle Hidden -ExecutionPolicy Bypass -File "{0}" -ConfigFile "{1}" -Background' -f $InstalledScript, $ConfigPath
    $proc = Start-Process -FilePath $psExe -WindowStyle Hidden -ArgumentList $argString -PassThru -ErrorAction Stop
    return $proc.Id
}

function Test-InteractiveConsole {
    try {
        if (-not [Environment]::UserInteractive) { return $false }
        if ([Console]::IsInputRedirected) { return $false }
        return $true
    } catch {
        return $false
    }
}

function Enable-TlsSupport {
    if (-not $script:IsHttps) {
        return
    }

    if (-not $script:IsPsCore) {
        try {
            [System.Net.ServicePointManager]::SecurityProtocol = (
                [System.Net.ServicePointManager]::SecurityProtocol -bor
                [System.Net.SecurityProtocolType]::Tls12
            )
        } catch {
        }

        if (-not [string]::IsNullOrWhiteSpace($script:PinnedCertSha256)) {
            $script:PreviousCertCallback = [System.Net.ServicePointManager]::ServerCertificateValidationCallback
            if (-not ("MotusScreenCertValidator" -as [type])) {
                Add-Type -TypeDefinition @"
using System;
using System.Net.Security;
using System.Security.Cryptography;
using System.Security.Cryptography.X509Certificates;
using System.Text;

public static class MotusScreenCertValidator {
    public static volatile string PinnedSha256 = "";
    public static volatile bool AllowInsecure = false;

    private static bool FixedTimeEquals(string a, string b) {
        if (a == null || b == null || a.Length != b.Length) return false;
        int diff = 0;
        for (int i = 0; i < a.Length; i++) {
            diff |= a[i] ^ b[i];
        }
        return diff == 0;
    }

    public static bool Validate(object sender, X509Certificate cert, X509Chain chain, SslPolicyErrors errors) {
        string pin = PinnedSha256;
        if (!string.IsNullOrEmpty(pin)) {
            if (cert == null) return false;
            byte[] raw = cert.GetRawCertData();
            if (raw == null || raw.Length == 0) return false;
            using (var sha = SHA256.Create()) {
                byte[] hash = sha.ComputeHash(raw);
                var sb = new StringBuilder(64);
                for (int i = 0; i < hash.Length; i++) {
                    sb.Append(hash[i].ToString("x2"));
                }
                return FixedTimeEquals(sb.ToString(), pin);
            }
        }
        if (AllowInsecure) {
            return true;
        }
        return errors == SslPolicyErrors.None;
    }
}
"@ -ErrorAction Stop
            }
            [MotusScreenCertValidator]::PinnedSha256 = $script:PinnedCertSha256
            [MotusScreenCertValidator]::AllowInsecure = $false
            [System.Net.ServicePointManager]::ServerCertificateValidationCallback = [System.Delegate]::CreateDelegate(
                [System.Net.Security.RemoteCertificateValidationCallback],
                [MotusScreenCertValidator].GetMethod("Validate")
            )
            $script:CertCallbackChanged = $true
        } elseif ($script:AllowInsecure) {
            $script:PreviousCertCallback = [System.Net.ServicePointManager]::ServerCertificateValidationCallback
            $delegateSet = $false
            try {
                if (-not ("MotusScreenCertValidator" -as [type])) {
                    Add-Type -TypeDefinition @"
using System;
using System.Net.Security;
using System.Security.Cryptography;
using System.Security.Cryptography.X509Certificates;
using System.Text;

public static class MotusScreenCertValidator {
    public static volatile string PinnedSha256 = "";
    public static volatile bool AllowInsecure = false;

    private static bool FixedTimeEquals(string a, string b) {
        if (a == null || b == null || a.Length != b.Length) return false;
        int diff = 0;
        for (int i = 0; i < a.Length; i++) {
            diff |= a[i] ^ b[i];
        }
        return diff == 0;
    }

    public static bool Validate(object sender, X509Certificate cert, X509Chain chain, SslPolicyErrors errors) {
        string pin = PinnedSha256;
        if (!string.IsNullOrEmpty(pin)) {
            if (cert == null) return false;
            byte[] raw = cert.GetRawCertData();
            if (raw == null || raw.Length == 0) return false;
            using (var sha = SHA256.Create()) {
                byte[] hash = sha.ComputeHash(raw);
                var sb = new StringBuilder(64);
                for (int i = 0; i < hash.Length; i++) {
                    sb.Append(hash[i].ToString("x2"));
                }
                return FixedTimeEquals(sb.ToString(), pin);
            }
        }
        if (AllowInsecure) {
            return true;
        }
        return errors == SslPolicyErrors.None;
    }
}
"@ -ErrorAction Stop
                }
                [MotusScreenCertValidator]::PinnedSha256 = ""
                [MotusScreenCertValidator]::AllowInsecure = $true
                [System.Net.ServicePointManager]::ServerCertificateValidationCallback = [System.Delegate]::CreateDelegate(
                    [System.Net.Security.RemoteCertificateValidationCallback],
                    [MotusScreenCertValidator].GetMethod("Validate")
                )
                $delegateSet = $true
            } catch {
            }
            if (-not $delegateSet) {
                [System.Net.ServicePointManager]::ServerCertificateValidationCallback = { $true }
            }
            $script:CertCallbackChanged = $true
        }
    } else {
        if (-not [string]::IsNullOrWhiteSpace($script:PinnedCertSha256)) {
            if (-not ("MotusScreenPs7HttpFactory" -as [type])) {
                Add-Type -TypeDefinition @"
using System;
using System.Net.Http;
using System.Net.Security;
using System.Security.Cryptography;
using System.Security.Cryptography.X509Certificates;
using System.Text;

public static class MotusScreenPs7HttpFactory {
    private static bool FixedTimeEquals(string a, string b) {
        if (a == null || b == null || a.Length != b.Length) return false;
        int diff = 0;
        for (int i = 0; i < a.Length; i++) {
            diff |= a[i] ^ b[i];
        }
        return diff == 0;
    }

    public static HttpClientHandler CreatePinnedHandler(string pinnedSha256) {
        var handler = new HttpClientHandler();
        handler.ServerCertificateCustomValidationCallback = (req, cert, chain, errors) => {
            if (string.IsNullOrEmpty(pinnedSha256) || cert == null) return false;
            byte[] raw = cert.RawData;
            if (raw == null || raw.Length == 0) return false;
            using (var sha = SHA256.Create()) {
                byte[] hash = sha.ComputeHash(raw);
                var sb = new StringBuilder(64);
                for (int i = 0; i < hash.Length; i++) {
                    sb.Append(hash[i].ToString("x2"));
                }
                return FixedTimeEquals(sb.ToString(), pinnedSha256);
            }
        };
        return handler;
    }
}
"@ -ErrorAction Stop
            }
            $script:PinnedHttpHandler = [MotusScreenPs7HttpFactory]::CreatePinnedHandler($script:PinnedCertSha256)
            $script:PinnedHttpClient = New-Object System.Net.Http.HttpClient($script:PinnedHttpHandler)
            $script:PinnedHttpClient.Timeout = [System.Threading.Timeout]::InfiniteTimeSpan
        }
    }
}

function Restore-TlsSupport {
    if ($script:CertCallbackChanged -and (-not $script:IsPsCore)) {
        try {
            [System.Net.ServicePointManager]::ServerCertificateValidationCallback = $script:PreviousCertCallback
        } catch {
        }
        $script:CertCallbackChanged = $false
    }
    if ($null -ne $script:PinnedHttpClient) {
        try { $script:PinnedHttpClient.Dispose() } catch {}
        $script:PinnedHttpClient = $null
    }
    if ($null -ne $script:PinnedHttpHandler) {
        try { $script:PinnedHttpHandler.Dispose() } catch {}
        $script:PinnedHttpHandler = $null
    }
}

function Get-BrowserDisplayName {
    param([string]$Path)
    $fileName = [System.IO.Path]::GetFileName($Path).ToLowerInvariant()
    if ($fileName -like "*edge*") { return "msedge" }
    if ($fileName -like "*chromium*") { return "chromium" }
    if ($fileName -like "*chrome*") { return "chrome" }
    $stem = [System.IO.Path]::GetFileNameWithoutExtension($Path)
    if ([string]::IsNullOrWhiteSpace($stem)) { return "browser" }
    if ($stem.Length -gt 32) { return $stem.Substring(0, 32) }
    return $stem
}

function Find-SupportedBrowser {
    param([string]$ExplicitPath = "")

    if (-not [string]::IsNullOrWhiteSpace($ExplicitPath)) {
        $expanded = [System.Environment]::ExpandEnvironmentVariables($ExplicitPath.Trim())
        if (Test-Path -LiteralPath $expanded -PathType Leaf) {
            return @{ Path = $expanded; Name = (Get-BrowserDisplayName $expanded) }
        }
        $cmd = Get-Command -Name $expanded -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($cmd -and $cmd.Source) {
            return @{ Path = $cmd.Source; Name = (Get-BrowserDisplayName $cmd.Source) }
        }
        return @{ Path = $null; Name = "" }
    }

    $plat = Get-AgentPlatform
    $candidates = New-Object System.Collections.Generic.List[string]

    if ($plat -eq "windows") {
        $pf = if ($env:ProgramFiles) { $env:ProgramFiles } else { "C:\Program Files" }
        $pf86 = if (${env:ProgramFiles(x86)}) { ${env:ProgramFiles(x86)} } else { "C:\Program Files (x86)" }
        $localApp = $env:LocalAppData

        foreach ($rel in @(
            "Microsoft\Edge\Application\msedge.exe",
            "Google\Chrome\Application\chrome.exe"
        )) {
            foreach ($baseDir in @($pf, $pf86, $localApp)) {
                if (-not [string]::IsNullOrWhiteSpace($baseDir)) {
                    $candidates.Add((Join-Path $baseDir $rel))
                }
            }
        }

        foreach ($regExe in @("msedge.exe", "chrome.exe")) {
            foreach ($hive in @("HKLM:", "HKCU:")) {
                $regPath = "{0}\SOFTWARE\Microsoft\Windows\CurrentVersion\App Paths\{1}" -f $hive, $regExe
                try {
                    if (Test-Path -LiteralPath $regPath) {
                        $val = (Get-ItemProperty -LiteralPath $regPath -ErrorAction SilentlyContinue)."(default)"
                        if (-not [string]::IsNullOrWhiteSpace($val)) {
                            $candidates.Add($val.Trim('"'))
                        }
                    }
                } catch {
                }
            }
        }
        $cmdNames = @("msedge", "chrome", "chromium")
    } elseif ($plat -eq "darwin") {
        $homeDir = $HOME
        foreach ($p in @(
            "/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge",
            "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
            "/Applications/Chromium.app/Contents/MacOS/Chromium",
            (Join-Path $homeDir "Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge"),
            (Join-Path $homeDir "Applications/Google Chrome.app/Contents/MacOS/Google Chrome"),
            (Join-Path $homeDir "Applications/Chromium.app/Contents/MacOS/Chromium")
        )) {
            $candidates.Add($p)
        }
        $cmdNames = @("microsoft-edge", "google-chrome", "chromium")
    } else {
        foreach ($p in @(
            "/usr/bin/google-chrome",
            "/usr/bin/google-chrome-stable",
            "/usr/bin/chromium",
            "/usr/bin/chromium-browser",
            "/usr/bin/microsoft-edge",
            "/usr/bin/microsoft-edge-stable",
            "/snap/bin/chromium"
        )) {
            $candidates.Add($p)
        }
        $cmdNames = @("google-chrome", "google-chrome-stable", "chromium", "chromium-browser", "microsoft-edge", "microsoft-edge-stable")
    }

    foreach ($path in $candidates) {
        if (-not [string]::IsNullOrWhiteSpace($path) -and (Test-Path -LiteralPath $path -PathType Leaf)) {
            return @{ Path = $path; Name = (Get-BrowserDisplayName $path) }
        }
    }

    foreach ($cmdName in $cmdNames) {
        $cmd = Get-Command -Name $cmdName -ErrorAction SilentlyContinue | Select-Object -First 1
        if ($cmd -and $cmd.Source) {
            return @{ Path = $cmd.Source; Name = (Get-BrowserDisplayName $cmd.Source) }
        }
    }

    return @{ Path = $null; Name = "" }
}

function Format-ProcessArgument {
    param([string]$Value)
    if ($Value -match '[\s"&|<>^]') {
        return '"' + ($Value -replace '"', '\"') + '"'
    }
    return $Value
}

function Close-IsolatedBrowser {
    $proc = $script:BrowserProc
    $profileDir = $script:BrowserProfileDir
    $script:BrowserProc = $null
    $script:BrowserProfileDir = $null

    if ($null -ne $proc) {
        $alreadyExited = $false
        try {
            $alreadyExited = $proc.HasExited
        } catch {
            $alreadyExited = $true
        }

        if (-not $alreadyExited) {
            $plat = Get-AgentPlatform
            if ($plat -eq "windows") {
                try {
                    & taskkill.exe /PID $proc.Id /T /F 2>$null | Out-Null
                } catch {
                    try { $proc.Kill() } catch {}
                }
            } else {
                try {
                    $proc.Kill($true)
                } catch {
                    try { $proc.Kill() } catch {}
                }
            }
            try {
                [void]$proc.WaitForExit(3000)
            } catch {
            }
        }
        try { $proc.Dispose() } catch {}
    }

    if (-not [string]::IsNullOrWhiteSpace($profileDir)) {
        Remove-TempDirWithRetries -DirPath $profileDir
    }
}

function Test-ManualBrowserClose {
    if ($null -eq $script:BrowserProc) {
        return $false
    }
    $exited = $false
    try {
        $exited = $script:BrowserProc.HasExited
    } catch {
        $exited = $true
    }
    if (-not $exited) {
        return $false
    }

    $profileDir = $script:BrowserProfileDir
    try { $script:BrowserProc.Dispose() } catch {}
    $script:BrowserProc = $null
    $script:BrowserProfileDir = $null
    if (-not [string]::IsNullOrWhiteSpace($profileDir)) {
        Remove-TempDirWithRetries -DirPath $profileDir
    }
    return $true
}

function Open-IsolatedBrowser {
    param([string]$RelativePath)

    Close-IsolatedBrowser

    $found = Find-SupportedBrowser -ExplicitPath $script:ExplicitBrowser
    if ([string]::IsNullOrWhiteSpace($found.Path)) {
        if (-not [string]::IsNullOrWhiteSpace($script:ExplicitBrowser)) {
            return @{ Ok = $false; Browser = ""; Error = ("指定的浏览器不存在: {0}" -f $script:ExplicitBrowser) }
        }
        return @{ Ok = $false; Browser = ""; Error = $script:NoBrowserError }
    }

    $rel = if ([string]::IsNullOrWhiteSpace($RelativePath)) { "/screen" } elseif ($RelativePath.StartsWith("/")) { $RelativePath } else { "/" + $RelativePath }
    $targetUrl = $script:ServerBase + $rel

    $tempRoot = [System.IO.Path]::GetTempPath()
    $profileName = "motus_screen_" + ([System.Guid]::NewGuid().ToString("N").Substring(0, 12))
    $profileDir = Join-Path $tempRoot $profileName
    try {
        New-Item -ItemType Directory -Path $profileDir -Force | Out-Null
    } catch {
        return @{ Ok = $false; Browser = $found.Name; Error = ("创建临时配置目录失败: {0}" -f $_.Exception.Message) }
    }

    $argItems = New-Object System.Collections.Generic.List[string]
    $argItems.Add("--user-data-dir=" + $profileDir)
    $argItems.Add("--kiosk")
    $argItems.Add("--no-first-run")
    $argItems.Add("--no-default-browser-check")
    $argItems.Add("--disable-infobars")
    $argItems.Add("--autoplay-policy=no-user-gesture-required")
    if ($script:IsHttps) {
        if (-not [string]::IsNullOrWhiteSpace($script:PinnedSpkiSha256)) {
            $argItems.Add("--ignore-certificate-errors-spki-list=" + $script:PinnedSpkiSha256)
        } elseif ($script:AllowInsecure) {
            $argItems.Add("--ignore-certificate-errors")
        }
    }
    $argItems.Add($targetUrl)

    $formattedArgs = ($argItems | ForEach-Object { Format-ProcessArgument $_ }) -join " "

    try {
        $proc = Start-Process -FilePath $found.Path -ArgumentList $formattedArgs -PassThru -ErrorAction Stop
    } catch {
        Remove-TempDirWithRetries -DirPath $profileDir -Retries 2 -DelayMs 100
        return @{ Ok = $false; Browser = $found.Name; Error = ("启动浏览器失败: {0}" -f $_.Exception.Message) }
    }

    $script:BrowserProc = $proc
    $script:BrowserProfileDir = $profileDir
    $script:BrowserName = $found.Name
    return @{ Ok = $true; Browser = $found.Name; Error = "" }
}

function Invoke-PinnedPs7HttpJson {
    param(
        [string]$Method,
        [string]$Url,
        [hashtable]$Body = $null,
        [int]$TimeoutSec = $script:HttpTimeoutSec
    )

    $httpMethod = New-Object System.Net.Http.HttpMethod($Method)
    $reqMsg = New-Object System.Net.Http.HttpRequestMessage($httpMethod, $Url)
    $reqMsg.Headers.Accept.Clear()
    [void]$reqMsg.Headers.Accept.Add((New-Object System.Net.Http.Headers.MediaTypeWithQualityHeaderValue("application/json")))

    if ($null -ne $Body) {
        $json = $Body | ConvertTo-Json -Compress -Depth 4
        $bytes = [System.Text.Encoding]::UTF8.GetBytes($json)
        $content = New-Object System.Net.Http.ByteArrayContent(,$bytes)
        $content.Headers.ContentType = New-Object System.Net.Http.Headers.MediaTypeHeaderValue("application/json")
        $content.Headers.ContentType.CharSet = "utf-8"
        $reqMsg.Content = $content
    }

    $cts = New-Object System.Threading.CancellationTokenSource([TimeSpan]::FromSeconds($TimeoutSec))
    try {
        $resp = $script:PinnedHttpClient.SendAsync($reqMsg, $cts.Token).GetAwaiter().GetResult()
        try {
            $statusCode = [int]$resp.StatusCode
            $rawText = $resp.Content.ReadAsStringAsync().GetAwaiter().GetResult()
            $parsed = $null
            if (-not [string]::IsNullOrWhiteSpace($rawText)) {
                try { $parsed = $rawText | ConvertFrom-Json } catch {}
            }
            if ($resp.IsSuccessStatusCode) {
                return @{
                    Ok         = $true
                    StatusCode = $statusCode
                    Data       = $parsed
                    Error      = ""
                }
            }
            return @{
                Ok         = $false
                StatusCode = $statusCode
                Data       = $parsed
                Error      = ("HTTP {0}" -f $statusCode)
            }
        } finally {
            $resp.Dispose()
        }
    } catch {
        $ex = $_.Exception
        while ($null -ne $ex.InnerException) {
            $ex = $ex.InnerException
        }
        return @{
            Ok         = $false
            StatusCode = 0
            Data       = $null
            Error      = $ex.Message
        }
    } finally {
        $cts.Dispose()
        $reqMsg.Dispose()
    }
}

function Invoke-AgentHttpJson {
    param(
        [string]$Method,
        [string]$Path,
        [hashtable]$Body = $null,
        [int]$TimeoutSec = $script:HttpTimeoutSec
    )

    $url = $script:ServerBase + $Path

    if ($script:IsPsCore -and ($null -ne $script:PinnedHttpClient)) {
        return (Invoke-PinnedPs7HttpJson -Method $Method -Url $url -Body $Body -TimeoutSec $TimeoutSec)
    }

    $params = @{
        Uri             = $url
        Method          = $Method
        TimeoutSec      = $TimeoutSec
        Headers         = @{ "Accept" = "application/json" }
        UseBasicParsing = $true
        ErrorAction     = "Stop"
    }

    if ($null -ne $Body) {
        $json = $Body | ConvertTo-Json -Compress -Depth 4
        $params["Body"] = [System.Text.Encoding]::UTF8.GetBytes($json)
        $params["ContentType"] = "application/json; charset=utf-8"
    }

    if ($script:IsPsCore -and $script:IsHttps -and $script:AllowInsecure) {
        $params["SkipCertificateCheck"] = $true
    }

    try {
        $resp = Invoke-WebRequest @params
        $rawText = ""
        if ((-not $script:IsPsCore) -and ($null -ne $resp.RawContentStream)) {
            $resp.RawContentStream.Position = 0
            $reader = New-Object System.IO.StreamReader($resp.RawContentStream, [System.Text.Encoding]::UTF8)
            try {
                $rawText = $reader.ReadToEnd()
            } finally {
                $reader.Dispose()
            }
        } else {
            $rawText = [string]$resp.Content
        }

        $parsed = $null
        if (-not [string]::IsNullOrWhiteSpace($rawText)) {
            $parsed = $rawText | ConvertFrom-Json
        }
        return @{
            Ok         = $true
            StatusCode = [int]$resp.StatusCode
            Data       = $parsed
            Error      = ""
        }
    } catch {
        $errRecord = $_
        $statusCode = 0
        $errBodyText = ""

        if ($null -ne $errRecord.Exception -and $null -ne $errRecord.Exception.Response) {
            $errResp = $errRecord.Exception.Response
            try {
                $statusCode = [int]$errResp.StatusCode
            } catch {
                try { $statusCode = [int]$errResp.StatusCode.value__ } catch {}
            }
            if (-not $script:IsPsCore) {
                try {
                    $stream = $errResp.GetResponseStream()
                    if ($null -ne $stream) {
                        $sr = New-Object System.IO.StreamReader($stream, [System.Text.Encoding]::UTF8)
                        try { $errBodyText = $sr.ReadToEnd() } finally { $sr.Dispose() }
                    }
                } catch {
                }
            }
        }
        if ([string]::IsNullOrWhiteSpace($errBodyText) -and $null -ne $errRecord.ErrorDetails) {
            $errBodyText = [string]$errRecord.ErrorDetails.Message
        }

        $errData = $null
        if (-not [string]::IsNullOrWhiteSpace($errBodyText)) {
            try { $errData = $errBodyText | ConvertFrom-Json } catch {}
        }

        $errMsg = if ($null -ne $errRecord.Exception) { $errRecord.Exception.Message } else { [string]$errRecord }
        return @{
            Ok         = $false
            StatusCode = $statusCode
            Data       = $errData
            Error      = $errMsg
        }
    }
}

function Register-ScreenAgent {
    $found = Find-SupportedBrowser -ExplicitPath $script:ExplicitBrowser
    $plat = Get-AgentPlatform
    $payload = @{
        name     = $script:AgentName
        code     = $script:PairCode
        platform = $plat
        browser  = $found.Name
    }
    if (-not [string]::IsNullOrWhiteSpace($script:CurrentScreenId)) {
        $payload["screen_id"] = $script:CurrentScreenId
    }

    $res = Invoke-AgentHttpJson -Method "POST" -Path "/screen/agent/register" -Body $payload -TimeoutSec $script:HttpTimeoutSec
    if (-not $res.Ok) {
        return $res
    }
    $data = $res.Data
    if ($null -eq $data -or (-not $data.ok)) {
        $errCode = if ($null -ne $data -and $data.error) { [string]$data.error } else { "register_failed" }
        $msg = if ($null -ne $data -and $data.message) { [string]$data.message } else { $errCode }
        $sc = if ($errCode -eq "invalid_pair_code") { 401 } else { $res.StatusCode }
        return @{ Ok = $false; StatusCode = $sc; Data = $data; Error = $msg }
    }

    $newSid = if ($data.screen_id) { [string]$data.screen_id } else { $script:CurrentScreenId }
    $sidChanged = (-not [string]::IsNullOrWhiteSpace($newSid)) -and ($newSid -ne $script:CurrentScreenId)
    $script:CurrentScreenId = $newSid
    if ($data.name) { $script:AgentName = [string]$data.name }
    $script:AgentToken = [string]$data.agent_token

    if ($sidChanged -or $script:PairCodeUnsaved) {
        # The robot binds screen_id to this code: losing it would lock this PC out.
        Save-ConfigIfConfigured
        $script:PairCodeUnsaved = $false
    }

    $browserLabel = if (-not [string]::IsNullOrWhiteSpace($found.Name)) { $found.Name } else { "未检测到" }
    Write-AgentLog ("已上线待机: {0} (screen_id={1}, platform={2}, browser={3}) — 桌面保持干净，等待连接..." -f $script:AgentName, $script:CurrentScreenId, $plat, $browserLabel)
    return @{ Ok = $true; StatusCode = 200; Data = $data; Error = "" }
}

function Send-AgentStatus {
    param(
        [string]$Status,
        [string]$ErrorText = "",
        [string]$BrowserName = ""
    )
    if ([string]::IsNullOrWhiteSpace($script:CurrentScreenId) -or [string]::IsNullOrWhiteSpace($script:AgentToken)) {
        return
    }
    $payload = @{
        screen_id = $script:CurrentScreenId
        token     = $script:AgentToken
        status    = $Status
    }
    if (-not [string]::IsNullOrWhiteSpace($ErrorText)) {
        $payload["error"] = $ErrorText
    }
    if (-not [string]::IsNullOrWhiteSpace($BrowserName)) {
        $payload["browser"] = $BrowserName
    }
    $res = Invoke-AgentHttpJson -Method "POST" -Path "/screen/agent/status" -Body $payload -TimeoutSec $script:HttpTimeoutSec
    if ((-not $res.Ok) -and ($res.StatusCode -eq 401)) {
        $script:AgentToken = ""
    }
}

function Invoke-UnregisterAgent {
    if ([string]::IsNullOrWhiteSpace($script:CurrentScreenId) -or [string]::IsNullOrWhiteSpace($script:AgentToken)) {
        return
    }
    $payload = @{
        screen_id = $script:CurrentScreenId
        token     = $script:AgentToken
    }
    try {
        [void](Invoke-AgentHttpJson -Method "POST" -Path "/screen/agent/unregister" -Body $payload -TimeoutSec $script:UnregisterTimeoutSec)
    } catch {
    }
}

function Invoke-AgentPoll {
    $sidEsc = [System.Uri]::EscapeDataString($script:CurrentScreenId)
    $tokEsc = [System.Uri]::EscapeDataString($script:AgentToken)
    $path = "/screen/agent/poll?screen_id={0}&token={1}&timeout={2}" -f $sidEsc, $tokEsc, $script:PollTimeoutSec
    return (Invoke-AgentHttpJson -Method "GET" -Path $path -TimeoutSec $script:PollHttpTimeoutSec)
}

function Invoke-AgentCommand {
    param($Command)
    if ($null -eq $Command -or [string]::IsNullOrWhiteSpace([string]$Command.cmd)) {
        return
    }
    $action = ([string]$Command.cmd).Trim().ToLowerInvariant()
    if ($action -eq "open") {
        $relPath = if ($Command.path) { [string]$Command.path } else { "/screen" }
        Write-AgentLog "收到投屏连接指令，正在启动独立全屏窗口..."
        $launch = Open-IsolatedBrowser -RelativePath $relPath
        if ($launch.Ok) {
            Write-AgentLog ("全屏窗口已启动 ({0})" -f $launch.Browser)
            Send-AgentStatus -Status "opened" -BrowserName $launch.Browser
        } else {
            Write-AgentLog ("无法打开全屏窗口: {0}" -f $launch.Error)
            Send-AgentStatus -Status "error" -ErrorText $launch.Error -BrowserName $launch.Browser
        }
    } elseif ($action -eq "close") {
        Write-AgentLog "收到断开指令，正在关闭全屏窗口并恢复桌面..."
        Close-IsolatedBrowser
        Send-AgentStatus -Status "closed"
        Write-AgentLog "已恢复待机状态"
    }
}

# ── Entry point ───────────────────────────────────────────────────────────────

if ($Uninstall) {
    $uRes = Uninstall-ScreenAutoStart
    if ($uRes.Removed.Length -gt 0) {
        Write-AgentLog ("已卸载开机自启动并清理本地文件: {0}" -f ($uRes.Removed -join ", "))
    } else {
        Write-AgentLog "未发现已安装的开机自启动项或本地配置目录，无需清理。"
    }
    exit 0
}

$installDir = Get-DefaultInstallDir
$cfgObj = $null

if (-not [string]::IsNullOrWhiteSpace($ConfigFile)) {
    if (-not (Test-Path -LiteralPath $ConfigFile -PathType Leaf)) {
        Write-AgentLog ("错误: 指定的配置文件不存在: {0}" -f $ConfigFile)
        exit 2
    }
    try {
        $cfgObj = Read-AgentConfig -Path $ConfigFile
        $script:PersistConfigPath = $ConfigFile
    } catch {
        Write-AgentLog ("错误: 读取配置文件失败 ({0}): {1}" -f $ConfigFile, $_.Exception.Message)
        exit 2
    }
} elseif (-not $NoAutoStart) {
    $defaultCfgPath = Join-Path $installDir "config.json"
    if (Test-Path -LiteralPath $defaultCfgPath -PathType Leaf) {
        try {
            $cfgObj = Read-AgentConfig -Path $defaultCfgPath
            $script:PersistConfigPath = $defaultCfgPath
        } catch {
            $cfgObj = $null
        }
    }
}

$cliServer = if (-not [string]::IsNullOrWhiteSpace($Server)) { $Server.Trim().TrimEnd("/") } else { "" }
$cfgServer = if ($null -ne $cfgObj -and $cfgObj.server) { ([string]$cfgObj.server).Trim().TrimEnd("/") } else { "" }
$script:ServerBase = if (-not [string]::IsNullOrWhiteSpace($cliServer)) { $cliServer } else { $cfgServer }

if (-not ($script:ServerBase.ToLowerInvariant().StartsWith("http://") -or $script:ServerBase.ToLowerInvariant().StartsWith("https://"))) {
    Write-AgentLog "错误: -Server 必须以 http:// 或 https:// 开头（或通过 -ConfigFile 提供）"
    exit 2
}

$sameServer = [string]::IsNullOrWhiteSpace($cliServer) -or ($cliServer -eq $cfgServer)
$defaultName = if ($null -ne $cfgObj -and -not [string]::IsNullOrWhiteSpace([string]$cfgObj.name)) {
    ([string]$cfgObj.name).Trim()
} else {
    Get-DefaultHostName
}
$nameExplicit = $PSBoundParameters.ContainsKey("Name") -and (-not [string]::IsNullOrWhiteSpace($Name))
$script:AgentName = if ($nameExplicit) { $Name.Trim() } else { $defaultName }

$script:CurrentScreenId = if (-not [string]::IsNullOrWhiteSpace($ScreenId)) {
    $ScreenId.Trim()
} elseif ($null -ne $cfgObj -and $cfgObj.screen_id) {
    ([string]$cfgObj.screen_id).Trim()
} else {
    ""
}

$script:PairCode = if ($PSBoundParameters.ContainsKey("Code")) {
    $Code.Trim()
} elseif ($sameServer -and $null -ne $cfgObj -and $cfgObj.code) {
    ([string]$cfgObj.code).Trim()
} else {
    ""
}
$script:PairCodeUnsaved = [string]::IsNullOrWhiteSpace($script:PairCode)
if ($script:PairCodeUnsaved) { $script:PairCode = New-PairCode }

$script:ExplicitBrowser = if (-not [string]::IsNullOrWhiteSpace($Browser)) {
    $Browser.Trim()
} elseif ($null -ne $cfgObj -and $cfgObj.browser) {
    ([string]$cfgObj.browser).Trim()
} else {
    ""
}

$rawCertSha = if (-not [string]::IsNullOrWhiteSpace($CertSha256)) {
    $CertSha256
} elseif ($sameServer -and $null -ne $cfgObj -and $cfgObj.cert_sha256) {
    [string]$cfgObj.cert_sha256
} else {
    ""
}

$rawSpkiSha = if (-not [string]::IsNullOrWhiteSpace($SpkiSha256)) {
    $SpkiSha256
} elseif ($sameServer -and $null -ne $cfgObj -and $cfgObj.spki_sha256) {
    [string]$cfgObj.spki_sha256
} else {
    ""
}

$script:AllowInsecure = [bool]$Insecure -or ($sameServer -and $null -ne $cfgObj -and [bool]$cfgObj.insecure)
$script:IsHttps = $script:ServerBase.ToLowerInvariant().StartsWith("https://")

try {
    $script:PinnedCertSha256 = Normalize-CertSha256 -Raw $rawCertSha
    $script:PinnedSpkiSha256 = Normalize-SpkiSha256 -Raw $rawSpkiSha
} catch {
    Write-AgentLog ("参数错误: {0}" -f $_.Exception.Message)
    exit 2
}

$interactiveSetup = (-not $Background) -and (-not $AutoStart) -and (-not $NoAutoStart) -and (Test-InteractiveConsole)
$wantAutoStart = [bool]$AutoStart

if ($interactiveSetup) {
    if (-not $nameExplicit) {
        $enteredName = Read-Host ("请输入此电脑屏幕名称 [默认: {0}]" -f $script:AgentName)
        if (-not [string]::IsNullOrWhiteSpace($enteredName)) {
            $script:AgentName = $enteredName.Trim()
        }
    }
    $ans = Read-Host "是否设为开机自启动（后台静默待机，以后开机自动连接机器人）？[Y/n]"
    $ansNorm = if ($null -ne $ans) { $ans.Trim().ToLowerInvariant() } else { "" }
    $wantAutoStart = ($ansNorm -eq "" -or $ansNorm -eq "y" -or $ansNorm -eq "yes")
}

try {
    Enable-TlsSupport
} catch {
    Write-AgentLog ("初始化 TLS 证书校验失败: {0}" -f $_.Exception.Message)
    exit 2
}

if ($script:IsHttps) {
    if (-not [string]::IsNullOrWhiteSpace($script:PinnedCertSha256)) {
        Write-AgentLog ("TLS 模式: 已启用证书指纹固定 (SHA-256={0}...)" -f $script:PinnedCertSha256.Substring(0, 16))
    } elseif ($script:AllowInsecure) {
        Write-AgentLog "警告: 已启用 -Insecure，将跳过 HTTPS 证书校验与浏览器证书检查（仅限可信局域网临时调试）！"
    } else {
        Write-AgentLog "TLS 模式: 严格系统 CA 校验（若机器人使用自签名证书，请提供 -CertSha256）"
    }
}

$initialBrowser = Find-SupportedBrowser -ExplicitPath $script:ExplicitBrowser
if (-not [string]::IsNullOrWhiteSpace($initialBrowser.Path)) {
    Write-AgentLog ("已检测到浏览器: {0} ({1})" -f $initialBrowser.Name, $initialBrowser.Path)
} else {
    if (-not [string]::IsNullOrWhiteSpace($script:ExplicitBrowser)) {
        Write-AgentLog ("警告: 指定的浏览器不存在 ({0})" -f $script:ExplicitBrowser)
    } else {
        Write-AgentLog ("警告: {0}，待机可注册但连接时将回报错误" -f $script:NoBrowserError)
    }
}

if (-not $Background) {
    Write-AgentLog ("本机配对码: {0}（填到机器人 remote_screen 卡片设置的「配对码」，再点击配对按钮）" -f $script:PairCode)
}

if ($wantAutoStart) {
    # Try one initial registration so robot-assigned screen_id is persisted into config.json.
    $initReg = Register-ScreenAgent
    if (-not $initReg.Ok) {
        Write-AgentLog ("提示: 首次连接尚未就绪 ({0})，后台代理启动后会自动持续重连。" -f $initReg.Error)
    }

    $installInfo = $null
    try {
        $installInfo = Install-ScreenAutoStart -ConfigData (Get-CurrentConfigHashtable) -InstallDir $installDir
        $script:PersistConfigPath = $installInfo.ConfigPath
        Write-AgentLog ("已开启开机自启动: {0}" -f $installInfo.AutoStartArtifact)
        Write-AgentLog ("配置已保存至: {0}" -f $installInfo.ConfigPath)
        Write-AgentLog ('如需取消开机自启动并卸载，请运行: powershell -NoProfile -ExecutionPolicy Bypass -File "{0}" -Uninstall' -f $installInfo.InstalledScript)
    } catch {
        Write-AgentLog ("警告: 安装开机自启动失败 ({0})，将继续在当前窗口待机。" -f $_.Exception.Message)
        $wantAutoStart = $false
    }

    if ($wantAutoStart -and $interactiveSetup -and $null -ne $installInfo) {
        try {
            $bgPid = Start-BackgroundAgentProcess -InstalledScript $installInfo.InstalledScript -ConfigPath $installInfo.ConfigPath
            Write-AgentLog ("已在后台静默启动待机代理 (PID={0})。记下配对码 {1} 后即可关闭此窗口。" -f $bgPid, $script:PairCode)
            Restore-TlsSupport
            exit 0
        } catch {
            Write-AgentLog ("警告: 后台拉起失败 ({0})，将在当前窗口继续保持待机（请最小化不要关闭）。" -f $_.Exception.Message)
        }
    }
}

if ((-not $Background) -and (-not $wantAutoStart)) {
    Write-AgentLog "当前以一次性待机模式运行，请最小化此窗口保持在线（关闭窗口将停止待机）。"
}

if ($Background -or (-not [string]::IsNullOrWhiteSpace($script:PersistConfigPath))) {
    $script:PidFilePath = Join-Path $installDir "agent.pid"
    Write-OwnPidFile -PidPath $script:PidFilePath
}

Write-AgentLog ("正在连接机器人 {0} ..." -f $script:ServerBase)
$backoff = $script:BackoffMinSec

try {
    while ($true) {
        if (Test-ManualBrowserClose) {
            Write-AgentLog "检测到全屏窗口已被手动关闭，已清理临时目录并恢复待机"
            Send-AgentStatus -Status "closed"
        }

        if ([string]::IsNullOrWhiteSpace($script:AgentToken)) {
            $reg = Register-ScreenAgent
            if ($reg.Ok) {
                $backoff = $script:BackoffMinSec
            } else {
                if ($reg.StatusCode -eq 401) {
                    $msg = if ($null -ne $reg.Data -and $reg.Data.message) { [string]$reg.Data.message } else { "配对码无效" }
                    Write-AgentLog ("注册被拒绝: {0}，{1} 秒后重试..." -f $msg, $backoff)
                } elseif ($reg.StatusCode -gt 0) {
                    Write-AgentLog ("注册失败 (HTTP {0})，{1} 秒后重试..." -f $reg.StatusCode, $backoff)
                } else {
                    Write-AgentLog ("无法连接机器人 ({0})，{1} 秒后重试..." -f $reg.Error, $backoff)
                }
                Start-Sleep -Seconds $backoff
                $backoff = [Math]::Min($backoff * 2, $script:BackoffMaxSec)
                continue
            }
        }

        $poll = Invoke-AgentPoll
        if (-not $poll.Ok) {
            if ($poll.StatusCode -eq 401) {
                Write-AgentLog "会话已失效（可能机器人已重启），正在自动重新注册..."
                $script:AgentToken = ""
                $backoff = $script:BackoffMinSec
                continue
            }
            if ($poll.StatusCode -gt 0) {
                Write-AgentLog ("轮询失败 (HTTP {0})，{1} 秒后重试..." -f $poll.StatusCode, $backoff)
            } else {
                Write-AgentLog ("网络中断 ({0})，{1} 秒后重连..." -f $poll.Error, $backoff)
            }
            Start-Sleep -Seconds $backoff
            $backoff = [Math]::Min($backoff * 2, $script:BackoffMaxSec)
            continue
        }

        $pollData = $poll.Data
        if ($null -eq $pollData -or (-not $pollData.ok)) {
            if ($null -ne $pollData -and ([string]$pollData.error) -eq "unauthorized") {
                Write-AgentLog "会话已失效（可能机器人已重启），正在自动重新注册..."
                $script:AgentToken = ""
                $backoff = $script:BackoffMinSec
                continue
            }
            Write-AgentLog ("轮询返回异常，{0} 秒后重试..." -f $backoff)
            Start-Sleep -Seconds $backoff
            $backoff = [Math]::Min($backoff * 2, $script:BackoffMaxSec)
            continue
        }

        $backoff = $script:BackoffMinSec
        if ($null -ne $pollData.command) {
            Invoke-AgentCommand -Command $pollData.command
        } elseif (Test-ManualBrowserClose) {
            Write-AgentLog "检测到全屏窗口已被手动关闭，已清理临时目录并恢复待机"
            Send-AgentStatus -Status "closed"
        }
    }
} finally {
    Write-AgentLog "正在退出，清理浏览器窗口并注销代理..."
    Close-IsolatedBrowser
    Invoke-UnregisterAgent
    Clear-OwnPidFile -PidPath $script:PidFilePath
    Restore-TlsSupport
    Write-AgentLog "已安全退出"
}
