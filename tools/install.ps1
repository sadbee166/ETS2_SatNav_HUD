param(
    [string] $GameRoot,
    [string] $DocumentsRoot = (Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'Euro Truck Simulator 2'),
    [string] $BundleRoot = $PSScriptRoot,
    [switch] $ReuseCache
)

$ErrorActionPreference = 'Stop'
if (!$GameRoot) {
    $GameRoot = (Read-Host '输入ETS2安装目录').Trim().Trim('"')
}
$BundleRoot = (Resolve-Path -LiteralPath $BundleRoot).Path
$GameRoot = (Resolve-Path -LiteralPath $GameRoot).Path
$executable = Join-Path $GameRoot 'bin/win_x64/eurotrucks2.exe'
if (Get-Process eurotrucks2 -ErrorAction SilentlyContinue) { throw '请先退出 ETS2 再进行安装。' }
$version = (Get-Item -LiteralPath $executable).VersionInfo.ProductVersion
$sdkVersion = ($version.Split('.') | Select-Object -First 2) -join '.'
$sdk = Join-Path $BundleRoot "sdk/$sdkVersion"
$producer = Join-Path $sdk 'ets2la_plugin.dll'
if (!(Test-Path -LiteralPath $producer)) { throw "未提供 ETS2LA SDK $sdkVersion 版本。" }

$native = Join-Path $BundleRoot 'ets2_satnav.dll'
$assets = Join-Path $BundleRoot 'ets2_satnav.scs'
$config = Join-Path $BundleRoot 'ets2_satnav.ini'
$mapPrep = Join-Path $BundleRoot 'MapPrep/MapPrep.dll'
foreach ($artifact in @($native, $assets, $config, $mapPrep)) {
    if (!(Test-Path -LiteralPath $artifact)) { throw "缺少安装包文件：$artifact" }
}

$binDir = Join-Path $GameRoot 'bin/win_x64'
$plugins = Join-Path $binDir 'plugins'
$cacheDir = Join-Path $plugins 'satnav'
$modDir = Join-Path $DocumentsRoot 'mod'
New-Item -ItemType Directory -Path $plugins, $cacheDir, $modDir -Force | Out-Null

$installedSdk = Join-Path $plugins 'ets2la_plugin.dll'
if (Test-Path -LiteralPath $installedSdk) {
    if ((Get-FileHash -LiteralPath $installedSdk).Hash -ne (Get-FileHash -LiteralPath $producer).Hash) {
        throw "已安装的 ETS2LA SDK 与安装包中的 $sdkVersion 版本不匹配。请先更新 SDK 再进行安装。"
    }
} else {
    Copy-Item -LiteralPath $producer -Destination $installedSdk
}

$cache = Join-Path $cacheDir 'navigation.bin'
if ($ReuseCache -and (Test-Path -LiteralPath $cache -PathType Leaf)) {
    Write-Host "正在复用缓存：$cache"
} else {
    Write-Host "正在生成缓存：$cache"
    dotnet $mapPrep $GameRoot $cache
    if ($LASTEXITCODE) { throw '地图数据预处理失败。' }
}

$reader = [IO.BinaryReader]::new([IO.File]::OpenRead($cache))
try {
    if ([Text.Encoding]::ASCII.GetString($reader.ReadBytes(8)) -ne 'ETS2NAV2' -or $reader.ReadUInt32() -eq 0) {
        throw '导航缓存无效。请运行 Deploy-Full.cmd 重新生成缓存。'
    }
} finally {
    $reader.Dispose()
}

function Install-SatNavFile([string] $Source, [string] $Destination) {
    Copy-Item -LiteralPath $Source -Destination $Destination -Force
    if ((Get-FileHash -LiteralPath $Source).Hash -ne (Get-FileHash -LiteralPath $Destination).Hash) {
        throw "文件校验失败：$Destination"
    }
    Write-Host "文件校验通过：$Destination"
}

Install-SatNavFile $native (Join-Path $plugins 'ets2_satnav.dll')
Install-SatNavFile $assets (Join-Path $modDir 'ets2_satnav.scs')
$installedConfig = Join-Path $binDir 'ets2_satnav.ini'
if (!(Test-Path -LiteralPath $installedConfig)) {
    Install-SatNavFile $config $installedConfig
} else {
    Write-Host "保留现有配置：$installedConfig"
}
Write-Host '安装完成。请启动 ETS2，并在 MOD 管理器中启用 ETS2 SatNav Driving Trace。'
