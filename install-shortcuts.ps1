# SPDX-License-Identifier: AGPL-3.0-or-later
# Install per-user links only. The optional directories let the offline test
# exercise the same migration in an isolated pair of folders.
[CmdletBinding()]
param(
    [string]$DesktopDirectory = [Environment]::GetFolderPath('DesktopDirectory'),
    [string]$ProgramsDirectory = [Environment]::GetFolderPath('Programs')
)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath $PSScriptRoot).Path
$exe = Join-Path $root 'Scan.exe'
$oldExe = Join-Path $root 'InspireFusion.exe'
$previousExe = Join-Path $root 'ScanFoundry.exe'
if (-not (Test-Path -LiteralPath $exe -PathType Leaf) -or
    (Get-Item -LiteralPath $exe).VersionInfo.ProductName -ne 'Scan') {
    throw 'Build Scan.exe in this folder before installing shortcuts.'
}
$shell = New-Object -ComObject WScript.Shell
$locations = [ordered]@{Desktop=$DesktopDirectory; Start=$ProgramsDirectory}
$links = @()
$obsolete = @()
$description = 'Laser scanning, calibration and mesh review for INSPIRE 2'
foreach ($place in $locations.Keys) {
    $directory = (Resolve-Path -LiteralPath $locations[$place]).Path
    $path = Join-Path $directory 'Scan.lnk'
    if (Test-Path -LiteralPath $path) {
        $current = $shell.CreateShortcut($path)
        if ($current.TargetPath -ne $exe -or $current.Arguments) {
            throw "Another installation already owns $path"
        }
    }
    $links += $path
    foreach ($name in @('ScanFoundry','Inspire Fusion','Inspire Fusion - Laser','Inspire Fusion - Calibrate')) {
        $legacy = Join-Path $directory ($name + '.lnk')
        if (-not (Test-Path -LiteralPath $legacy -PathType Leaf)) { continue }
        $link = $shell.CreateShortcut($legacy)
        if ($link.TargetPath -notin @($oldExe,$previousExe,$exe) -or $link.Arguments -notin @('','calibrate')) { continue }
        $obsolete += [pscustomobject]@{Path=$legacy; Place=$place; Name=$name}
    }
}

# Verify both entry points before retiring any older link.
foreach ($path in $links) {
    $link = $shell.CreateShortcut($path)
    if (-not (Test-Path -LiteralPath $path) -or $link.WorkingDirectory -ne $root -or
        $link.Description -ne $description -or ($link.IconLocation -replace ',\s*0$', '') -ne $exe) {
        $link.TargetPath = $exe
        $link.Arguments = ''
        $link.WorkingDirectory = $root
        $link.IconLocation = "$exe,0"
        $link.Description = $description
        $link.WindowStyle = 1
        $link.Save()
    }
    $check = $shell.CreateShortcut($path)
    if ($check.TargetPath -ne $exe -or $check.Arguments -or $check.WorkingDirectory -ne $root) {
        throw "Could not verify $path"
    }
    Write-Output "$path -> $exe"
}

if ($obsolete.Count) {
    $backup = Join-Path $root ('build\shortcut-backups\' + [guid]::NewGuid().ToString('N'))
    New-Item -ItemType Directory -Path $backup -Force | Out-Null
    foreach ($item in $obsolete) {
        $source = (Resolve-Path -LiteralPath $item.Path).Path
        $destination = Join-Path $backup ($item.Place + '-' + $item.Name + '.lnk.bak')
        if ($source -ne $item.Path -or [IO.Path]::GetDirectoryName($destination) -ne $backup) {
            throw 'Unexpected shortcut location.'
        }
        $old = $shell.CreateShortcut($source)
        if ($old.TargetPath -notin @($oldExe,$previousExe,$exe) -or $old.Arguments -notin @('','calibrate')) {
            throw "Shortcut changed during installation: $source"
        }
        Move-Item -LiteralPath $source -Destination $destination
    }
    Write-Output "Previous shortcuts preserved in $backup"
}
