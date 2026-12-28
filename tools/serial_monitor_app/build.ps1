param(
    [switch]$Clean
)

$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$SrcDir = Join-Path $Root 'src'
$AssetsDir = Join-Path $Root 'assets'
$BinDir = Join-Path $Root 'bin'
$Csc = 'C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe'

if (-not (Test-Path $Csc)) {
    throw "Khong tim thay csc.exe tai: $Csc"
}

if ($Clean -and (Test-Path $BinDir)) {
    Remove-Item -Recurse -Force $BinDir
}

New-Item -ItemType Directory -Force -Path $AssetsDir | Out-Null
New-Item -ItemType Directory -Force -Path $BinDir | Out-Null

# 1. Generate crisp multi-size app.ico (16/32/48/256 px PNG-in-ICO)
Add-Type -AssemblyName System.Drawing
$icoPath = Join-Path $AssetsDir 'app.ico'
$sizes = @(16, 32, 48, 256)
$pngStreams = @()
foreach ($sz in $sizes) {
    $bmp = New-Object System.Drawing.Bitmap($sz, $sz)
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
    $g.Clear([System.Drawing.Color]::Transparent)

    $pad = [Math]::Max(1, [int]($sz * 0.06))
    $rect = New-Object System.Drawing.Rectangle($pad, $pad, ($sz - $pad * 2), ($sz - $pad * 2))
    $radius = [int]($sz * 0.22)
    $d = $radius * 2
    $path = New-Object System.Drawing.Drawing2D.GraphicsPath
    $path.AddArc($rect.X, $rect.Y, $d, $d, 180, 90)
    $path.AddArc(($rect.Right - $d), $rect.Y, $d, $d, 270, 90)
    $path.AddArc(($rect.Right - $d), ($rect.Bottom - $d), $d, $d, 0, 90)
    $path.AddArc($rect.X, ($rect.Bottom - $d), $d, $d, 90, 90)
    $path.CloseFigure()

    $bgBrush = New-Object System.Drawing.Drawing2D.LinearGradientBrush(
        $rect,
        [System.Drawing.Color]::FromArgb(14, 165, 233),
        [System.Drawing.Color]::FromArgb(15, 23, 42),
        45.0)
    $g.FillPath($bgBrush, $path)

    $borderPen = New-Object System.Drawing.Pen([System.Drawing.Color]::FromArgb(125, 211, 252), [Math]::Max(1.0, ($sz * 0.04)))
    $g.DrawPath($borderPen, $path)

    # Terminal prompt ">_" glyph
    $penW = [Math]::Max(1.5, ($sz * 0.085))
    $fgPen = New-Object System.Drawing.Pen([System.Drawing.Color]::White, $penW)
    $fgPen.StartCap = [System.Drawing.Drawing2D.LineCap]::Round
    $fgPen.EndCap = [System.Drawing.Drawing2D.LineCap]::Round
    $fgPen.LineJoin = [System.Drawing.Drawing2D.LineJoin]::Round

    $g.DrawLine($fgPen, [float]($sz * 0.26), [float]($sz * 0.34), [float]($sz * 0.46), [float]($sz * 0.50))
    $g.DrawLine($fgPen, [float]($sz * 0.46), [float]($sz * 0.50), [float]($sz * 0.26), [float]($sz * 0.66))
    $g.DrawLine($fgPen, [float]($sz * 0.52), [float]($sz * 0.66), [float]($sz * 0.74), [float]($sz * 0.66))

    $ms = New-Object System.IO.MemoryStream
    $bmp.Save($ms, [System.Drawing.Imaging.ImageFormat]::Png)
    $pngStreams += ,($ms.ToArray())

    $fgPen.Dispose()
    $borderPen.Dispose()
    $bgBrush.Dispose()
    $path.Dispose()
    $g.Dispose()
    $bmp.Dispose()
}

$fs = [System.IO.File]::Create($icoPath)
$bw = New-Object System.IO.BinaryWriter($fs)
# ICONDIR header
$bw.Write([uint16]0) # reserved
$bw.Write([uint16]1) # type: icon
$bw.Write([uint16]$sizes.Count)
$offset = 6 + (16 * $sizes.Count)
for ($i = 0; $i -lt $sizes.Count; $i++) {
    $sz = $sizes[$i]
    $data = $pngStreams[$i]
    $bw.Write([byte]$(if ($sz -ge 256) { 0 } else { $sz }))
    $bw.Write([byte]$(if ($sz -ge 256) { 0 } else { $sz }))
    $bw.Write([byte]0) # colors
    $bw.Write([byte]0) # reserved
    $bw.Write([uint16]1) # planes
    $bw.Write([uint16]32) # bpp
    $bw.Write([uint32]$data.Length)
    $bw.Write([uint32]$offset)
    $offset += $data.Length
}
for ($i = 0; $i -lt $sizes.Count; $i++) {
    $bw.Write($pngStreams[$i])
}
$bw.Close()
$fs.Close()
Copy-Item -Force $icoPath (Join-Path $BinDir 'app.ico')

# 2. Compile SerialMonitorConsole.exe
$conOut = Join-Path $BinDir 'SerialMonitorConsole.exe'
$conSrc = Join-Path $SrcDir 'SerialMonitorConsole.cs'
Write-Host "Building SerialMonitorConsole.exe..."
& $Csc /nologo /target:exe /optimize+ /warn:4 /warnaserror /codepage:65001 /utf8output `
    "/win32icon:$icoPath" `
    "/out:$conOut" `
    /r:System.dll /r:System.Core.dll `
    $conSrc
if ($LASTEXITCODE -ne 0) {
    throw "Build SerialMonitorConsole.exe that bai (exit=$LASTEXITCODE)"
}

# 3. Compile SerialMonitorApp.exe
$appOut = Join-Path $BinDir 'SerialMonitorApp.exe'
$appSrc = Join-Path $SrcDir 'SerialMonitorApp.cs'
$manifest = Join-Path $SrcDir 'app.manifest'
Write-Host "Building SerialMonitorApp.exe..."
& $Csc /nologo /target:winexe /optimize+ /warn:4 /warnaserror /codepage:65001 /utf8output `
    "/win32icon:$icoPath" `
    "/win32manifest:$manifest" `
    "/out:$appOut" `
    /r:System.dll /r:System.Core.dll /r:System.Drawing.dll /r:System.Windows.Forms.dll /r:System.Management.dll `
    $appSrc
if ($LASTEXITCODE -ne 0) {
    throw "Build SerialMonitorApp.exe that bai (exit=$LASTEXITCODE)"
}

Write-Host "=== BUILD OK ==="
Get-Item $conOut, $appOut, $icoPath | Select-Object Name, Length | Format-Table -AutoSize
