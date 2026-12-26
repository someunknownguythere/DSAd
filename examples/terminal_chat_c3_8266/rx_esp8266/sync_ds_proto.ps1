<#
.SYNOPSIS
  Đồng bộ mã nguồn thư viện DSAd (components/ds_proto/) sang rx_esp8266/src/
  để Arduino CLI / Arduino IDE biên dịch sạch cho ESP8266 mà không nhân đôi code.
#>
$ErrorActionPreference = 'Stop'

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot  = Resolve-Path (Join-Path $ScriptDir '..\..\..')
$DstDir    = Join-Path $ScriptDir 'src'

if (Test-Path $DstDir) {
    Remove-Item -Recurse -Force $DstDir
}
New-Item -ItemType Directory -Force -Path $DstDir | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $DstDir 'hal') | Out-Null

# Sao chép các public header của thư viện ds_proto
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\include\*.h') $DstDir

# Sao chép lõi giao thức (loại trừ HAL của ESP-IDF và Mock)
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\src\*.h') $DstDir
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\src\*.c') $DstDir

# Sao chép hợp đồng HAL và triển khai riêng cho ESP8266
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\src\hal\ds_hal.h') $DstDir
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\src\hal\ds_hal_esp8266.c') $DstDir

# Tạo file chuyển tiếp src/hal/ds_hal.h -> ../ds_hal.h cho các file include "hal/ds_hal.h"
Set-Content -Path (Join-Path $DstDir 'hal\ds_hal.h') -Value "#pragma once`r`n#include `"../ds_hal.h`"`r`n" -Encoding Ascii

Write-Host "Synced DSAd library (ESP8266 HAL) into $DstDir"
