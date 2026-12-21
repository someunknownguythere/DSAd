<#
.SYNOPSIS
  Synchronize shared C sources from components/ds_proto/ and main/bench_pattern.*
  into tools/esp8266_partner/src/ so Arduino CLI / Arduino IDE can build cleanly
  without symlinks or hardcoded absolute paths (zero manual duplication).
#>
$ErrorActionPreference = 'Stop'

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot  = Resolve-Path (Join-Path $ScriptDir '..\..')
$DstDir    = Join-Path $ScriptDir 'src'

if (Test-Path $DstDir) {
    Remove-Item -Recurse -Force $DstDir
}
New-Item -ItemType Directory -Force -Path $DstDir | Out-Null
New-Item -ItemType Directory -Force -Path (Join-Path $DstDir 'hal') | Out-Null

# Copy public headers
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\include\*.h') $DstDir

# Copy core library headers and sources (exclude IDF/mock HAL files)
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\src\*.h') $DstDir
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\src\*.c') $DstDir

# Copy ESP8266 HAL contract + implementation flat into src/ so relative
# #include "ds_types.h" resolves cleanly in Arduino CLI's temp build dir.
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\src\hal\ds_hal.h') $DstDir
Copy-Item -Force (Join-Path $RepoRoot 'components\ds_proto\src\hal\ds_hal_esp8266.c') $DstDir

# Forward src/hal/ds_hal.h -> ../ds_hal.h for files that write #include "hal/ds_hal.h"
Set-Content -Path (Join-Path $DstDir 'hal\ds_hal.h') -Value "#pragma once`r`n#include `"../ds_hal.h`"`r`n" -Encoding Ascii

# Copy shared offset-based pattern generator & report formatter
Copy-Item -Force (Join-Path $RepoRoot 'main\bench_pattern.h') $DstDir
Copy-Item -Force (Join-Path $RepoRoot 'main\bench_pattern.c') $DstDir

Write-Host "Synced ds_proto (ESP8266 HAL) + bench_pattern into $DstDir"
