#Requires -Version 7.3
# Use WCH GCC 8.2 from PATH, or pass -ToolchainBin <path to its bin directory>.
[CmdletBinding(DefaultParameterSetName='RGB')]
param(
    [string]$ToolchainBin = (Split-Path (Get-Command riscv-none-embed-gcc.exe -ErrorAction Stop).Source),
    [Parameter(ParameterSetName='RGB')][switch]$CsHigh,
    [Parameter(ParameterSetName='Monitor')][switch]$Hub
)

$ErrorActionPreference = 'Stop'
$PSNativeCommandUseErrorActionPreference = $true
$prefix = Join-Path (Resolve-Path -LiteralPath $ToolchainBin) 'riscv-none-embed-'
$name = if ($Hub) { 'CH32V305CCT6_HUB_METER' }
        elseif ($CsHigh) { 'CH32V305CCT6_LCD_RGB_CS_HIGH' }
        else { 'CH32V305CCT6_LCD_RGB_V2' }
Push-Location "$PSScriptRoot/.."
try {
    # Keep the MRS image intact. Use standard RV32IMAC so the delivered bytes
    # can also run under tests/check_lcd_rgb.py without WCH XW extensions.
    New-Item -ItemType Directory -Force -Path obj | Out-Null
    $sources = @(
        'Startup/startup_ch32v30x_D8C.S', 'Core/core_riscv.c', 'Debug/debug.c',
        'User/system_ch32v30x.c', 'User/ch32v30x_it.c', 'User/main.c',
        'User/bsp_lcd.c', 'User/bsp_power.c', 'Peripheral/src/ch32v30x_gpio.c',
        'Peripheral/src/ch32v30x_spi.c', 'Peripheral/src/ch32v30x_rcc.c',
        'Peripheral/src/ch32v30x_tim.c'
    )
    $flags = @(
        '-march=rv32imac', '-mabi=ilp32', '-msave-restore', '-Os', '-std=gnu99',
        '-fsigned-char', '-ffunction-sections', '-fdata-sections', '-fno-common',
        '-Wunused', '-Wuninitialized', '-Werror',
        '-IDebug', '-ICore', '-IUser', '-IPeripheral/inc', '-IStartup',
        '-T', 'Ld/Link.ld', '-nostartfiles', '-Wl,--gc-sections',
        '--specs=nano.specs', '--specs=nosys.specs'
    )
    if ($Hub) {
        $flags += '-DLCD_RGB_TEST=0'
        $sources += @(
            'User/bsp_adc.c', 'User/hub_meter.c', 'User/hub_guard.c', 'User/hub_display.c',
            'User/hub_vibration.c', 'User/hub_calibration.c', 'User/hub_store.c',
            'Peripheral/src/ch32v30x_exti.c', 'Peripheral/src/ch32v30x_flash.c',
            'Peripheral/src/ch32v30x_adc.c', 'Peripheral/src/ch32v30x_opa.c',
            'Peripheral/src/ch32v30x_dma.c'
        )
    } else {
        $flags += '-DLCD_RGB_TEST=1'
        if ($CsHigh) { $flags += '-DLCD_TEST_CS_ACTIVE_HIGH=1' }
    }
    & "$($prefix)gcc.exe" @flags @sources -o "obj/$name.elf"
    & "$($prefix)objcopy.exe" -O binary "obj/$name.elf" "firmware/$name.bin"
    & "$($prefix)objcopy.exe" -O ihex --change-addresses=0x08000000 "obj/$name.elf" "firmware/$name.hex"
    & "$($prefix)size.exe" "obj/$name.elf"
} finally {
    Pop-Location
}
