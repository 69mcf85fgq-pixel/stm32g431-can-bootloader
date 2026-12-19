param(
    [string]$Cube = "$HOME\STM32Cube\Repository\STM32Cube_FW_G4_V1.6.2",
    [string]$Gnu = $env:ARM_GNU_BIN
)
$ErrorActionPreference='Stop'
if (!$Gnu) { throw 'Specify -Gnu or set ARM_GNU_BIN to the ARM GCC bin directory.' }
Push-Location -LiteralPath (Split-Path -Parent $PSScriptRoot)
try {
    [void][IO.Directory]::CreateDirectory((Join-Path $PWD 'build'))
    $drv="$Cube\Drivers"
    $rt="$Cube\Middlewares\Third_Party\FreeRTOS\Source"
    $port="$rt\portable\GCC\ARM_CM4F"
    $argsGcc=@('-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-Os','-g','-ffreestanding','-ffunction-sections','-fdata-sections',
        '-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-parameter','-DSTM32G431xx','-Ifirmware',
        "-I$drv\CMSIS\Include","-I$drv\CMSIS\Device\ST\STM32G4xx\Include","-I$drv\STM32G4xx_HAL_Driver\Inc",
        "-I$rt\include","-I$port","$rt\tasks.c","$rt\list.c","$rt\queue.c","$port\port.c",
        'firmware/main.c','firmware/staging.c',"$drv\STM32G4xx_HAL_Driver\Src\stm32g4xx_hal_fdcan.c",'-nostartfiles','-nostdlib',
        '-Wl,--gc-sections,-Map=build/node.map','-Tfirmware/ram.ld','-Wl,--start-group','-lc','-lgcc','-Wl,--end-group','-o','build/node.elf')
    & "$Gnu\arm-none-eabi-gcc.exe" @argsGcc
    if($LASTEXITCODE){throw 'compile failed'}
    & "$Gnu\arm-none-eabi-objcopy.exe" -O binary build/node.elf build/node.bin
    if($LASTEXITCODE){throw 'objcopy failed'}
    & "$Gnu\arm-none-eabi-size.exe" build/node.elf
    & "$Gnu\arm-none-eabi-objdump.exe" -h build/node.elf | Select-String 'vectors|text|data|bss|diag'
} finally {Pop-Location}
