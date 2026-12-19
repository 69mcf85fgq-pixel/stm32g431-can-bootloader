param(
    [switch]$SampleOnly,
    [switch]$ImuOnly,
    [switch]$WideOnly,
    [switch]$InventoryOnly,
    [string]$Cube = "$HOME\STM32Cube\Repository\STM32Cube_FW_G4_V1.6.2",
    [string]$Gnu = $env:ARM_GNU_BIN
)
$ErrorActionPreference='Stop'
if (!$Gnu) { throw 'Specify -Gnu or set ARM_GNU_BIN to the ARM GCC bin directory.' }
Push-Location -LiteralPath (Split-Path -Parent $PSScriptRoot)
try {
    [void][IO.Directory]::CreateDirectory((Join-Path $PWD 'build\ab'))
    $drv="$Cube\Drivers"
    $rt="$Cube\Middlewares\Third_Party\FreeRTOS\Source"
    $port="$rt\portable\GCC\ARM_CM4F"
    $baseFlags=@('-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-Os','-g','-ffreestanding','-ffunction-sections','-fdata-sections',
        '-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-parameter','-DSTM32G431xx','-Ifirmware','-Iboot',
        "-I$drv\CMSIS\Include","-I$drv\CMSIS\Device\ST\STM32G4xx\Include","-I$drv\STM32G4xx_HAL_Driver\Inc",
        "-I$rt\include","-I$port",'firmware/staging.c','-nostartfiles','-nostdlib')
    function Build-NodeImage([string]$Part,[string]$Base,[string]$ImageId){
        $stem="build/ab/$Part"
        $params=$baseFlags.Clone()
        $format='bin'
        if($Part -eq 'boot'){
            $params+=@('boot/loader.c','boot/policy.c')
        }else{
            $format='raw'
            if($Part -eq 'inventory-b'){$params+=@('-DSAMPLE_APP','-DIMU_APP','-DIMU_WIDE','-DSLOT_INVENTORY')}
            if($Part -eq 'wide-a'){$params+=@('-DSAMPLE_APP','-DIMU_APP','-DIMU_WIDE')}
            if($Part -eq 'imu-b'){$params+=@('-DSAMPLE_APP','-DIMU_APP')}
            if($Part -eq 'sample-a'){$params+='-DSAMPLE_APP'}
            $params+=@('-DAB_APP',"-DAPP_BASE=$Base","-DAPP_IMAGE=$ImageId","$rt\tasks.c","$rt\list.c","$rt\queue.c","$port\port.c",
                'firmware/main.c',"$drv\STM32G4xx_HAL_Driver\Src\stm32g4xx_hal_fdcan.c")
        }
        $link=[IO.File]::ReadAllText((Join-Path $PWD 'boot/flash.ld')).Replace('ORIGIN_CODE',$Base)
        [IO.File]::WriteAllText((Join-Path $PWD "$stem.ld"),$link,[Text.UTF8Encoding]::new($false))
        $params+=@("-Wl,--gc-sections,-Map=$stem.map","-T$stem.ld",'-Wl,--start-group','-lc','-lgcc','-Wl,--end-group','-o',"$stem.elf")
        & "$Gnu\arm-none-eabi-gcc.exe" @params
        if($LASTEXITCODE){throw "$Part compilation failed"}
        & "$Gnu\arm-none-eabi-objcopy.exe" -O binary "$stem.elf" "$stem.$format"
        if($LASTEXITCODE){throw "$Part objcopy failed"}
        & "$Gnu\arm-none-eabi-size.exe" "$stem.elf"
    }
    if($InventoryOnly){
        if($SampleOnly -or $ImuOnly -or $WideOnly){throw 'Pick one build target'}
        Build-NodeImage inventory-b 0x08011800 0x00010700
        python boot/pack.py --inventory-only
        if($LASTEXITCODE){throw 'inventory package validation failed'}
        return
    }
    if($WideOnly){
        if($SampleOnly -or $ImuOnly){throw 'Pick one build target'}
        Build-NodeImage wide-a 0x08004000 0x00010600
        python boot/pack.py --wide-only
        if($LASTEXITCODE){throw 'wide package validation failed'}
        return
    }
    if($ImuOnly){
        if($SampleOnly){throw 'Pick one build target'}
        Build-NodeImage imu-b 0x08011800 0x00010500
        python boot/pack.py --imu-only
        if($LASTEXITCODE){throw 'IMU package validation failed'}
        return
    }
    if($SampleOnly){
        Build-NodeImage sample-a 0x08004000 0x00010400
        python boot/pack.py --sample-only
        if($LASTEXITCODE){throw 'sample package validation failed'}
        return
    }
    Build-NodeImage boot 0x08000000 0
    Build-NodeImage app-a 0x08004000 0x00010200
    Build-NodeImage app-b 0x08011800 0x00010300
    Build-NodeImage sample-a 0x08004000 0x00010400
    Build-NodeImage imu-b 0x08011800 0x00010500
    Build-NodeImage wide-a 0x08004000 0x00010600
    Build-NodeImage inventory-b 0x08011800 0x00010700
    python boot/pack.py
    if($LASTEXITCODE){throw 'package validation failed'}
} finally {Pop-Location}
