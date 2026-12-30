@echo off
setlocal
rem ===========================================================================
rem  Command-line build for RescueCarDemo (STM32H743 + Keil MDK armclang)
rem
rem  NOTE: keep this file pure ASCII. cmd.exe reads .bat with the OEM code page,
rem        and %~dp0 already carries the real (non-ASCII) project path.
rem
rem  These settings mirror the Keil target (RescueCarDemo.uvprojx / .lnp):
rem    Compiler : armclang 6.24   -O0  c99
rem    FPU      : Cortex-M7.fp.sp  (-mfpu=fpv5-sp-d16, single precision)
rem    Library  : microlib
rem  Anything that differs from the .lnp will produce a different image, so
rem  change these only on purpose.
rem
rem  Everything here is LOCAL to this project. It never modifies the Keil
rem  installation or any other project on this machine.
rem ===========================================================================

rem ---- C library selection -------------------------------------------------
rem  1 = microlib      (matches the Keil project / the firmware on the car)
rem  0 = full ISO C standard library
rem      Use 0 if you add code that needs standard-library features microlib
rem      does not provide (e.g. full stdio/printf-family behaviour).
rem  Override from the shell with:  set MICROLIB=0 && build.bat
rem  This flag is LOCAL to this project. It does not touch the Keil
rem  installation, the global toolchain settings, or any other project.
if not defined MICROLIB set MICROLIB=1

rem ---- project root (strip the trailing backslash so -I"dir" stays valid) ---
set PROJRAW=%~dp0
if "%PROJRAW:~-1%"=="\" set PROJRAW=%PROJRAW:~0,-1%
set PROJ=%PROJRAW%

set KEIL=D:\soft\Keil 5\ARM
set DFP=%KEIL%\Packs\Keil\STM32H7xx_DFP\3.1.1
set HAL=%DFP%\Drivers\STM32H7xx_HAL_Driver
set CMSIS=%DFP%\Drivers\CMSIS
set CMSISCORE=%KEIL%\Packs\ARM\CMSIS\6.2.0\CMSIS\Core\Include

set CC=%KEIL%\ARMCLANG\bin\armclang.exe
set AS=%KEIL%\ARMCC\bin\armasm.exe
set LD=%KEIL%\ARMCLANG\bin\armlink.exe
set ELF=%KEIL%\ARMCLANG\bin\fromelf.exe

set OBJ=%PROJ%\Objects

set INCS=-I"%PROJ%" -I"%PROJ%\Bsp" -I"%HAL%\Inc" -I"%CMSIS%\Device\ST\STM32H7xx\Include" -I"%CMSISCORE%"
set CFLAGS=--target=arm-arm-none-eabi -mcpu=cortex-m7 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -std=c99 -O0 -DUSE_HAL_DRIVER -DSTM32H743xx

rem ---- assembler flags (startup file exports __initial_sp only for microlib)
set ASFLAGS=--cpu Cortex-M7.fp.sp
if "%MICROLIB%"=="1" set ASFLAGS=%ASFLAGS% --pd "__MICROLIB SETA 1"

rem ---- linker flags -------------------------------------------------------
set LDFLAGS=--cpu Cortex-M7.fp.sp --strict --scatter "%PROJ%\STM32H743ZI_Demo.sct" --entry Reset_Handler
if "%MICROLIB%"=="1" set LDFLAGS=%LDFLAGS% --library_type=microlib

echo === checking toolchain ===
if not exist "%CC%"  echo ERROR: armclang not found: "%CC%"  & goto :err
if not exist "%AS%"  echo ERROR: armasm  not found: "%AS%"   & goto :err
if not exist "%LD%"  echo ERROR: armlink not found: "%LD%"   & goto :err
if not exist "%ELF%" echo ERROR: fromelf not found: "%ELF%"  & goto :err
if not exist "%DFP%" echo ERROR: DFP pack not found: "%DFP%" & goto :err

if "%MICROLIB%"=="1" (echo === library: microlib ===) else (echo === library: standard C library ===)

if not exist "%OBJ%"           mkdir "%OBJ%"
if not exist "%PROJ%\Listings" mkdir "%PROJ%\Listings"

echo === compiling application ===
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\main.c"              -o "%OBJ%\main.o"              || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\stm32h7xx_it.c"      -o "%OBJ%\stm32h7xx_it.o"      || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\system_stm32h7xx.c"  -o "%OBJ%\system_stm32h7xx.o"  || goto :err

echo === compiling BSP ===
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Bsp\bsp.c"       -o "%OBJ%\bsp.o"       || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Bsp\bsp_clock.c" -o "%OBJ%\bsp_clock.o" || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Bsp\bsp_gpio.c"  -o "%OBJ%\bsp_gpio.o"  || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Bsp\bsp_tim.c"   -o "%OBJ%\bsp_tim.o"   || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Bsp\bsp_spi.c"   -o "%OBJ%\bsp_spi.o"   || goto :err

echo === assembling startup ===
"%AS%" %ASFLAGS% "%PROJ%\startup_stm32h743xx.s" -o "%OBJ%\startup_stm32h743xx.o" || goto :err

echo === compiling Core ===
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Core\safety.c"    -o "%OBJ%\safety.o"    || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Core\claw_geom.c" -o "%OBJ%\claw_geom.o" || goto :err

echo === compiling Driver ===
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Driver\motor.c" -o "%OBJ%\motor.o" || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Driver\servo.c" -o "%OBJ%\servo.o" || goto :err
"%CC%" %CFLAGS% %INCS% -c "%PROJ%\Driver\flash.c" -o "%OBJ%\flash.o" || goto :err

echo === compiling HAL ===
for %%F in (stm32h7xx_hal.c stm32h7xx_hal_cortex.c stm32h7xx_hal_rcc.c stm32h7xx_hal_rcc_ex.c stm32h7xx_hal_gpio.c stm32h7xx_hal_spi.c stm32h7xx_hal_tim.c stm32h7xx_hal_tim_ex.c stm32h7xx_hal_dma.c stm32h7xx_hal_dma_ex.c stm32h7xx_hal_pwr.c stm32h7xx_hal_pwr_ex.c stm32h7xx_hal_flash.c stm32h7xx_hal_flash_ex.c stm32h7xx_hal_uart.c stm32h7xx_hal_uart_ex.c) do (
  echo   %%F
  "%CC%" %CFLAGS% %INCS% -c "%HAL%\Src\%%F" -o "%OBJ%\%%~nF.o" || goto :err
)

echo === linking ===
set LNK="%OBJ%\startup_stm32h743xx.o" "%OBJ%\main.o" "%OBJ%\stm32h7xx_it.o" "%OBJ%\system_stm32h7xx.o" "%OBJ%\bsp.o" "%OBJ%\bsp_clock.o" "%OBJ%\bsp_gpio.o" "%OBJ%\bsp_tim.o" "%OBJ%\bsp_spi.o" "%OBJ%\safety.o" "%OBJ%\claw_geom.o" "%OBJ%\motor.o" "%OBJ%\servo.o" "%OBJ%\flash.o" "%OBJ%\stm32h7xx_hal.o" "%OBJ%\stm32h7xx_hal_cortex.o" "%OBJ%\stm32h7xx_hal_rcc.o" "%OBJ%\stm32h7xx_hal_rcc_ex.o" "%OBJ%\stm32h7xx_hal_gpio.o" "%OBJ%\stm32h7xx_hal_spi.o" "%OBJ%\stm32h7xx_hal_tim.o" "%OBJ%\stm32h7xx_hal_tim_ex.o" "%OBJ%\stm32h7xx_hal_dma.o" "%OBJ%\stm32h7xx_hal_dma_ex.o" "%OBJ%\stm32h7xx_hal_pwr.o" "%OBJ%\stm32h7xx_hal_pwr_ex.o" "%OBJ%\stm32h7xx_hal_flash.o" "%OBJ%\stm32h7xx_hal_flash_ex.o" "%OBJ%\stm32h7xx_hal_uart.o" "%OBJ%\stm32h7xx_hal_uart_ex.o"

rem --info sizes/totals/unused + --symbols mirror the Keil .lnp, so the map
rem carries the per-object size table and the list of removed sections.
"%LD%" %LDFLAGS% --map --symbols --info sizes --info totals --info unused ^
       --list "%PROJ%\Listings\demo.map" -o "%PROJ%\Objects\RescueCarDemo.axf" %LNK% || goto :err

echo === hex/bin ===
"%ELF%" --i32combined "%PROJ%\Objects\RescueCarDemo.axf" --output "%PROJ%\Objects\RescueCarDemo.hex" || goto :err
"%ELF%" --bin "%PROJ%\Objects\RescueCarDemo.axf" --output "%PROJ%\Objects\RescueCarDemo.bin" || goto :err

echo BUILD_OK
exit /b 0

:err
echo BUILD_FAILED
exit /b 1
