@echo off
setlocal EnableDelayedExpansion
pushd "%~dp0"

REM Locate MSYS2 UCRT64 toolchain (checking %MSYS2_ROOT%, standard paths, then PATH)
set "UCRT_BIN="
if defined MSYS2_ROOT (
    if exist "%MSYS2_ROOT%\ucrt64\bin\g++.exe" set "UCRT_BIN=%MSYS2_ROOT%\ucrt64\bin"
)
if not defined UCRT_BIN (
    if exist "C:\msys64\ucrt64\bin\g++.exe" set "UCRT_BIN=C:\msys64\ucrt64\bin"
)
if not defined UCRT_BIN (
    if exist "D:\msys64\ucrt64\bin\g++.exe" set "UCRT_BIN=D:\msys64\ucrt64\bin"
)
if not defined UCRT_BIN (
    for /f "delims=" %%I in ('where g++ 2^>nul') do (
        if not defined UCRT_BIN set "UCRT_BIN=%%~dpI"
    )
)
if defined UCRT_BIN set "PATH=%UCRT_BIN%;%PATH%"

set "EXTRA_CMAKE_ARGS="
if /I "%~1"=="test" (
    set "BUILD_MODE=test"
    shift
) else (
    set "BUILD_MODE=app"
)
:parse_args
if "%~1"=="" goto args_done
set "ARG1=%~1"
shift
set "ARG2=%~1"
if /I "!ARG1:~0,2!"=="-D" (
    if not "!ARG2!"=="" if "!ARG2:~0,1!" neq "-" (
        set "EXTRA_CMAKE_ARGS=!EXTRA_CMAKE_ARGS! !ARG1!=!ARG2!"
        shift
        goto parse_args
    )
)
set "EXTRA_CMAKE_ARGS=!EXTRA_CMAKE_ARGS! "!ARG1!""
goto parse_args
:args_done

if not exist "build\build.ninja" (
    cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release !EXTRA_CMAKE_ARGS!
    if !ERRORLEVEL! neq 0 (
        echo CMake configure failed with error !ERRORLEVEL!
        popd
        exit /b !ERRORLEVEL!
    )
) else if not "!EXTRA_CMAKE_ARGS!"=="" (
    cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release !EXTRA_CMAKE_ARGS!
    if !ERRORLEVEL! neq 0 (
        echo CMake reconfigure failed with error !ERRORLEVEL!
        popd
        exit /b !ERRORLEVEL!
    )
)

if "%BUILD_MODE%"=="test" (
    echo Building and running offline verification suite ^(subhz_tests^)...
    cmake --build build --target subhz_tests
    if !ERRORLEVEL! neq 0 (
        echo Test build failed with error !ERRORLEVEL!
        popd
        exit /b !ERRORLEVEL!
    )
    .\build\subhz_tests.exe
    set "TEST_EXIT=!ERRORLEVEL!"
    popd
    exit /b !TEST_EXIT!
)

echo Building SubHz...
cmake --build build --target SubHz
if !ERRORLEVEL! equ 0 (
    copy /Y "build\SubHz.exe" "SubHz.exe" >nul
    if defined UCRT_BIN (
        if not exist "libraylib.dll" if exist "%UCRT_BIN%\libraylib.dll" copy /Y "%UCRT_BIN%\libraylib.dll" . >nul
        if not exist "glfw3.dll"     if exist "%UCRT_BIN%\glfw3.dll"     copy /Y "%UCRT_BIN%\glfw3.dll" . >nul
    )
    echo Build succeeded: SubHz.exe
) else (
    echo Build failed with error !ERRORLEVEL!
    popd
    exit /b !ERRORLEVEL!
)
popd
endlocal
