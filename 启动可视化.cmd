@echo off
if "%~1"=="" (
 start "" "%~dp0build\local-msvc\Release\paper_sss_viewer.exe"
) else (
 start "" "%~dp0build\local-msvc\Release\paper_sss_viewer.exe" --scene "%~1"
)
