@echo off
cd /d "%~dp0"
echo Dang mo mo hinh ALBERT_DOG trong MuJoCo 4.0.1 Simulate...
start "" "%~dp0mujoco-4.0.1-windows-x86_64\bin\simulate.exe" "%~dp0albert_dog.xml"
