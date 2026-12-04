@echo off
rem Use py launcher: the WindowsApps python.exe alias silently exits with code 49.
py -3 "%~dp0pitch_gravity.py" %*
