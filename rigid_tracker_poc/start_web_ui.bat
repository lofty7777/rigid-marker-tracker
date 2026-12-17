@echo off
cd /d "%~dp0"
title Rigid Marker Tracker Web UI
".venv\Scripts\python.exe" web_app.py
if errorlevel 1 pause
