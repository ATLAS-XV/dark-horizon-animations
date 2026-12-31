@echo off
cd /d "%~dp0"
echo DarkHorizon viewer: http://127.0.0.1:8765/viewer/
start "" http://127.0.0.1:8765/viewer/
python -m http.server 8765
