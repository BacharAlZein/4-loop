@echo off
rem Morphobot FYP2 deliverable: the v3 rescue simulation with the real AI models in the loop.
rem Opens the browser at http://127.0.0.1:8765/ . Close this window (or press Ctrl+C) to stop.
cd /d "%~dp0"
python scripts\sim_ai_server.py %*
pause
