# Start the RESQ mission server (run from D:\RESQ). Live map: http://127.0.0.1:8000
Set-Location (Split-Path -Parent $PSScriptRoot)
& .\resq-env\Scripts\python.exe -m uvicorn server.app:app --port 8000
