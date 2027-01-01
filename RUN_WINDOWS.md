# Run RESQ on Windows

Needs: Webots R2025a, Python 3.12, and internet the first time the world is opened
(Webots downloads its own furniture, rock, car and human models).

## 1. Unzip into a NEW folder (your old D:\RESQ stays untouched)
PowerShell:

    Expand-Archive "$env:USERPROFILE\Downloads\resq-complete.zip" -DestinationPath D:\RESQ_final
    cd D:\RESQ_final

## 2. Create the Python environment (once)

    py -3.12 -m venv resq-env
    .\resq-env\Scripts\python.exe -m pip install -r requirements.txt

## 3. Check the tests

    .\resq-env\Scripts\python.exe -m pytest tests -q

Expected: 53 passed.

## 4. Tell Webots which Python to use (once)
Webots > Tools > Preferences > General > Python command:

    D:\RESQ_final\resq-env\Scripts\python.exe

## 5. Start the server (keep this window open)

    powershell -ExecutionPolicy Bypass -File .\scripts\start_server.ps1

Open http://127.0.0.1:8000 in the browser.

## 6. Start the simulation
Webots > File > Open World > D:\RESQ_final\worlds\resq_quake.wbt, then press Play.
Click the 3D view before using the camera keys:
1 street, 2 isometric, 3 cutaway, 4 top, 5 follow TERRA, 6 follow SERPENT, 7 follow AERO.

Replay: reload the world (Ctrl+Shift+R).

## If something fails
* Grey or missing models: check the internet connection and reload the world.
* `ModuleNotFoundError` in the Webots console: repeat step 4 and restart Webots.
* Port 8000 busy: close the other server window.
