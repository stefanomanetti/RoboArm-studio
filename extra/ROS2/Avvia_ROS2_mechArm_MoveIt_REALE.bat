@echo off
title Avvio ROS2 mechArm - MOVEIT + BRACCIO REALE

echo [1/7] Controllo Docker Desktop...
docker info >nul 2>&1
if not errorlevel 1 goto docker_ok

set "DD="
for /f "delims=" %%i in ('where docker 2^>nul') do if not defined DD set "DD=%%~dpi..\..\Docker Desktop.exe"
if not exist "%DD%" set "DD=%ProgramFiles%\Docker\Docker\Docker Desktop.exe"
if not exist "%DD%" set "DD=%LOCALAPPDATA%\Programs\Docker\Docker\Docker Desktop.exe"
if exist "%DD%" start "" "%DD%"
if not exist "%DD%" echo      Non trovo Docker Desktop: aprilo tu dal menu Start, io aspetto.

echo      Attendo che Docker sia pronto...
:attesa_docker
timeout /t 3 /nobreak >nul
docker info >nul 2>&1
if errorlevel 1 goto attesa_docker

:docker_ok
echo      Docker pronto.

echo [2/7] Avvio server grafico (VcXsrv)...
tasklist /FI "IMAGENAME eq vcxsrv.exe" | find /I "vcxsrv.exe" >nul
if errorlevel 1 start "" "C:\Program Files\VcXsrv\vcxsrv.exe" :0 -multiwindow -clipboard -wgl -ac

echo [3/7] Carico il driver USB in Linux (cdc_acm)...
wsl -d Ubuntu-22.04 -u root modprobe cdc_acm

echo [4/7] Collego il braccio (CH9102) a Linux...
usbipd attach --wsl --hardware-id 1a86:55d4 >nul 2>&1

echo [5/7] Avvio container con accesso USB...
echo      Chiudo eventuali sessioni ROS2 gia' aperte...
docker stop ros2_jazzy_x11 >nul 2>&1
docker restart ros_mecharm >nul
timeout /t 5 /nobreak >nul

set /a tentativi=0
:attesa_porta
docker exec ros_mecharm test -e /dev/ttyACM0
if not errorlevel 1 goto porta_ok
set /a tentativi+=1
if %tentativi% geq 10 goto porta_ko
timeout /t 2 /nobreak >nul
goto attesa_porta

:porta_ko
echo.
echo  ERRORE: il braccio non risulta collegato (/dev/ttyACM0 assente).
echo  Controlla cavo USB e alimentazione del braccio, poi riprova.
pause
exit /b

:porta_ok
echo      Braccio collegato su /dev/ttyACM0.

rem Scrive il nodo ponte (incorporato qui sotto) nel container
echo      Installo il nodo slider_gripper.py (movimento fluido) nel container...
(
echo IyEvdXNyL2Jpbi9lbnYgcHl0aG9uMwoiIiJQb250ZSBNb3ZlSXQgLT4gbWVjaEFybSAyNzAgTTUg
echo cmVhbGUgKFJPUzIpLCBjb24gbW92aW1lbnRvIGZsdWlkby4KCk1vZGFsaXRhJyAocGFyYW1ldHJv
echo ICJtb2RlIik6CiAgZmx1aWRvICAoZGVmYXVsdCkgYXNwZXR0YSBjaGUgbGEgdHJhaWV0dG9yaWEg
echo c2ltdWxhdGEgZmluaXNjYSwgcG9pIGludmlhCiAgICAgICAgICBVTkEgc29sYSBwb3NhIGZpbmFs
echo ZTogaWwgZmlybXdhcmUgZmEgdW4gdW5pY28gbW92aW1lbnRvIG1vcmJpZG8uCiAgc3RyZWFtICBz
echo ZWd1ZSBsYSB0cmFpZXR0b3JpYSBkdXJhbnRlIGwnZXNlY3V6aW9uZSwgbWEgYWwgbWFzc2ltbwog
echo ICAgICAgICAgInJhdGUiIGNvbWFuZGkgYWwgc2Vjb25kbyBlIHNvbG8gc2UgdW4gZ2l1bnRvIGNh
echo bWJpYSBkaSBhbG1lbm8KICAgICAgICAgICJkZWFkYmFuZCIgZ3JhZGkuCgotIC9ncmlwcGVyICAg
echo ICAgICAoc3RkX21zZ3MvSW50MzIpOiAwID0gYXByaSwgMSA9IGNoaXVkaQotIC9ncmlwcGVyX3Zh
echo bHVlICAoc3RkX21zZ3MvSW50MzIpOiBhcGVydHVyYSAwLTEwMAoKQXZ2aW86CiAgcHl0aG9uMyAv
echo cm9vdC9zbGlkZXJfZ3JpcHBlci5weSAtLXJvcy1hcmdzIC1wIHBvcnQ6PS9kZXYvdHR5QUNNMAog
echo IHB5dGhvbjMgL3Jvb3Qvc2xpZGVyX2dyaXBwZXIucHkgLS1yb3MtYXJncyAtcCBwb3J0Oj0vZGV2
echo L3R0eUFDTTAgLXAgbW9kZTo9c3RyZWFtCiIiIgppbXBvcnQgbWF0aAppbXBvcnQgdGltZQoKaW1w
echo b3J0IHJjbHB5CmZyb20gcmNscHkubm9kZSBpbXBvcnQgTm9kZQpmcm9tIHNlbnNvcl9tc2dzLm1z
echo ZyBpbXBvcnQgSm9pbnRTdGF0ZQpmcm9tIHN0ZF9tc2dzLm1zZyBpbXBvcnQgSW50MzIKZnJvbSBw
echo eW15Y29ib3QgaW1wb3J0IE1lY2hBcm0yNzAKCkFSTV9KT0lOVFMgPSBbCiAgICAiam9pbnQxX3Rv
echo X2Jhc2UiLAogICAgImpvaW50Ml90b19qb2ludDEiLAogICAgImpvaW50M190b19qb2ludDIiLAog
echo ICAgImpvaW50NF90b19qb2ludDMiLAogICAgImpvaW50NV90b19qb2ludDQiLAogICAgImpvaW50
echo Nl90b19qb2ludDUiLApdCkdSSVBQRVJfVFlQRSA9IDQgICAgICAjIDEgPSBhZGF0dGl2YSwgNCA9
echo IGZsZXNzaWJpbGUKR1JJUFBFUl9TUEVFRCA9IDcwICAgICMgMC0xMDAKCgpjbGFzcyBTbGlkZXJH
echo cmlwcGVyKE5vZGUpOgogICAgZGVmIF9faW5pdF9fKHNlbGYpOgogICAgICAgIHN1cGVyKCkuX19p
echo bml0X18oImNvbnRyb2xfc2xpZGVyX2dyaXBwZXIiKQogICAgICAgIHNlbGYuZGVjbGFyZV9wYXJh
echo bWV0ZXIoInBvcnQiLCAiL2Rldi90dHlBQ00wIikKICAgICAgICBzZWxmLmRlY2xhcmVfcGFyYW1l
echo dGVyKCJiYXVkIiwgMTE1MjAwKQogICAgICAgIHNlbGYuZGVjbGFyZV9wYXJhbWV0ZXIoIm1vZGUi
echo LCAiZmx1aWRvIikgICAgICMgZmx1aWRvIHwgc3RyZWFtCiAgICAgICAgc2VsZi5kZWNsYXJlX3Bh
echo cmFtZXRlcigic3BlZWQiLCAzMCkgICAgICAgICAgIyB2ZWxvY2l0YScgYnJhY2NpbyAwLTEwMAog
echo ICAgICAgIHNlbGYuZGVjbGFyZV9wYXJhbWV0ZXIoInJhdGUiLCAxMC4wKSAgICAgICAgICMgY29t
echo YW5kaS9zIGluIHN0cmVhbQogICAgICAgIHNlbGYuZGVjbGFyZV9wYXJhbWV0ZXIoImRlYWRiYW5k
echo IiwgMC41KSAgICAgICMgZ3JhZGkgbWluaW1pIGRpIHZhcmlhemlvbmUKICAgICAgICBzZWxmLmRl
echo Y2xhcmVfcGFyYW1ldGVyKCJzZXR0bGUiLCAwLjMpICAgICAgICAjIHMgZGkgcXVpZXRlID0gZmlu
echo ZSBtb3RvCgogICAgICAgIHBvcnQgPSBzZWxmLmdldF9wYXJhbWV0ZXIoInBvcnQiKS52YWx1ZQog
echo ICAgICAgIGJhdWQgPSBzZWxmLmdldF9wYXJhbWV0ZXIoImJhdWQiKS52YWx1ZQogICAgICAgIHNl
echo bGYubW9kZSA9IHNlbGYuZ2V0X3BhcmFtZXRlcigibW9kZSIpLnZhbHVlCiAgICAgICAgc2VsZi5z
echo cGVlZCA9IGludChzZWxmLmdldF9wYXJhbWV0ZXIoInNwZWVkIikudmFsdWUpCiAgICAgICAgc2Vs
echo Zi5yYXRlID0gZmxvYXQoc2VsZi5nZXRfcGFyYW1ldGVyKCJyYXRlIikudmFsdWUpCiAgICAgICAg
echo c2VsZi5kZWFkYmFuZCA9IGZsb2F0KHNlbGYuZ2V0X3BhcmFtZXRlcigiZGVhZGJhbmQiKS52YWx1
echo ZSkKICAgICAgICBzZWxmLnNldHRsZSA9IGZsb2F0KHNlbGYuZ2V0X3BhcmFtZXRlcigic2V0dGxl
echo IikudmFsdWUpCgogICAgICAgIHNlbGYuZ2V0X2xvZ2dlcigpLmluZm8oCiAgICAgICAgICAgIGYi
echo Q29ubmVzc2lvbmUgYSB7cG9ydH0gQCB7YmF1ZH0gfCBtb2RvPXtzZWxmLm1vZGV9IHNwZWVkPXtz
echo ZWxmLnNwZWVkfSIKICAgICAgICApCiAgICAgICAgc2VsZi5tYyA9IE1lY2hBcm0yNzAocG9ydCwg
echo YmF1ZCkKICAgICAgICB0aW1lLnNsZWVwKDAuMDUpCiAgICAgICAgIyBmbHVpZG86IGNvbWFuZGkg
echo aW4gY29kYSAobW92aW1lbnRvIGNvbXBsZXRvKTsgc3RyZWFtOiB2aW5jZSBsJ3VsdGltbwogICAg
echo ICAgIHNlbGYubWMuc2V0X2ZyZXNoX21vZGUoMSBpZiBzZWxmLm1vZGUgPT0gInN0cmVhbSIgZWxz
echo ZSAwKQogICAgICAgIHRpbWUuc2xlZXAoMC4wNSkKCiAgICAgICAgc2VsZi5sYXRlc3QgPSBOb25l
echo ICAgICAgICAjIHVsdGltYSBwb3NhIGxldHRhIGRhIC9qb2ludF9zdGF0ZXMgKGdyYWRpKQogICAg
echo ICAgIHNlbGYubGFzdF9zZW50ID0gTm9uZSAgICAgIyB1bHRpbWEgcG9zYSBpbnZpYXRhIGFsIGJy
echo YWNjaW8KICAgICAgICBzZWxmLmxhc3RfY2hhbmdlID0gMC4wICAgICMgaXN0YW50ZSBkZWxsJ3Vs
echo dGltYSB2YXJpYXppb25lIHNpZ25pZmljYXRpdmEKCiAgICAgICAgc2VsZi5jcmVhdGVfc3Vic2Ny
echo aXB0aW9uKEpvaW50U3RhdGUsICJqb2ludF9zdGF0ZXMiLCBzZWxmLm9uX2pvaW50cywgMTApCiAg
echo ICAgICAgc2VsZi5jcmVhdGVfc3Vic2NyaXB0aW9uKEludDMyLCAiZ3JpcHBlciIsIHNlbGYub25f
echo Z3JpcHBlciwgMTApCiAgICAgICAgc2VsZi5jcmVhdGVfc3Vic2NyaXB0aW9uKEludDMyLCAiZ3Jp
echo cHBlcl92YWx1ZSIsIHNlbGYub25fZ3JpcHBlcl92YWx1ZSwgMTApCgogICAgICAgIHBlcmlvZCA9
echo IDEuMCAvIHNlbGYucmF0ZSBpZiBzZWxmLm1vZGUgPT0gInN0cmVhbSIgZWxzZSAwLjA1CiAgICAg
echo ICAgc2VsZi5jcmVhdGVfdGltZXIocGVyaW9kLCBzZWxmLnRpY2spCiAgICAgICAgc2VsZi5nZXRf
echo bG9nZ2VyKCkuaW5mbygKICAgICAgICAgICAgIlByb250by4gL2dyaXBwZXI6IDAgYXByaSwgMSBj
echo aGl1ZGkgIHwgIC9ncmlwcGVyX3ZhbHVlOiAwLTEwMCIKICAgICAgICApCgogICAgQHN0YXRpY21l
echo dGhvZAogICAgZGVmIG1heF9kaWZmKGEsIGIpOgogICAgICAgIGlmIGEgaXMgTm9uZSBvciBiIGlz
echo IE5vbmU6CiAgICAgICAgICAgIHJldHVybiBmbG9hdCgiaW5mIikKICAgICAgICByZXR1cm4gbWF4
echo KGFicyh4IC0geSkgZm9yIHgsIHkgaW4gemlwKGEsIGIpKQoKICAgIGRlZiBvbl9qb2ludHMoc2Vs
echo ZiwgbXNnOiBKb2ludFN0YXRlKToKICAgICAgICBwb3MgPSBkaWN0KHppcChtc2cubmFtZSwgbXNn
echo LnBvc2l0aW9uKSkKICAgICAgICBpZiBub3QgYWxsKGogaW4gcG9zIGZvciBqIGluIEFSTV9KT0lO
echo VFMpOgogICAgICAgICAgICByZXR1cm4KICAgICAgICBhbmdsZXMgPSBbcm91bmQobWF0aC5kZWdy
echo ZWVzKHBvc1tqXSksIDIpIGZvciBqIGluIEFSTV9KT0lOVFNdCiAgICAgICAgaWYgc2VsZi5tYXhf
echo ZGlmZihhbmdsZXMsIHNlbGYubGF0ZXN0KSA+IDAuMDU6CiAgICAgICAgICAgIHNlbGYubGFzdF9j
echo aGFuZ2UgPSB0aW1lLm1vbm90b25pYygpCiAgICAgICAgc2VsZi5sYXRlc3QgPSBhbmdsZXMKCiAg
echo ICBkZWYgdGljayhzZWxmKToKICAgICAgICBpZiBzZWxmLmxhdGVzdCBpcyBOb25lOgogICAgICAg
echo ICAgICByZXR1cm4KICAgICAgICBpZiBzZWxmLm1heF9kaWZmKHNlbGYubGF0ZXN0LCBzZWxmLmxh
echo c3Rfc2VudCkgPCBzZWxmLmRlYWRiYW5kOgogICAgICAgICAgICByZXR1cm4KICAgICAgICBpZiBz
echo ZWxmLm1vZGUgPT0gImZsdWlkbyI6CiAgICAgICAgICAgICMgaW52aWEgc29sbyBxdWFuZG8gbGEg
echo c2ltdWxhemlvbmUgZScgZmVybWEgZGEgInNldHRsZSIgc2Vjb25kaQogICAgICAgICAgICBpZiB0
echo aW1lLm1vbm90b25pYygpIC0gc2VsZi5sYXN0X2NoYW5nZSA8IHNlbGYuc2V0dGxlOgogICAgICAg
echo ICAgICAgICAgcmV0dXJuCiAgICAgICAgc2VsZi5sYXN0X3NlbnQgPSBsaXN0KHNlbGYubGF0ZXN0
echo KQogICAgICAgIHNlbGYubWMuc2VuZF9hbmdsZXMoc2VsZi5sYXN0X3NlbnQsIHNlbGYuc3BlZWQp
echo CiAgICAgICAgaWYgc2VsZi5tb2RlID09ICJmbHVpZG8iOgogICAgICAgICAgICBzZWxmLmdldF9s
echo b2dnZXIoKS5pbmZvKGYiUG9zYSBpbnZpYXRhOiB7c2VsZi5sYXN0X3NlbnR9IikKCiAgICBkZWYg
echo b25fZ3JpcHBlcihzZWxmLCBtc2c6IEludDMyKToKICAgICAgICBmbGFnID0gMSBpZiBtc2cuZGF0
echo YSBlbHNlIDAKICAgICAgICBzZWxmLmdldF9sb2dnZXIoKS5pbmZvKCJQaW56YTogIiArICgiY2hp
echo dWRpIiBpZiBmbGFnIGVsc2UgImFwcmkiKSkKICAgICAgICBzZWxmLm1jLnNldF9ncmlwcGVyX3N0
echo YXRlKGZsYWcsIEdSSVBQRVJfU1BFRUQsIEdSSVBQRVJfVFlQRSkKCiAgICBkZWYgb25fZ3JpcHBl
echo cl92YWx1ZShzZWxmLCBtc2c6IEludDMyKToKICAgICAgICB2YWx1ZSA9IG1heCgwLCBtaW4oMTAw
echo LCBtc2cuZGF0YSkpCiAgICAgICAgc2VsZi5nZXRfbG9nZ2VyKCkuaW5mbyhmIlBpbnphOiB2YWxv
echo cmUge3ZhbHVlfSIpCiAgICAgICAgc2VsZi5tYy5zZXRfZ3JpcHBlcl92YWx1ZSh2YWx1ZSwgR1JJ
echo UFBFUl9TUEVFRCwgR1JJUFBFUl9UWVBFKQoKCmRlZiBtYWluKGFyZ3M9Tm9uZSk6CiAgICByY2xw
echo eS5pbml0KGFyZ3M9YXJncykKICAgIG5vZGUgPSBTbGlkZXJHcmlwcGVyKCkKICAgIHRyeToKICAg
echo ICAgICByY2xweS5zcGluKG5vZGUpCiAgICBleGNlcHQgS2V5Ym9hcmRJbnRlcnJ1cHQ6CiAgICAg
echo ICAgcGFzcwogICAgbm9kZS5kZXN0cm95X25vZGUoKQogICAgcmNscHkuc2h1dGRvd24oKQoKCmlm
echo IF9fbmFtZV9fID09ICJfX21haW5fXyI6CiAgICBtYWluKCkK
) > "%TEMP%\sg.b64"
docker cp "%TEMP%\sg.b64" ros_mecharm:/tmp/sg.b64
docker exec ros_mecharm bash -c "tr -d '\r ' < /tmp/sg.b64 | base64 -d > /root/slider_gripper.py"
del "%TEMP%\sg.b64" >nul 2>&1

rem Archivio pose SQLite per Stored States in RViz
echo      Configuro archivio pose (SQLite)...
(
echo IyEvYmluL2Jhc2gKIyBQcmVwYXJhIGwnYXJjaGl2aW8gcG9zZSBTUUxpdGUgcGVyIFJWaXogKGlk
echo ZW1wb3RlbnRlKQpzb3VyY2UgL29wdC9yb3MvamF6enkvc2V0dXAuYmFzaAppZiAhIHJvczIgcGtn
echo IHByZWZpeCB3YXJlaG91c2Vfcm9zX3NxbGl0ZSA+L2Rldi9udWxsIDI+JjE7IHRoZW4KICBlY2hv
echo ICIgICAgIEluc3RhbGxvIHdhcmVob3VzZV9yb3Nfc3FsaXRlIChzb2xvIGxhIHByaW1hIHZvbHRh
echo KS4uLiIKICBpZiBbIC1mIC9ldGMvYXB0L3NvdXJjZXMubGlzdC5kL3JvczIubGlzdCBdICYmIFsg
echo LWYgL2V0Yy9hcHQvc291cmNlcy5saXN0LmQvcm9zMi5zb3VyY2VzIF07IHRoZW4KICAgIG12IC9l
echo dGMvYXB0L3NvdXJjZXMubGlzdC5kL3JvczIubGlzdCAvcm9vdC9yb3MyLmxpc3QuYmFrCiAgZmkK
echo ICBhcHQtZ2V0IHVwZGF0ZSAtcXEgJiYgYXB0LWdldCBpbnN0YWxsIC15IC1xcSByb3MtamF6enkt
echo d2FyZWhvdXNlLXJvcy1zcWxpdGUgPi9kZXYvbnVsbApmaQpMPS9yb290L2NvbGNvbl93cy9pbnN0
echo YWxsL21lY2hhcm1fbW92ZWl0X2NvbmZpZy9zaGFyZS9tZWNoYXJtX21vdmVpdF9jb25maWcvbGF1
echo bmNoL21vdmVpdF9ydml6LmxhdW5jaC5weQppZiBbIC1mICIkTCIgXSAmJiBbICEgLWYgIiRMLm9y
echo aWciIF07IHRoZW4gY3AgIiRMIiAiJEwub3JpZyI7IGZpCmNhdCA+ICIkTCIgPDwnUFlFT0YnCiMg
echo UlZpeiBwZXIgbWVjaEFybSBjb24gYXJjaGl2aW8gcG9zZSBTUUxpdGUgKFN0b3JlZCBTdGF0ZXMg
echo LyBTdG9yZWQgU2NlbmVzKQpmcm9tIGxhdW5jaCBpbXBvcnQgTGF1bmNoRGVzY3JpcHRpb24KZnJv
echo bSBsYXVuY2guYWN0aW9ucyBpbXBvcnQgRGVjbGFyZUxhdW5jaEFyZ3VtZW50CmZyb20gbGF1bmNo
echo LnN1YnN0aXR1dGlvbnMgaW1wb3J0IExhdW5jaENvbmZpZ3VyYXRpb24KZnJvbSBsYXVuY2hfcm9z
echo LmFjdGlvbnMgaW1wb3J0IE5vZGUKZnJvbSBtb3ZlaXRfY29uZmlnc191dGlscyBpbXBvcnQgTW92
echo ZUl0Q29uZmlnc0J1aWxkZXIKCgpkZWYgZ2VuZXJhdGVfbGF1bmNoX2Rlc2NyaXB0aW9uKCk6CiAg
echo ICBtb3ZlaXRfY29uZmlnID0gTW92ZUl0Q29uZmlnc0J1aWxkZXIoCiAgICAgICAgImZpcmVmaWdo
echo dGVyIiwgcGFja2FnZV9uYW1lPSJtZWNoYXJtX21vdmVpdF9jb25maWciCiAgICApLnRvX21vdmVp
echo dF9jb25maWdzKCkKCiAgICBydml6X2NvbmZpZyA9IERlY2xhcmVMYXVuY2hBcmd1bWVudCgKICAg
echo ICAgICAicnZpel9jb25maWciLAogICAgICAgIGRlZmF1bHRfdmFsdWU9c3RyKG1vdmVpdF9jb25m
echo aWcucGFja2FnZV9wYXRoIC8gImNvbmZpZy9tb3ZlaXQucnZpeiIpLAogICAgKQogICAgd2FyZWhv
echo dXNlID0gewogICAgICAgICJ3YXJlaG91c2VfcGx1Z2luIjogIndhcmVob3VzZV9yb3Nfc3FsaXRl
echo OjpEYXRhYmFzZUNvbm5lY3Rpb24iLAogICAgICAgICJ3YXJlaG91c2VfaG9zdCI6ICIvcm9vdC9w
echo b3NlX21lY2hhcm0uc3FsaXRlIiwKICAgICAgICAid2FyZWhvdXNlX3BvcnQiOiAzMzgyOSwKICAg
echo IH0KICAgIHJ2aXogPSBOb2RlKAogICAgICAgIHBhY2thZ2U9InJ2aXoyIiwKICAgICAgICBleGVj
echo dXRhYmxlPSJydml6MiIsCiAgICAgICAgb3V0cHV0PSJsb2ciLAogICAgICAgIGFyZ3VtZW50cz1b
echo Ii1kIiwgTGF1bmNoQ29uZmlndXJhdGlvbigicnZpel9jb25maWciKV0sCiAgICAgICAgcGFyYW1l
echo dGVycz1bCiAgICAgICAgICAgIG1vdmVpdF9jb25maWcucm9ib3RfZGVzY3JpcHRpb24sCiAgICAg
echo ICAgICAgIG1vdmVpdF9jb25maWcucm9ib3RfZGVzY3JpcHRpb25fc2VtYW50aWMsCiAgICAgICAg
echo ICAgIG1vdmVpdF9jb25maWcucGxhbm5pbmdfcGlwZWxpbmVzLAogICAgICAgICAgICBtb3ZlaXRf
echo Y29uZmlnLnJvYm90X2Rlc2NyaXB0aW9uX2tpbmVtYXRpY3MsCiAgICAgICAgICAgIG1vdmVpdF9j
echo b25maWcuam9pbnRfbGltaXRzLAogICAgICAgICAgICB3YXJlaG91c2UsCiAgICAgICAgXSwKICAg
echo ICkKICAgIHJldHVybiBMYXVuY2hEZXNjcmlwdGlvbihbcnZpel9jb25maWcsIHJ2aXpdKQpQWUVP
echo RgplY2hvICIgICAgIEFyY2hpdmlvIHBvc2U6IC9yb290L3Bvc2VfbWVjaGFybS5zcWxpdGUiCg==
) > "%TEMP%\db.b64"
docker cp "%TEMP%\db.b64" ros_mecharm:/tmp/db.b64
docker exec ros_mecharm bash -c "tr -d '\r ' < /tmp/db.b64 | base64 -d > /root/setup_db.sh && bash /root/setup_db.sh"
del "%TEMP%\db.b64" >nul 2>&1

:nodo_ok
echo.
echo  RICORDA: schermo M5 su Transponder, spazio libero attorno al braccio,
echo           Velocity e Accel. Scaling bassi (0.10) in RViz.
echo  POSE: Context - Host = /root/pose_mecharm.sqlite - Connect, poi Stored States.
echo.

echo [6/7] Avvio MoveIt (finestra separata)...
start "MoveIt" cmd /k docker exec -it ros_mecharm bash -c "source /opt/ros/jazzy/setup.bash && source /root/colcon_ws/install/setup.bash && ros2 launch mecharm_moveit_config demo.launch.py"
timeout /t 10 /nobreak >nul

echo [7/7] Avvio collegamento MoveIt - braccio reale...
echo      Pinza: in un terminale del container usa
echo      ros2 topic pub --once /gripper std_msgs/msg/Int32 "{data: 0}"   (apri)
echo      ros2 topic pub --once /gripper std_msgs/msg/Int32 "{data: 1}"   (chiudi)
echo.
docker exec -it ros_mecharm bash -c "source /opt/ros/jazzy/setup.bash && python3 /root/slider_gripper.py --ros-args -p port:=/dev/ttyACM0"

echo.
echo Restituisco il braccio a Windows (COM3)...
usbipd detach --hardware-id 1a86:55d4 >nul 2>&1
pause
