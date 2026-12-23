@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "PYTHONDONTWRITEBYTECODE=1"
set "PYTHONUTF8=1"
set "PYTHONIOENCODING=utf-8"
set "UAV_PYTHON="

py -3 -B -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 set "UAV_PYTHON=py -3"
if not defined UAV_PYTHON (
    python -B -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
    if not errorlevel 1 set "UAV_PYTHON=python"
)
if not defined UAV_PYTHON (
    echo Δεν βρέθηκε Python 3.10 ή νεότερη.
    echo Δείτε το αρχείο ΟΔΗΓΙΕΣ.txt.
    pause
    exit /b 1
)

%UAV_PYTHON% -B -c "import streamlit, pyproj, pandas, altair, tzdata; assert hasattr(streamlit, 'iframe')" >nul 2>&1
if errorlevel 1 (
    echo Λείπουν βιβλιοθήκες ή απαιτείται νεότερη έκδοση Streamlit. Εκτελέστε από αυτόν τον φάκελο:
    echo %UAV_PYTHON% -m pip install "streamlit>=1.60" pyproj pandas altair tzdata
    pause
    exit /b 1
)
echo Εκκίνηση εφαρμογής πλησιέστερου γείτονα.
echo Κρατήστε αυτό το παράθυρο ανοικτό όσο χρησιμοποιείτε την εφαρμογή.
%UAV_PYTHON% -B -m streamlit run "%~dp0RUN_PG.py" --server.address=127.0.0.1 --browser.serverAddress=127.0.0.1 --server.headless false --browser.gatherUsageStats false --theme.base light --theme.primaryColor "#163454" --theme.backgroundColor "#f7f8fa" --theme.secondaryBackgroundColor "#ffffff" --theme.textColor "#182b45"
if errorlevel 1 (
    echo Η εκκίνηση δεν ολοκληρώθηκε. Διαβάστε το μήνυμα σφάλματος.
    pause
)
endlocal
