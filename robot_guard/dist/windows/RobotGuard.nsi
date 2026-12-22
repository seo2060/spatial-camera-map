; Robot Guard - Windows installer (NSIS). Built by build.sh; produces a per-user Setup.exe.
; It installs the program and shortcuts, and checks that Python 3 is present (the app uses the
; system Python and the openssl command from Git for Windows; it is not a frozen stand-alone .exe).
Unicode true
!include "MUI2.nsh"
!include "LogicLib.nsh"

!ifndef APPDIR
  !error "APPDIR is not defined (pass -DAPPDIR=... to makensis)"
!endif
!ifndef OUT
  !define OUT "RobotGuardSetup.exe"
!endif
!define APPNAME "Robot Guard"
!define UNINST "Software\Microsoft\Windows\CurrentVersion\Uninstall\${APPNAME}"

Name "${APPNAME}"
OutFile "${OUT}"
RequestExecutionLevel user
InstallDir "$LOCALAPPDATA\${APPNAME}"
InstallDirRegKey HKCU "Software\${APPNAME}" "InstallDir"
ShowInstDetails show
ShowUninstDetails show
SetCompressor /SOLID lzma

!define MUI_ICON "${APPDIR}\app.ico"
!define MUI_UNICON "${APPDIR}\app.ico"
!insertmacro MUI_PAGE_WELCOME
!insertmacro MUI_PAGE_DIRECTORY
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"

Section "Robot Guard" SecMain
  SetOutPath "$INSTDIR"
  File /r "${APPDIR}\app"
  File "${APPDIR}\app.ico"
  File "${APPDIR}\Robot Guard.bat"
  File "${APPDIR}\Preview (demo).bat"
  File "${APPDIR}\INSTALL.txt"

  CreateDirectory "$SMPROGRAMS\${APPNAME}"
  CreateShortcut "$SMPROGRAMS\${APPNAME}\${APPNAME}.lnk" "$INSTDIR\Robot Guard.bat" "" "$INSTDIR\app.ico"
  CreateShortcut "$SMPROGRAMS\${APPNAME}\Preview (demo).lnk" "$INSTDIR\Preview (demo).bat" "" "$INSTDIR\app.ico"
  CreateShortcut "$DESKTOP\${APPNAME}.lnk" "$INSTDIR\Robot Guard.bat" "" "$INSTDIR\app.ico"

  WriteRegStr HKCU "Software\${APPNAME}" "InstallDir" "$INSTDIR"
  WriteRegStr HKCU "${UNINST}" "DisplayName" "${APPNAME}"
  WriteRegStr HKCU "${UNINST}" "DisplayIcon" "$INSTDIR\app.ico"
  WriteRegStr HKCU "${UNINST}" "UninstallString" "$\"$INSTDIR\uninstall.exe$\""
  WriteRegStr HKCU "${UNINST}" "InstallLocation" "$INSTDIR"
  WriteRegDWORD HKCU "${UNINST}" "NoModify" 1
  WriteRegDWORD HKCU "${UNINST}" "NoRepair" 1
  WriteUninstaller "$INSTDIR\uninstall.exe"

  ; The app needs the system Python 3. Warn and offer the download page if it is missing.
  nsExec::ExecToStack 'cmd /c where py'
  Pop $0
  ${If} $0 != 0
    nsExec::ExecToStack 'cmd /c where python'
    Pop $0
  ${EndIf}
  ${If} $0 != 0
    MessageBox MB_YESNO|MB_ICONEXCLAMATION "Robot Guard needs Python 3 (and the openssl command from Git for Windows).$\r$\nPython was not found. Open the Python download page now?" IDNO done
    ExecShell "open" "https://www.python.org/downloads/"
    done:
  ${EndIf}
SectionEnd

Section "Uninstall"
  Delete "$DESKTOP\${APPNAME}.lnk"
  Delete "$SMPROGRAMS\${APPNAME}\${APPNAME}.lnk"
  Delete "$SMPROGRAMS\${APPNAME}\Preview (demo).lnk"
  RMDir "$SMPROGRAMS\${APPNAME}"
  RMDir /r "$INSTDIR\app"
  Delete "$INSTDIR\app.ico"
  Delete "$INSTDIR\Robot Guard.bat"
  Delete "$INSTDIR\Preview (demo).bat"
  Delete "$INSTDIR\INSTALL.txt"
  Delete "$INSTDIR\uninstall.exe"
  RMDir "$INSTDIR"
  DeleteRegKey HKCU "${UNINST}"
  DeleteRegKey HKCU "Software\${APPNAME}"
SectionEnd
