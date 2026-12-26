; Installer of ctrl3CAD for Windows (Inno Setup 6). CI runs it over the "dist"
; folder that holds the program with Qt and the Visual C++ runtime:
;   set CTRL3D_VERSION=0.1.0
;   ISCC.exe tools\installer\ctrl3D.iss
; The files keep the program's first name, ctrl3D: CI and older installations know them by it.
; The result is installer-out\ctrl3D-<version>-windows-x64-setup.exe.

#define AppVersion GetEnv("CTRL3D_VERSION")
#if AppVersion == ""
  #define AppVersion "0.0.0"
#endif

[Setup]
; The same AppId in every version, so a newer installer replaces the older program.
AppId={{6F0C1B7E-3C0B-4E4B-9C55-2D3A7C9E1A41}
AppName=ctrl3CAD
AppVersion={#AppVersion}
AppVerName=ctrl3CAD {#AppVersion}
AppPublisher=ctrl3CAD
AppPublisherURL=https://github.com/ctrl3CAD/ctrl3CAD
DefaultDirName={autopf}\ctrl3CAD
DefaultGroupName=ctrl3CAD
DisableProgramGroupPage=yes
UninstallDisplayIcon={app}\ctrl3D.exe
OutputDir=..\..\installer-out
OutputBaseFilename=ctrl3D-{#AppVersion}-windows-x64-setup
Compression=lzma2
SolidCompression=yes
WizardStyle=modern
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
; Installs for one user without administrator rights, or for everybody when asked.
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"
Name: "slovak"; MessagesFile: "compiler:Languages\Slovak.isl"
Name: "czech"; MessagesFile: "compiler:Languages\Czech.isl"
Name: "german"; MessagesFile: "compiler:Languages\German.isl"
Name: "spanish"; MessagesFile: "compiler:Languages\Spanish.isl"
Name: "french"; MessagesFile: "compiler:Languages\French.isl"
Name: "hungarian"; MessagesFile: "compiler:Languages\Hungarian.isl"
Name: "italian"; MessagesFile: "compiler:Languages\Italian.isl"
Name: "polish"; MessagesFile: "compiler:Languages\Polish.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"

[Files]
Source: "..\..\dist\*"; DestDir: "{app}"; Flags: recursesubdirs createallsubdirs ignoreversion

; The shortcuts of versions that were still called ctrl3D.
[InstallDelete]
Type: files; Name: "{autoprograms}\ctrl3D.lnk"
Type: files; Name: "{autodesktop}\ctrl3D.lnk"

[Icons]
Name: "{autoprograms}\ctrl3CAD"; Filename: "{app}\ctrl3D.exe"
Name: "{autodesktop}\ctrl3CAD"; Filename: "{app}\ctrl3D.exe"; Tasks: desktopicon

[Run]
Filename: "{app}\ctrl3D.exe"; Description: "{cm:LaunchProgram,ctrl3CAD}"; Flags: nowait postinstall skipifsilent
