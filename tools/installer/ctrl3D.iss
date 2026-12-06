; Installer of ctrl3D for Windows (Inno Setup 6). CI runs it over the "dist"
; folder that holds the program with Qt and the Visual C++ runtime:
;   set CTRL3D_VERSION=0.1.0
;   ISCC.exe tools\installer\ctrl3D.iss
; The result is installer-out\ctrl3D-<version>-windows-x64-setup.exe.

#define AppVersion GetEnv("CTRL3D_VERSION")
#if AppVersion == ""
  #define AppVersion "0.0.0"
#endif

[Setup]
; The same AppId in every version, so a newer installer replaces the older program.
AppId={{6F0C1B7E-3C0B-4E4B-9C55-2D3A7C9E1A41}
AppName=ctrl3D
AppVersion={#AppVersion}
AppVerName=ctrl3D {#AppVersion}
AppPublisher=ctrl3D
AppPublisherURL=https://github.com/palo-krnac/ctrl3D
DefaultDirName={autopf}\ctrl3D
DefaultGroupName=ctrl3D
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

[Icons]
Name: "{autoprograms}\ctrl3D"; Filename: "{app}\ctrl3D.exe"
Name: "{autodesktop}\ctrl3D"; Filename: "{app}\ctrl3D.exe"; Tasks: desktopicon

[Run]
Filename: "{app}\ctrl3D.exe"; Description: "{cm:LaunchProgram,ctrl3D}"; Flags: nowait postinstall skipifsilent
