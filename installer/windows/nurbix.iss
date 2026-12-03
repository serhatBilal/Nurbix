; The Windows installer of Nurbix (Inno Setup 6). Built by .github/workflows/release.yml:
;   ISCC /DAppVersion=0.1.0 /DAppVersionNumeric=0.1.0 /DSourceDir=<folder with nurbix.exe>
;        /DOutputDir=out nurbix.iss
; It installs for the current user without administrator rights (or for everyone, if chosen
; in its first dialog), adds a Start menu entry, optionally a desktop icon, opens .nbx
; projects with Nurbix and, if chosen, STEP / IGES / STL files too; it comes with an
; uninstaller (Settings > Apps).

#ifndef AppVersion
  #define AppVersion "0.0.0"
#endif
; (Windows's file version takes numbers only: "0.1.0" for "0.1.0-beta.1")
#ifndef AppVersionNumeric
  #define AppVersionNumeric "0.0.0"
#endif
#ifndef SourceDir
  #define SourceDir "..\..\target\release"
#endif
#ifndef OutputDir
  #define OutputDir "..\..\out"
#endif

[Setup]
; (the AppId stays the same in every version: it is how an update finds the old installation)
AppId={{6F2B8E31-4C7A-4D52-9B1E-0A7C3D9E5F14}
AppName=Nurbix
AppVersion={#AppVersion}
AppVerName=Nurbix {#AppVersion}
AppPublisher=Serhat Bilal
AppCopyright=Copyright (c) 2025-2026 Serhat Bilal
VersionInfoVersion={#AppVersionNumeric}
DefaultDirName={autopf}\Nurbix
DefaultGroupName=Nurbix
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64
ArchitecturesInstallIn64BitMode=x64
LicenseFile=..\..\LICENSE
SetupIconFile=..\..\assets\icons\nurbix.ico
UninstallDisplayIcon={app}\nurbix.exe
UninstallDisplayName=Nurbix
ChangesAssociations=yes
WizardStyle=modern
Compression=lzma2/max
SolidCompression=yes
OutputDir={#OutputDir}
OutputBaseFilename=Nurbix-{#AppVersion}-setup-x86_64

[Languages]
Name: "en"; MessagesFile: "compiler:Default.isl"
Name: "tr"; MessagesFile: "compiler:Languages\Turkish.isl"

[CustomMessages]
en.AssocCad=Open STEP, IGES and STL files with Nurbix
tr.AssocCad=STEP, IGES ve STL dosyalarını Nurbix ile aç
en.NbxType=Nurbix project
tr.NbxType=Nurbix projesi
en.CadType=CAD file
tr.CadType=CAD dosyası

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked
Name: "assoccad"; Description: "{cm:AssocCad}"; Flags: unchecked

[Files]
Source: "{#SourceDir}\nurbix.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\LICENSE"; DestDir: "{app}"; DestName: "LICENSE.txt"; Flags: ignoreversion
Source: "..\..\THIRD-PARTY-NOTICES.txt"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\CHANGELOG.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\docs\KULLANIM.md"; DestDir: "{app}\docs"; Flags: ignoreversion
Source: "..\..\docs\guide\*.md"; DestDir: "{app}\docs\guide"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\Nurbix"; Filename: "{app}\nurbix.exe"
Name: "{autodesktop}\Nurbix"; Filename: "{app}\nurbix.exe"; Tasks: desktopicon

[Registry]
; .nbx projects: their own file type, opened by Nurbix (HKA: the user's or the machine's
; classes, as the installation is)
Root: HKA; Subkey: "Software\Classes\.nbx"; ValueType: string; ValueName: ""; ValueData: "Nurbix.Project"; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\Nurbix.Project"; ValueType: string; ValueName: ""; ValueData: "{cm:NbxType}"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\Nurbix.Project\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\nurbix.exe,0"
Root: HKA; Subkey: "Software\Classes\Nurbix.Project\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\nurbix.exe"" ""%1"""
; the CAD formats Nurbix reads: their own file type ("CAD file"), offered in "Open with", and
; made their opener only if chosen
Root: HKA; Subkey: "Software\Classes\Nurbix.CadFile"; ValueType: string; ValueName: ""; ValueData: "{cm:CadType}"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\Nurbix.CadFile\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\nurbix.exe,0"
Root: HKA; Subkey: "Software\Classes\Nurbix.CadFile\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\nurbix.exe"" ""%1"""
Root: HKA; Subkey: "Software\Classes\Applications\nurbix.exe\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\nurbix.exe"" ""%1"""; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\.step\OpenWithProgids"; ValueType: string; ValueName: "Nurbix.CadFile"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.stp\OpenWithProgids"; ValueType: string; ValueName: "Nurbix.CadFile"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.igs\OpenWithProgids"; ValueType: string; ValueName: "Nurbix.CadFile"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.iges\OpenWithProgids"; ValueType: string; ValueName: "Nurbix.CadFile"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.stl\OpenWithProgids"; ValueType: string; ValueName: "Nurbix.CadFile"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.step"; ValueType: string; ValueName: ""; ValueData: "Nurbix.CadFile"; Tasks: assoccad; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.stp"; ValueType: string; ValueName: ""; ValueData: "Nurbix.CadFile"; Tasks: assoccad; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.igs"; ValueType: string; ValueName: ""; ValueData: "Nurbix.CadFile"; Tasks: assoccad; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.iges"; ValueType: string; ValueName: ""; ValueData: "Nurbix.CadFile"; Tasks: assoccad; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.stl"; ValueType: string; ValueName: ""; ValueData: "Nurbix.CadFile"; Tasks: assoccad; Flags: uninsdeletevalue

[Run]
Filename: "{app}\nurbix.exe"; Description: "{cm:LaunchProgram,Nurbix}"; Flags: nowait postinstall skipifsilent
