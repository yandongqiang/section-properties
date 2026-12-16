; 雨燕 Apus — Inno Setup installer script (release D2 round).
;
; Per-user install: no admin rights, installs to
; {localappdata}\Programs\Apus, registers the .saproject file
; association under HKCU, Start Menu shortcut, optional desktop
; shortcut, standard uninstall entry.
;
; Build (CI release workflow does exactly this):
;   1. cargo build --release -p viewport-poc
;      (build.rs generates the multi-size apus.ico into OUT_DIR;
;       the workflow copies it next to this script as apus.ico —
;       it is a generated file, not committed)
;   2. ISCC.exe /DAppVersion=<workspace version> installer\apus.iss
;      Output: dist\Apus-v<AppVersion>-setup.exe
;
; AppVersion must be passed by the caller (the workflow reads it
; from the root Cargo.toml after checking it matches the tag), so
; the installer version can never drift from the binary version.
; A local compile without the define falls back to 0.0.0-dev.
;
; Languages: English + Simplified Chinese.  ChineseSimplified.isl
; is an official Inno Setup translation bundled since 6.5.0; the
; workflow installs Inno Setup via Chocolatey (latest 6.x) and
; checks the language file exists before compiling.

#ifndef AppVersion
  #define AppVersion "0.0.0-dev"
#endif

#define AppName "雨燕 Apus"
#define AppExeName "apus.exe"
#define AppPublisher "yandongqiang"
#define AppURL "https://github.com/yandongqiang/section-properties"

[Setup]
; Fixed AppId — never change, upgrades/uninstall key off it.
AppId={{FB22A2C1-C2C9-4BD2-B17E-E6DE2BD9F097}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisher={#AppPublisher}
AppPublisherURL={#AppURL}
AppSupportURL={#AppURL}/issues
AppUpdatesURL={#AppURL}/releases
VersionInfoVersion={#AppVersion}
VersionInfoProductName={#AppName}
VersionInfoProductVersion={#AppVersion}
DefaultDirName={localappdata}\Programs\Apus
DefaultGroupName={#AppName}
DisableProgramGroupPage=yes
; Per-user install, no elevation prompt.
PrivilegesRequired=lowest
; 64-bit only (the binary is x86_64).
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
LicenseFile=..\LICENSE
InfoAfterFile=..\CHANGELOG.md
SetupIconFile=apus.ico
UninstallDisplayIcon={app}\{#AppExeName}
UninstallDisplayName={#AppName} {#AppVersion}
OutputDir=..\dist
OutputBaseFilename=Apus-v{#AppVersion}-setup
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
; Close a running Apus before overwriting apus.exe, restart it
; afterwards if Setup closed it (Restart Manager).
CloseApplications=yes
RestartApplications=yes
; .saproject association is written under HKCU (see [Registry]);
; tell Explorer to refresh icons/associations after install.
ChangesAssociations=yes
MinVersion=10.0

[Languages]
Name: "chinesesimplified"; MessagesFile: "compiler:Languages\ChineseSimplified.isl"
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; GroupDescription: "{cm:AdditionalIcons}"; Flags: unchecked
Name: "fileassoc"; Description: "将 .saproject 文件关联到雨燕 Apus / Associate .saproject files with Apus"; GroupDescription: "{cm:AdditionalIcons}"

[Files]
Source: "..\target\release\{#AppExeName}"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\README.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\LICENSE"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\CHANGELOG.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\NOTICE"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\apps\viewport-poc\assets\fonts\OFL.txt"; DestDir: "{app}"; DestName: "NotoSansSC-OFL.txt"; Flags: ignoreversion
Source: "..\apps\viewport-poc\assets\fonts\DejaVu-LICENSE.txt"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{autoprograms}\{#AppName}"; Filename: "{app}\{#AppExeName}"; WorkingDir: "{app}"
Name: "{autodesktop}\{#AppName}"; Filename: "{app}\{#AppExeName}"; WorkingDir: "{app}"; Tasks: desktopicon

[Registry]
; .saproject association, per-user (HKCU\Software\Classes).
Root: HKCU; Subkey: "Software\Classes\.saproject"; ValueType: string; ValueName: ""; ValueData: "Apus.Project"; Flags: uninsdeletevalue; Tasks: fileassoc
Root: HKCU; Subkey: "Software\Classes\Apus.Project"; ValueType: string; ValueName: ""; ValueData: "雨燕 Apus 项目 / Apus Project"; Flags: uninsdeletekey; Tasks: fileassoc
Root: HKCU; Subkey: "Software\Classes\Apus.Project\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\{#AppExeName},0"; Tasks: fileassoc
Root: HKCU; Subkey: "Software\Classes\Apus.Project\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\{#AppExeName}"" ""%1"""; Tasks: fileassoc

[Run]
Filename: "{app}\{#AppExeName}"; Description: "{cm:LaunchProgram,{#StringChange(AppName, '&', '&&')}}"; Flags: nowait postinstall skipifsilent
