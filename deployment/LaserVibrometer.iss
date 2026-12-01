; Rebuild: ISCC.exe deployment\LaserVibrometer.iss
; dist\LaserVibrometer must first pass Verify-Dependencies.ps1.
#define AppName "Lidar Studio"
#define AppVersion "1.0.0"
#define Payload "..\dist\LaserVibrometer"

[Setup]
AppId={{1E55384B-0DD6-4C14-9734-9C65B3F255D6}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
DefaultDirName={autopf}\Lidar Studio
DefaultGroupName=Lidar Studio
DisableProgramGroupPage=yes
PrivilegesRequired=admin
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0.17763
OutputDir=..\dist\installer
OutputBaseFilename=LaserVibrometer_Setup_v1.0
Compression=lzma2
SolidCompression=yes
WizardStyle=modern
UninstallDisplayIcon={app}\LidarQt.exe
CloseApplications=yes
SetupLogging=yes
VersionInfoVersion=1.0.0.0

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"
#if FileExists("ChineseSimplified.isl")
Name: "chinesesimp"; MessagesFile: "ChineseSimplified.isl"
#endif

[Tasks]
Name: "desktopicon"; Description: "创建桌面快捷方式 / Create desktop shortcut"; Flags: unchecked

[Files]
Source: "{#Payload}\*"; DestDir: "{app}"; Excludes: "vc_redist.x64.exe"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "{#Payload}\vc_redist.x64.exe"; Flags: dontcopy

[Icons]
Name: "{group}\Lidar Studio"; Filename: "{app}\LidarQt.exe"; WorkingDir: "{app}"
Name: "{group}\模拟演示"; Filename: "{app}\LidarQt.exe"; Parameters: "--demo"; WorkingDir: "{app}"
Name: "{autodesktop}\Lidar Studio"; Filename: "{app}\LidarQt.exe"; WorkingDir: "{app}"; Tasks: desktopicon
Name: "{group}\卸载 Lidar Studio"; Filename: "{uninstallexe}"

[Run]
Filename: "{app}\LidarQt.exe"; Description: "启动 Lidar Studio"; Flags: nowait postinstall skipifsilent runasoriginaluser

[Code]
var
  RuntimeRestartNeeded: Boolean;

function VCRuntimeReady: Boolean;
var
  Installed, Major, Minor, Build, Revision: Cardinal;
  Key: String;
begin
  Key := 'SOFTWARE\Microsoft\VisualStudio\14.0\VC\Runtimes\x64';
  Result := False;
  if not RegQueryDWordValue(HKLM64, Key, 'Installed', Installed) then exit;
  if Installed <> 1 then exit;
  if not RegQueryDWordValue(HKLM64, Key, 'Major', Major) then exit;
  if not RegQueryDWordValue(HKLM64, Key, 'Minor', Minor) then exit;
  if not RegQueryDWordValue(HKLM64, Key, 'Bld', Build) then exit;
  if not RegQueryDWordValue(HKLM64, Key, 'Rbld', Revision) then exit;
  { Build tool 14.51; bundled Microsoft signed redist 14.51.36247.0. }
  Result := (Major > 14) or ((Major = 14) and
    ((Minor > 51) or ((Minor = 51) and (Build >= 36247))));
end;

function PrepareToInstall(var NeedsRestart: Boolean): String;
var
  Code: Integer;
begin
  Result := '';
  if VCRuntimeReady then exit;
  ExtractTemporaryFile('vc_redist.x64.exe');
  if not Exec(ExpandConstant('{tmp}\vc_redist.x64.exe'),
    '/install /quiet /norestart', '', SW_HIDE, ewWaitUntilTerminated, Code) then
  begin
    Result := '无法启动 Microsoft Visual C++ x64 运行库安装程序。'; exit;
  end;
  if (Code = 3010) or (Code = 1641) then RuntimeRestartNeeded := True
  else if Code <> 0 then
  begin
    Result := Format('Microsoft Visual C++ x64 安装失败，错误码 %d。安装已停止。', [Code]); exit;
  end;
  if not VCRuntimeReady then
    Result := 'Microsoft Visual C++ x64 运行库校验未通过，请重启电脑后重新安装。';
end;

function NeedRestart: Boolean;
begin
  Result := RuntimeRestartNeeded;
end;
