#define BuildDir GetEnv("TEMP") + "\\VFD-Simulator-package\\dist"

[Setup]
AppName=VFD Simulator
AppVersion=1.0.0
AppPublisher=Rockwell Automation
DefaultDirName={autopf}\VFD Simulator
DefaultGroupName=VFD Simulator
UninstallDisplayIcon={app}\VFD-Simulator.exe
OutputDir=dist
OutputBaseFilename=VFD-Simulator-Setup
Compression=lzma
SolidCompression=yes
WizardStyle=modern
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Tasks]
Name: "desktopicon"; Description: "Create a desktop shortcut"; GroupDescription: "Additional icons:"

[Files]
Source: "{#BuildDir}\VFD-Simulator\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs

[Icons]
Name: "{autoprograms}\VFD Simulator"; Filename: "{app}\VFD-Simulator.exe"; IconFilename: "{app}\vfd_sim\ui\assets\vfd.ico"
Name: "{autodesktop}\VFD Simulator"; Filename: "{app}\VFD-Simulator.exe"; IconFilename: "{app}\vfd_sim\ui\assets\vfd.ico"; Tasks: desktopicon

[Run]
Filename: "{app}\VFD-Simulator.exe"; Description: "Launch VFD Simulator"; Flags: nowait postinstall skipifsilent
