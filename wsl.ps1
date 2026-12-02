param(
  [string]$Distro = 'Ubuntu-22.04',
  [string]$LinuxUser = 'nirvana',
  [Parameter(Mandatory = $true)][ValidateSet('setup','build','build-p1','start','status','view','stop','shell')][string]$Action,
  [Parameter(ValueFromRemainingArguments=$true)][string[]]$Options
)
$ErrorActionPreference = 'Stop'
$env:WSL_UTF8 = '1'
$windowsPath = $PSScriptRoot.Replace([char]92,[char]47)
$mapped = wsl.exe -d $Distro --cd / --exec wslpath -u "$windowsPath"
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$source = "$mapped".Trim()
$homePath = "/home/$LinuxUser"
$stage = "$homePath/culvert-s1/source"
if ($Action -in @('setup','build')) {
  wsl.exe -d $Distro -u $LinuxUser --cd $homePath --exec bash "$source/tools/stage_wsl.sh"
  if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
$overlay = "$stage/tools/wsl-overlay.sh"
switch ($Action) {
  'setup' { wsl.exe -d $Distro -u root --cd / --exec bash "$overlay" setup $LinuxUser @Options }
  'shell' { wsl.exe -d $Distro -u root --cd / --exec bash "$overlay" run $LinuxUser bash }
  'build-p1' { wsl.exe -d $Distro -u root --cd / --exec bash "$overlay" run $LinuxUser bash "$stage/p1.sh" build @Options }
  default { wsl.exe -d $Distro -u root --cd / --exec bash "$overlay" run $LinuxUser bash "$stage/$Action.sh" @Options }
}
exit $LASTEXITCODE
