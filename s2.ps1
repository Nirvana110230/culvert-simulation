param(
  [string]$Distro = 'Ubuntu-22.04',
  [string]$LinuxUser = 'nirvana',
  [Parameter(Mandatory = $true)][ValidateSet('prepare','build','start','experiment','survey','trial','route','optimize','freeze','status','view','stop','collect')][string]$Action,
  [Parameter(ValueFromRemainingArguments=$true)][string[]]$Options
)
$ErrorActionPreference = 'Stop'
$env:WSL_UTF8 = '1'
$source = (wsl.exe -d $Distro --exec wslpath -u $PSScriptRoot.Replace('\','/')).Trim()
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$stage = "/home/$LinuxUser/culvert-s2/source"
if ($Action -eq 'prepare') {
  wsl.exe -d $Distro -u $LinuxUser --exec bash "$source/tools/s2/prepare.sh" $source @Options
} else {
  wsl.exe -d $Distro -u root --cd / --exec bash "$stage/tools/wsl-overlay.sh" run $LinuxUser bash "$stage/tools/s2/entry.sh" $Action @Options
}
exit $LASTEXITCODE
