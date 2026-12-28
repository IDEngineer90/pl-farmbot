[CmdletBinding()]
param(
    [switch]$Setup,
    [switch]$Tailscale,
    [switch]$Cpu,
    [string]$DataDir = (Join-Path $env:USERPROFILE "RobotMemory"),
    [ValidateRange(1,65535)][int]$Port = 8095
)
$ErrorActionPreference = 'Stop'
$envDir = Join-Path $PSScriptRoot '.venv-memory'
$python = Join-Path $envDir 'Scripts\python.exe'
function Invoke-MemoryPython {
    & $python @args
    if ($LASTEXITCODE -ne 0) { throw "Memory Python failed with exit code $LASTEXITCODE" }
}
if ($Setup -and !(Test-Path $python)) {
    & python -m venv $envDir
    if ($LASTEXITCODE -ne 0) { throw 'Could not create the Python environment' }
}
if (!(Test-Path $python)) { throw 'Run with -Setup first' }
if ($Setup) {
    Invoke-MemoryPython -m pip install --upgrade pip
    if (!$Cpu) {
        & $python -c "import torch, torchvision"
        if ($LASTEXITCODE -ne 0) {
            throw "Install CUDA torch and torchvision in $envDir using the PyTorch Windows selector. Then retry -Setup."
        }
    }
    Invoke-MemoryPython -m pip install --upgrade -r (Join-Path $PSScriptRoot 'requirements-memory.txt')
    Invoke-MemoryPython -m pip check
}
$device = 'cpu'
if (!$Cpu) {
    Invoke-MemoryPython -c "import torch, torchvision, sys; sys.exit('CUDA unavailable') if not torch.cuda.is_available() else print(torch.cuda.get_device_name(0))"
    $device = 'cuda'
}
$bindAddress = '127.0.0.1'
if ($Tailscale) {
    $address = & tailscale ip -4 | Select-Object -First 1
    if ($LASTEXITCODE -ne 0 -or !$address) { throw 'No MSI Tailscale address available' }
    $bindAddress = ([ipaddress]$address.Trim()).IPAddressToString
}
$temporary = !$env:ROBOT_MEMORY_TOKEN
try {
    if ($temporary) {
        $secret = Read-Host 'Shared memory token' -AsSecureString
        $env:ROBOT_MEMORY_TOKEN = [System.Net.NetworkCredential]::new('', $secret).Password
    }
    Invoke-MemoryPython (Join-Path $PSScriptRoot 'robot_memory_server.py') --bind $bindAddress --port $Port --device $device --data-dir $DataDir
} finally {
    if ($temporary) { Remove-Item Env:ROBOT_MEMORY_TOKEN -ErrorAction SilentlyContinue }
}
