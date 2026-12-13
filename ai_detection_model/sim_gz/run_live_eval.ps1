# Live closed-loop evaluation in Gazebo: one mission per building, simulator restarted for each.
#   powershell -File sim_gz\run_live_eval.ps1 -Tag _v31 136 137 138 139
# Logs: outputs\pipeline_logs\gz<tag>_s<seed>.log ; results: outputs\search\gz_mission_s<seed>_ai_search<tag>.json (+ _report.txt)
param([string]$Tag = "_auto", [Parameter(ValueFromRemainingArguments = $true)][int[]]$Seeds)
$root = Split-Path -Parent $PSScriptRoot
$wsl = "/mnt/" + $root.Substring(0, 1).ToLower() + ($root.Substring(2) -replace '\\', '/')   # this folder, as WSL sees it
foreach ($s in $Seeds) {
    $sim = Start-Process wsl -ArgumentList "-d Ubuntu-24.04 -u root -- bash $wsl/sim_gz/run_mission_sim.sh $s" -PassThru -WindowStyle Hidden
    $ok = $false
    foreach ($i in 1..60) {
        Start-Sleep 3
        try { $c = New-Object Net.Sockets.TcpClient('localhost', 5599); $c.Close(); $ok = $true; break } catch {}
    }
    if (-not $ok) { "s${s}: bridge did not start"; continue }
    cmd /c "python `"$root\sim_gz\ai\gz_mission.py`" --seed $s --tag $Tag > `"$root\outputs\pipeline_logs\gz$Tag`_s$s.log`" 2>&1"
    Select-String -Path "$root\outputs\pipeline_logs\gz$Tag`_s$s.log" -Pattern "RESULT|position estimate" | ForEach-Object { $_.Line }
    wsl -d Ubuntu-24.04 -u root -- bash $wsl/sim_gz/stop_sim.sh | Out-Null
    Stop-Process -Id $sim.Id -ErrorAction SilentlyContinue
    Start-Sleep 3
}
