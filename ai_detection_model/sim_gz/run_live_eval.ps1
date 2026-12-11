# Live closed-loop evaluation in Gazebo: one mission per building, simulator restarted for each.
#   powershell -File sim_gz\run_live_eval.ps1 137 138 139
# Logs: outputs\pipeline_logs\gz_auto_s<seed>.log ; results: outputs\search\gz_mission_s<seed>_ai_search_auto.json
param([Parameter(ValueFromRemainingArguments = $true)][int[]]$Seeds)
$root = Split-Path -Parent $PSScriptRoot
foreach ($s in $Seeds) {
    $sim = Start-Process wsl -ArgumentList "-d Ubuntu-24.04 -u root -- bash /mnt/c/Users/mmbsb/Desktop/ai-detection-model/sim_gz/run_mission_sim.sh $s" -PassThru -WindowStyle Hidden
    $ok = $false
    foreach ($i in 1..60) {
        Start-Sleep 3
        try { $c = New-Object Net.Sockets.TcpClient('localhost', 5599); $c.Close(); $ok = $true; break } catch {}
    }
    if (-not $ok) { "s${s}: bridge did not start"; continue }
    cmd /c "python `"$root\sim_gz\ai\gz_mission.py`" --seed $s --tag _auto > `"$root\outputs\pipeline_logs\gz_auto_s$s.log`" 2>&1"
    Select-String -Path "$root\outputs\pipeline_logs\gz_auto_s$s.log" -Pattern "RESULT|position estimate" | ForEach-Object { $_.Line }
    wsl -d Ubuntu-24.04 -u root -- bash /mnt/c/Users/mmbsb/Desktop/ai-detection-model/sim_gz/stop_sim.sh | Out-Null
    Stop-Process -Id $sim.Id -ErrorAction SilentlyContinue
    Start-Sleep 3
}
