#requires -Version 5.1
param([switch]$ReadOnlyMode)
$ErrorActionPreference = 'Stop'
$checks = 0
function Assert-Bench { param([bool]$Condition, [string]$Message)
    if (-not $Condition) { throw "FAIL: $Message" }
    $script:checks++
    Write-Output "PASS: $Message"
}
function Click-WithoutShowing { param($Button)
    $method = [Windows.Forms.Control].GetMethod('OnClick', [Reflection.BindingFlags]'Instance,NonPublic')
    [void]$method.Invoke($Button, @([EventArgs]::Empty))
}
Add-Type -TypeDefinition @'
using System;
using System.Collections.Generic;
public class BenchFakeSerial {
    public string PortName = "COM11";
    public bool IsOpen, Disposed, FailOpen, FailRead, FailWrite, FailClose;
    public int CloseCount, DisposeCount;
    public string Input = "";
    public List<string> Sent = new List<string>();
    public int BytesToRead { get { if(FailRead) throw new System.IO.IOException("simulated unplug"); return Input.Length; } }
    public void Open() { if(FailOpen) throw new UnauthorizedAccessException("simulated port busy"); IsOpen=true; }
    public void Close() { CloseCount++; if(FailClose) throw new System.IO.IOException("simulated close failure"); IsOpen=false; }
    public void Dispose() { Disposed=true; DisposeCount++; IsOpen=false; }
    public void WriteLine(string value) { if(FailWrite) throw new System.IO.IOException("simulated write failure"); if(!IsOpen) throw new InvalidOperationException("closed"); Sent.Add(value); }
    public string ReadExisting() { string value=Input; Input=""; return value; }
}
'@
$sourcePath = Join-Path $PSScriptRoot 'motor_bench.ps1'
$tokens = $null; $parseErrors = $null
[void][Management.Automation.Language.Parser]::ParseFile($sourcePath, [ref]$tokens, [ref]$parseErrors)
Assert-Bench ($parseErrors.Count -eq 0) 'complete production file parses'
$source = [IO.File]::ReadAllText($sourcePath)
Assert-Bench (-not $source.Contains('.GetNewClosure()')) 'callbacks use one shared script scope'
# Build actual controls/callbacks without displaying the form or opening hardware.
$source = $source.Replace('[void]$form.ShowDialog()', '')
. ([scriptblock]::Create($source)) -ReadOnly:$ReadOnlyMode
$script:readTimer.Stop()
$settings = New-BenchSerialPort 'COM11'
Assert-Bench ($settings.BaudRate -eq 115200 -and $settings.DataBits -eq 8 -and
    $settings.Parity -eq 'None' -and $settings.StopBits -eq 'One' -and
    $settings.Handshake -eq 'None' -and -not $settings.DtrEnable -and
    -not $settings.RtsEnable -and $settings.NewLine -eq "`r`n") '115200 8N1, handshake, DTR/RTS and CRLF preserved'
$settings.Dispose()
function New-BenchSerialPort { param([string]$PortName) return $script:nextFake }
try {
    Assert-Bench ($script:sp -eq $null -and -not $script:MotionOk) 'startup has no port or drive permission'
    $comboPort.Text = 'COM11'
    $script:nextFake = [BenchFakeSerial]::new(); $first = $script:nextFake
    Click-WithoutShowing $btnConnect
    Assert-Bench ([object]::ReferenceEquals($script:sp, $first) -and $first.IsOpen -and $btnConnect.Text -eq '断开') 'connect callback shares the opened port with reader functions'
    Assert-Bench ($first.Sent.Count -eq 1 -and $first.Sent[0] -eq 'S') 'connection sends only S'
    $first.Input = "motion ok   : yes`r"
    Read-SerialLines
    Assert-Bench (-not $script:MotionOk) 'fragmented telemetry waits for complete line'
    $first.Input = "`nfaults      : 0x0000`r`nencoder cpr : 0 (UNCALIBRATED)`r`nrc          : off lin 0 turn 0 age 0 ms ok 0 stop 0 rej 0`r`n"
    Read-SerialLines
    Assert-Bench ($script:MotionOk -and $script:Faults -eq '0000' -and $script:RcState -eq 'off' -and $script:HasResponse) 'v1.2.1 status updates shared safety state'
    Assert-Bench ($script:MotorUi.L.Actual.Text -match 'N/A') 'RPM stays unavailable until CPR is calibrated'
    [void](Parse-TelemetryLine 'T=10 VS=ok CS=ok L=-12/300 R=8/400 C=0 F=0000')
    [void](Parse-TelemetryLine '  encoder 0 : pos -25 delta -3 counts/s -30')
    [void](Parse-TelemetryLine 'motor 1     : rpm 8 duty 400 logical fwd PH H inv 1 awake y drive yes')
    Assert-Bench ($script:MotorState.L.Rpm -eq -12 -and $script:MotorState.L.Pos -eq -25 -and $script:MotorState.R.PH -eq 'H') 'heartbeat, encoder and motor fields parse'
    if ($ReadOnlyMode) {
        Assert-Bench (@($script:MotionControls | Where-Object Enabled).Count -eq 0) 'all motion/fault/RC controls are disabled in diagnosis'
        foreach ($command in @('D 800 800', 'B', 'X', 'F', 'Y 0', 'K 4532', 'M 1 0', 'T 1 1', 'W 1', 'N 1 0')) {
            $count = $first.Sent.Count; $allowed = Send-Cmd $command
            Assert-Bench (-not $allowed -and $first.Sent.Count -eq $count) "diagnosis blocks $command"
        }
        Click-WithoutShowing $btnHelp
        Assert-Bench ($first.Sent[$first.Sent.Count-1] -eq '?') 'diagnosis permits help query'
    } else {
        $count = $first.Sent.Count
        Set-MotorDirection 'L' 1
        Assert-Bench ($first.Sent.Count -eq $count -and $script:MotorState.L.Direction -eq 0) 'firmware gate blocks drive'
        $script:FirmwareCheck.Checked = $true; $script:RcState = 'ARMED'
        Set-MotorDirection 'L' 1
        Assert-Bench ($first.Sent.Count -eq $count) 'RC gate blocks drive'
        $script:RcState = 'off'; $script:Faults = '0001'
        Set-MotorDirection 'L' 1
        Assert-Bench ($first.Sent.Count -eq $count) 'fault gate blocks drive'
        $script:Faults = '0000'; $script:MotionOk = $false
        Set-MotorDirection 'L' 1
        Assert-Bench ($first.Sent.Count -eq $count) 'permission gate blocks drive'
        $script:MotionOk = $true
        $leftForward = @($script:MotorUi.L.Group.Controls | Where-Object Text -eq '逻辑前进')[0]
        $rightForward = @($script:MotorUi.R.Group.Controls | Where-Object Text -eq '逻辑前进')[0]
        Click-WithoutShowing $leftForward
        Assert-Bench ($first.Sent[$first.Sent.Count-1] -eq 'D 800 0') 'left callback uses sender motor identity'
        Click-WithoutShowing $rightForward
        Assert-Bench ($first.Sent[$first.Sent.Count-1] -eq 'D 800 800') 'right forward stays positive without double PH inversion'
        $script:syncCheck.Checked = $true; $script:MotorUi.L.Track.Value = 500
        Assert-Bench ($script:MotorState.L.Duty -eq 500 -and $script:MotorState.R.Duty -eq 500 -and $script:pendingDrive) 'track callbacks synchronize and schedule send'
        $script:MotorUi.R.Numeric.Value = 600
        Assert-Bench ($script:MotorState.L.Duty -eq 600 -and $script:MotorState.R.Duty -eq 600) 'numeric callback updates synchronized wheels'
        Click-WithoutShowing $btnBothStop
        Assert-Bench (-not $script:pendingDrive -and $first.Sent[$first.Sent.Count-1] -eq 'B') 'stop cancels queued drive and sends B'
    }
    $script:pendingDrive = $true
    Click-WithoutShowing $btnConnect
    Assert-Bench ($first.Disposed -and $script:sp -eq $null -and $btnConnect.Text -eq '连接' -and $comboPort.Enabled) 'disconnect disposes port and resets UI'
    Assert-Bench (-not $script:MotionOk -and $script:RcState -eq 'unknown' -and -not $script:FirmwareCheck.Checked -and -not $script:pendingDrive) 'disconnect clears safety state and queued drive'
    if ($ReadOnlyMode) { Assert-Bench (-not $first.Sent.Contains('B')) 'diagnostic disconnect sends no B' }
    $script:nextFake = [BenchFakeSerial]::new(); $failed = $script:nextFake; $failed.FailOpen = $true
    Click-WithoutShowing $btnConnect
    Assert-Bench ($failed.Disposed -and $script:sp -eq $null -and $script:txtLog.Text -match 'UnauthorizedAccessException') 'open failure disposes object and logs exact exception'
    $script:nextFake = [BenchFakeSerial]::new(); $second = $script:nextFake
    Click-WithoutShowing $btnConnect
    Assert-Bench ($second.IsOpen -and -not $script:MotionOk -and $script:RcState -eq 'unknown') 'reconnect starts without stale permissions'
    $script:ConnectedAt = (Get-Date).AddSeconds(-4)
    Read-SerialLines
    Assert-Bench ($script:ResponseWarningShown -and $second.IsOpen) 'open with no response is distinct from open failure'
    $second.FailRead = $true
    Read-SerialLines
    Assert-Bench ($second.Disposed -and $script:sp -eq $null) 'read failure disposes port'
    $script:nextFake = [BenchFakeSerial]::new(); $third = $script:nextFake
    Click-WithoutShowing $btnConnect
    $third.FailWrite = $true; [void](Send-Cmd 'S')
    Assert-Bench ($third.Disposed -and $script:sp -eq $null) 'write failure disposes port'
    $script:sp = [BenchFakeSerial]::new(); $closed = $script:sp; $closed.FailClose = $true
    Close-BenchConnection
    Assert-Bench ($closed.Disposed -and $closed.DisposeCount -eq 1) 'Dispose runs when IsOpen is false and Close throws'
    $script:nextFake = [BenchFakeSerial]::new(); $last = $script:nextFake
    Click-WithoutShowing $btnConnect
    $closing = [Windows.Forms.FormClosingEventArgs]::new([Windows.Forms.CloseReason]::UserClosing, $false)
    $method = [Windows.Forms.Form].GetMethod('OnFormClosing', [Reflection.BindingFlags]'Instance,NonPublic')
    [void]$method.Invoke($form, @($closing))
    Assert-Bench ($last.Disposed -and $script:sp -eq $null) 'window close disposes port'
    if ($ReadOnlyMode) { Assert-Bench ($last.Sent.Count -eq 1 -and $last.Sent[0] -eq 'S') 'diagnostic window close sends only prior S' }
    # Phase-2 calibration math tests: no hardware access and no commands sent.
    Assert-Bench ((Get-QeiWrapDelta 100 150) -eq 50) 'QEI delta calculation handles normal forward movement'
    Assert-Bench ((Get-QeiWrapDelta 150 100) -eq -50) 'QEI delta calculation handles reverse movement'
    Assert-Bench ((Get-QeiWrapDelta 2147483640 -2147483640) -eq 16) 'QEI delta calculation handles positive int32 wrap'
    Assert-Bench ((Get-QeiWrapDelta -2147483640 2147483640) -eq -16) 'QEI delta calculation handles negative int32 wrap'

    # Simulate the exact detailed S response format from v1.2.1.
    $script:Calibration.Start = $null
    $script:Calibration.Pending = $true
    $script:Calibration.PendingMode = "Start"
    $script:Calibration.SnapshotStarted = $false
    $script:Calibration.SnapshotL = $null
    $script:Calibration.SnapshotR = $null
    $script:Calibration.CaptureContext = @{ Wheel="L"; Turns=10 }
    [void](Parse-TelemetryLine 'encoder 0 : pos 1000 delta 0 counts/s 0')
    Assert-Bench ($null -eq $script:Calibration.SnapshotL) 'calibration ignores stale encoder lines before a fresh uptime header'
    [void](Parse-TelemetryLine 'uptime      : 12345 ms')
    [void](Parse-TelemetryLine 'encoder 0 : pos 1000 delta 0 counts/s 0')
    [void](Parse-TelemetryLine 'encoder 1 : pos 2000 delta 0 counts/s 0')
    Assert-Bench ($script:Calibration.Start.Position -eq 1000 -and $script:Calibration.Start.Wheel -eq "L") 'fresh S snapshot captures selected wheel start position'

    $script:Calibration.Pending = $true
    $script:Calibration.PendingMode = "End"
    $script:Calibration.SnapshotStarted = $false
    $script:Calibration.SnapshotL = $null
    $script:Calibration.SnapshotR = $null
    [void](Parse-TelemetryLine 'uptime      : 12355 ms')
    [void](Parse-TelemetryLine 'encoder 0 : pos 46320 delta 45320 counts/s 4532000')
    [void](Parse-TelemetryLine 'encoder 1 : pos 2000 delta 0 counts/s 0')
    Assert-Bench ($script:Calibration.Results.L.Count -eq 1 -and [math]::Abs($script:Calibration.Results.L[0].CountsPerRev - 4532.0) -lt 0.001) 'fresh end snapshot computes QEI counts per output-shaft revolution'
    $script:Calibration.Results.L.Clear()
    $script:Calibration.Results.R.Clear()
    $script:Calibration.Start = $null

    $script:Calibration.Results.L.Clear()
    $script:Calibration.Results.R.Clear()
    foreach ($v in @(4531.0, 4532.0, 4533.0)) {
        $script:Calibration.Results.L.Add([pscustomobject]@{Index=$script:Calibration.Results.L.Count+1; Timestamp="test"; StartPosition=0; EndPosition=1; DeltaCounts=([long]($v*10)); Turns=10; CountsPerRev=$v})
    }
    foreach ($v in @(4529.0, 4530.0, 4531.0)) {
        $script:Calibration.Results.R.Add([pscustomobject]@{Index=$script:Calibration.Results.R.Count+1; Timestamp="test"; StartPosition=0; EndPosition=-1; DeltaCounts=(-[long]($v*10)); Turns=10; CountsPerRev=$v})
    }
    $sumL = Get-CalibrationSummary "L"
    $sumR = Get-CalibrationSummary "R"
    Assert-Bench ($sumL.Stable -and $sumL.Rounded -eq 4532 -and $sumL.Invert -eq 0) 'left median CPR and positive encoder sign are summarized'
    Assert-Bench ($sumR.Stable -and $sumR.Rounded -eq 4530 -and $sumR.Invert -eq 1) 'right median CPR and negative encoder sign recommend invert'
    $script:Calibration.Results.R.Add([pscustomobject]@{Index=4; Timestamp="test"; StartPosition=0; EndPosition=1; DeltaCounts=100; Turns=10; CountsPerRev=10.0})
    $sumRBad = Get-CalibrationSummary "R"
    Assert-Bench (-not $sumRBad.Stable -and -not $sumRBad.SignConsistent) 'inconsistent direction sign prevents stable calibration'
    $sourceCheck = [IO.File]::ReadAllText($sourcePath)
    Assert-Bench ($sourceCheck.Contains('Send-Cmd "S"') -and -not $sourceCheck.Contains('Send-Cmd "K ')) 'calibration capture only queries S and never applies global K'
    Write-Output "All $script:checks checks passed; fake serial only; no hardware port opened."
} finally {
    if ($script:sp) { Close-BenchConnection }
    if ($script:sendTimer) { $script:sendTimer.Dispose() }
    if ($script:readTimer) { $script:readTimer.Dispose() }
    if ($script:form) { $script:form.Dispose() }
}
