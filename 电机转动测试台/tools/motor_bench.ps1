#requires -Version 5.1
<#
R6 Encoder Calibration Bench v1.1.1
Target firmware: R6_TM4C_Controller_CCS v1.2.1
Interface: UART0 / ICDI virtual COM port, 115200 8N1

Open-loop command protocol:
    D <left_permille> <right_permille>
    Signed range -1000..1000. Positive = logical vehicle-forward on either side.
    The v1.2.1 motor driver applies the right-side mirrored PH inversion.
    B = normal active-brake stop; X = latched emergency stop; F = clear fault.
    S = detailed status; ? = firmware help.
No K/CPR calibration, PI/closed-loop, W 1 or camera disable commands are sent.
#>

param(
    [string]$Port = "auto",
    [ValidateRange(1, 4000000)][int]$Baud = 115200,
    [switch]$ReadOnly
)

$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing

$script:sp = $null
$script:rxBuffer = ""
$script:form = $null
$script:txtLog = $null
$script:readTimer = $null
$script:sendTimer = $null
$script:pendingDrive = $false
$script:syncingSliders = $false
$script:syncCheck = $null
$script:statusLabels = @{}
$script:MotorUi = @{}
$script:MotorState = @{
    L = [pscustomobject]@{ Direction = 0; Duty = 800; Rpm = 0; DutyActual = 0; Pos = 0; Delta = 0; CountsPerSec = 0; Awake = "n"; Drive = "no"; PH = "?"; Logical = "fwd" }
    R = [pscustomobject]@{ Direction = 0; Duty = 800; Rpm = 0; DutyActual = 0; Pos = 0; Delta = 0; CountsPerSec = 0; Awake = "n"; Drive = "no"; PH = "?"; Logical = "fwd" }
}
$script:EncoderCpr = 0
$script:RcState = "unknown"
$script:FirmwareVersion = "未识别（请确认 v1.2.1）"
$script:FirmwareCheck = $null
$script:MotionOk = $false
$script:LastHeartbeat = ""
$script:Faults = "----"
$script:LastCommandedLeft = 0
$script:LastCommandedRight = 0
$script:HasResponse = $false
$script:ConnectedAt = [datetime]::MinValue
$script:ResponseWarningShown = $false
$script:PortDescriptions = @{}
$script:MotionControls = [System.Collections.Generic.List[System.Windows.Forms.Control]]::new()
$script:lblConnection = $null
$script:btnCalibration = $null

# Phase 2 calibration state. Captures are read-only S queries; no K/E/D/B/X
# command is sent by the calibration wizard.
$script:Calibration = @{
    Pending = $false
    PendingMode = ""
    SnapshotStarted = $false
    SnapshotL = $null
    SnapshotR = $null
    PendingSince = [datetime]::MinValue
    Start = $null
    Results = @{
        L = [System.Collections.Generic.List[object]]::new()
        R = [System.Collections.Generic.List[object]]::new()
    }
    Window = $null
    Controls = @{}
    ProfilePath = (Join-Path $env:LOCALAPPDATA "R6MotorBench\encoder_calibration.json")
    ProfileLoaded = $false
}

function Cancel-PendingDrive {
    $script:pendingDrive = $false
    if ($script:sendTimer) { $script:sendTimer.Stop() }
}

function Reset-ConnectionState {
    Cancel-PendingDrive
    $script:rxBuffer = ""
    $script:HasResponse = $false
    $script:ResponseWarningShown = $false
    $script:ConnectedAt = [datetime]::MinValue
    $script:FirmwareVersion = "未识别（请确认 v1.2.1）"
    if ($script:FirmwareCheck) { $script:FirmwareCheck.Checked = $false }
    $script:MotionOk = $false
    $script:Faults = "----"
    $script:RcState = "unknown"
    $script:EncoderCpr = 0
    $script:LastHeartbeat = ""
    $script:LastCommandedLeft = 0
    $script:LastCommandedRight = 0
    if ($script:Calibration) {
        $script:Calibration.Pending = $false
        $script:Calibration.PendingMode = ""
        $script:Calibration.SnapshotStarted = $false
        $script:Calibration.Start = $null
        $script:Calibration.SnapshotL = $null
        $script:Calibration.SnapshotR = $null
        if ($script:Calibration.Window) { Update-CalibrationUi }
    }
    foreach ($id in @("L", "R")) {
        $state = $script:MotorState[$id]
        $state.Direction = 0; $state.Rpm = 0; $state.DutyActual = 0
        $state.Pos = 0; $state.Delta = 0; $state.CountsPerSec = 0
        $state.Awake = "?"; $state.PH = "?"; $state.Drive = "unknown"
    }
    $texts = @{
        Firmware = "固件版本：未识别（请确认 v1.2.1）"
        Motion = "驱动许可：unknown"; Fault = "FAULT 0x----"
        Rc = "ESP32 遥控：unknown"; Cpr = "CPR 未标定"
        Camera = "Camera 1：unknown"; Heartbeat = "等待 T=... 遥测"
    }
    foreach ($key in $texts.Keys) {
        if ($script:statusLabels.ContainsKey($key)) { $script:statusLabels[$key].Text = $texts[$key] }
    }
    Update-MotorPanels
}

function Update-ConnectionUi {
    $connected = $null -ne $script:sp -and $script:sp.IsOpen
    $btnConnect.Text = if ($connected) { "断开" } else { "连接" }
    $btnConnect.BackColor = if ($connected) { $script:ColorRed } else { $script:ColorBlue }
    $comboPort.Enabled = -not $connected
    $btnRefresh.Enabled = -not $connected
    foreach ($control in $script:MotionControls) { $control.Enabled = $connected -and -not $ReadOnly }
    if ($script:btnCalibration) { $script:btnCalibration.Enabled = $connected -and -not $ReadOnly }
    if (-not $connected -and $script:lblConnection) { $script:lblConnection.Text = "未连接；需重新连接并确认状态" }
}

function Close-BenchConnection {
    param([switch]$SendStop)
    Cancel-PendingDrive
    $serial = $script:sp
    $script:sp = $null
    if ($null -ne $serial) {
        try {
            if ($serial.IsOpen -and $SendStop -and -not $ReadOnly) {
                try {
                    $serial.WriteLine("B")
                    Write-Log "TX  B（正常断开前停止）"
                    Start-Sleep -Milliseconds 60
                } catch { Write-Log ("断开前停止未确认：" + $_.Exception.Message) }
            }
        } finally {
            # Dispose must run even if Close fails or IsOpen is already false.
            try { $serial.Close() } catch { Write-Log ("关闭串口：" + $_.Exception.Message) }
            try { $serial.Dispose() } catch { Write-Log ("释放串口：" + $_.Exception.Message) }
        }
    }
    Reset-ConnectionState
    Update-ConnectionUi
}

function New-BenchSerialPort {
    param([string]$PortName)
    $serial = [System.IO.Ports.SerialPort]::new($PortName, $Baud, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $serial.Handshake = [System.IO.Ports.Handshake]::None
    $serial.NewLine = "`r`n"
    $serial.DtrEnable = $false
    $serial.RtsEnable = $false
    $serial.ReadTimeout = 50
    $serial.WriteTimeout = 250
    return $serial
}

# ---- Theme -----------------------------------------------------------------
$script:ColorBg      = [System.Drawing.Color]::FromArgb(25, 28, 33)
$script:ColorPanel   = [System.Drawing.Color]::FromArgb(36, 40, 47)
$script:ColorPanel2  = [System.Drawing.Color]::FromArgb(19, 22, 27)
$script:ColorText    = [System.Drawing.Color]::FromArgb(232, 235, 240)
$script:ColorMuted   = [System.Drawing.Color]::FromArgb(160, 170, 182)
$script:ColorGreen   = [System.Drawing.Color]::FromArgb(70, 180, 115)
$script:ColorBlue    = [System.Drawing.Color]::FromArgb(70, 135, 205)
$script:ColorRed     = [System.Drawing.Color]::FromArgb(190, 65, 65)
$script:ColorOrange  = [System.Drawing.Color]::FromArgb(210, 145, 55)
$script:FontUi       = [System.Drawing.Font]::new("Microsoft YaHei UI", 9)
$script:FontBold     = [System.Drawing.Font]::new("Microsoft YaHei UI", 10, [System.Drawing.FontStyle]::Bold)
$script:FontTitle    = [System.Drawing.Font]::new("Microsoft YaHei UI", 12, [System.Drawing.FontStyle]::Bold)
$script:FontMono     = [System.Drawing.Font]::new("Consolas", 9)

function Add-UiLabel {
    param(
        [System.Windows.Forms.Control]$Parent,
        [string]$Text,
        [int]$X, [int]$Y, [int]$W, [int]$H,
        [System.Drawing.Font]$Font = $script:FontUi,
        [System.Drawing.Color]$Color = $script:ColorText
    )
    $label = New-Object System.Windows.Forms.Label
    $label.Text = $Text
    $label.Location = [System.Drawing.Point]::new($X, $Y)
    $label.Size = [System.Drawing.Size]::new($W, $H)
    $label.Font = $Font
    $label.ForeColor = $Color
    $label.BackColor = [System.Drawing.Color]::Transparent
    [void]$Parent.Controls.Add($label)
    return $label
}

function Add-UiButton {
    param(
        [System.Windows.Forms.Control]$Parent,
        [string]$Text,
        [int]$X, [int]$Y, [int]$W, [int]$H,
        [System.Drawing.Color]$BackColor = $script:ColorPanel,
        [System.Drawing.Color]$ForeColor = $script:ColorText
    )
    $button = New-Object System.Windows.Forms.Button
    $button.Text = $Text
    $button.Location = [System.Drawing.Point]::new($X, $Y)
    $button.Size = [System.Drawing.Size]::new($W, $H)
    $button.FlatStyle = [System.Windows.Forms.FlatStyle]::Flat
    $button.FlatAppearance.BorderColor = [System.Drawing.Color]::FromArgb(75, 82, 92)
    $button.BackColor = $BackColor
    $button.ForeColor = $ForeColor
    $button.Font = $script:FontBold
    [void]$Parent.Controls.Add($button)
    return $button
}

function Write-Log {
    param([string]$Text)
    if (-not $script:txtLog) { return }
    $script:txtLog.AppendText(("[" + (Get-Date -Format "HH:mm:ss.fff") + "] " + $Text + "`r`n"))
    if ($script:txtLog.TextLength -gt 50000) {
        $script:txtLog.Text = $script:txtLog.Text.Substring($script:txtLog.TextLength - 35000)
    }
    $script:txtLog.SelectionStart = $script:txtLog.TextLength
    $script:txtLog.ScrollToCaret()
}

function Send-Cmd {
    param([string]$Command)
    if ($ReadOnly -and $Command -notin @("S", "?")) {
        Write-Log ("只读诊断已拦截：" + $Command)
        return $false
    }
    if (-not $script:sp -or -not $script:sp.IsOpen) {
        Write-Log "未连接串口，无法发送：$Command"
        return $false
    }
    try {
        $script:sp.WriteLine($Command)
        Write-Log ("TX  " + $Command)
        return $true
    }
    catch {
        Write-Log ("发送失败：" + $_.Exception.Message)
        Close-BenchConnection
        return $false
    }
}

function Get-SignedDuty {
    param([string]$MotorId)
    $state = $script:MotorState[$MotorId]
    if ($state.Direction -eq 0 -or $state.Duty -le 0) { return 0 }
    return ([int]$state.Direction * [int]$state.Duty)
}

function Send-Drive {
    if ($ReadOnly -or -not $script:sp -or -not $script:sp.IsOpen) {
        Set-AllStopped
        Write-Log "已阻止运动命令：只读诊断或未连接串口"
        return
    }
    $left = Get-SignedDuty "L"
    $right = Get-SignedDuty "R"
    if ($left -ne 0 -or $right -ne 0) {
        if (-not $script:FirmwareCheck -or -not $script:FirmwareCheck.Checked) {
            Set-AllStopped
            Write-Log "已阻止运动命令：请先确认板载固件为 v1.2.1"
            return
        }
        if ($script:RcState -notmatch '^off$') {
            Set-AllStopped
            Write-Log "已阻止运动命令：尚未确认 ESP32 遥控为 off；查询状态或点击 Y 0"
            return
        }
        if (-not $script:MotionOk -or $script:Faults -ne "0000") {
            Set-AllStopped
            Write-Log ("已阻止运动命令：motion ok={0}, faults=0x{1}；请检查并清除故障" -f $script:MotionOk, $script:Faults)
            return
        }
    }
    if ($left -eq 0 -and $right -eq 0) {
        if (Send-Cmd "B") {
            $script:LastCommandedLeft = 0
            $script:LastCommandedRight = 0
        }
    }
    else {
        if (Send-Cmd ("D {0} {1}" -f $left, $right)) {
            $script:LastCommandedLeft = $left
            $script:LastCommandedRight = $right
        }
    }
    Update-MotorPanels
}

function Schedule-DriveSend {
    $left = Get-SignedDuty "L"
    $right = Get-SignedDuty "R"
    # Do not spam B while changing sliders with both wheels already stopped.
    # But do transmit the transition from a previously non-zero pair to 0/0.
    if ($left -eq 0 -and $right -eq 0 -and
        $script:LastCommandedLeft -eq 0 -and $script:LastCommandedRight -eq 0) {
        return
    }
    $script:pendingDrive = $true
    $script:sendTimer.Stop()
    $script:sendTimer.Start()
}

function Update-OneMotorPanel {
    param([string]$MotorId)
    if (-not $script:MotorUi.ContainsKey($MotorId)) { return }
    $state = $script:MotorState[$MotorId]
    $ui = $script:MotorUi[$MotorId]

    if ($state.Direction -gt 0) { $dir = "逻辑前进" }
    elseif ($state.Direction -lt 0) { $dir = "逻辑后退" }
    else { $dir = "停止" }

    $ui.Target.Text = ("指令：{0}  |  设定 PWM：{1}‰ ({2}%)" -f $dir, $state.Duty, [math]::Round($state.Duty / 10.0, 1))
    if ($script:EncoderCpr -gt 0) {
        $rpmText = ("RPM {0}" -f $state.Rpm)
    }
    else {
        $rpmText = "RPM N/A（CPR 未标定）"
    }
    $ui.Actual.Text = ("实际：{0}  |  PWM {1}‰  |  nSLEEP {2}  |  PH {3}" -f $rpmText, $state.DutyActual, $state.Awake, $state.PH)
    $ui.Encoder.Text = ("QEI pos {0}   delta {1}   counts/s {2}" -f $state.Pos, $state.Delta, $state.CountsPerSec)
}

function Update-MotorPanels {
    Update-OneMotorPanel "L"
    Update-OneMotorPanel "R"
}

function Set-MotorDirection {
    param([string]$MotorId, [int]$Direction)
    $script:MotorState[$MotorId].Direction = $Direction
    Update-OneMotorPanel $MotorId
    Send-Drive
}

function Set-MotorStop {
    param([string]$MotorId)
    $script:MotorState[$MotorId].Direction = 0
    Update-OneMotorPanel $MotorId
    if ($script:RcState -notmatch '^off$') {
        # If RC ownership is unknown/armed, prefer a global normal stop rather
        # than issue a mixed pair command that the ESP32 loop could overwrite.
        Set-AllStopped
        [void](Send-Cmd "B")
        Write-Log "因 RC 状态不是已确认的 off，单轮停止升级为双轮正常停止"
        return
    }
    Send-Drive
}

function Set-MotorDutyFromControl {
    param([string]$MotorId, [int]$Value)
    $Value = [math]::Max(0, [math]::Min(1000, $Value))
    $script:MotorState[$MotorId].Duty = $Value
    if ($script:MotorUi.ContainsKey($MotorId)) {
        $ui = $script:MotorUi[$MotorId]
        if ($ui.Track.Value -ne $Value) {
            $script:syncingSliders = $true
            $ui.Track.Value = $Value
            $ui.Numeric.Value = [decimal]$Value
            $script:syncingSliders = $false
        }
    }
    if ($Value -eq 0) {
        $script:MotorState[$MotorId].Direction = 0
    }
    Update-OneMotorPanel $MotorId
}

function Set-AllStopped {
    Cancel-PendingDrive
    $script:MotorState["L"].Direction = 0
    $script:MotorState["R"].Direction = 0
    Update-MotorPanels
}

function Refresh-ComPorts {
    param($Combo)
    $oldText = $Combo.Text
    $Combo.Items.Clear()
    $script:PortDescriptions = @{}
    # Registry-only friendly-name lookup avoids blocking the UI on WMI/CIM.
    $devices = @(Get-ItemProperty -Path 'HKLM:\SYSTEM\CurrentControlSet\Enum\USB\*\*' -ErrorAction SilentlyContinue)
    foreach ($device in $devices) {
        if ($device.FriendlyName -match '\((COM\d+)\)') {
            $script:PortDescriptions[$Matches[1]] = [string]$device.FriendlyName
        }
    }
    $ports = @([System.IO.Ports.SerialPort]::GetPortNames() | Where-Object { $_ -match '^COM[1-9]\d*$' } | Sort-Object { [int]($_ -replace '^COM', '') } -Unique)
    foreach ($p in $ports) { [void]$Combo.Items.Add($p) }

    if ($Port -ne "auto" -and $ports -contains $Port) {
        $Combo.Text = $Port
    }
    elseif ($oldText -and $ports -contains $oldText) {
        $Combo.Text = $oldText
    }
    elseif (@($ports | Where-Object { $script:PortDescriptions[$_] -match 'Stellaris|Tiva|TM4C|ICDI' }).Count -eq 1) {
        $Combo.Text = @($ports | Where-Object { $script:PortDescriptions[$_] -match 'Stellaris|Tiva|TM4C|ICDI' })[0]
    }
    elseif ($ports.Count -eq 1) {
        $Combo.Text = $ports[0]
    }
    else {
        $Combo.Text = ""
    }
    if ($script:txtLog) {
        foreach ($p in $ports) { Write-Log ("端口：{0} {1}" -f $p, $script:PortDescriptions[$p]) }
    }
}


function Get-QeiWrapDelta {
    param([long]$StartPosition, [long]$EndPosition)
    # Firmware prints the QEI free-running 32-bit counter as signed int32.
    # Convert the subtraction back to the shortest signed 32-bit delta.
    [long]$delta = $EndPosition - $StartPosition
    if ($delta -gt 2147483647L) { $delta -= 4294967296L }
    elseif ($delta -lt -2147483648L) { $delta += 4294967296L }
    return $delta
}

function Get-CalibrationSummary {
    param([ValidateSet("L","R")][string]$MotorId)
    $trials = @($script:Calibration.Results[$MotorId].ToArray())
    if ($trials.Count -eq 0) {
        return [pscustomobject]@{
            MotorId=$MotorId; Count=0; Median=0.0; Rounded=0
            Mean=0.0; StdDev=0.0; SpreadPercent=0.0
            Sign=0; SignConsistent=$false; Invert=0; Stable=$false
        }
    }

    $values = @($trials | ForEach-Object { [double]$_.CountsPerRev } | Sort-Object)
    $n = $values.Count
    if (($n % 2) -eq 1) { $median = [double]$values[[int][math]::Floor($n / 2)] }
    else { $median = ([double]$values[($n / 2) - 1] + [double]$values[$n / 2]) / 2.0 }

    $mean = ($values | Measure-Object -Average).Average
    $variance = 0.0
    foreach ($v in $values) { $variance += ([double]$v - [double]$mean) * ([double]$v - [double]$mean) }
    $stdDev = [math]::Sqrt($variance / [double]$n)
    $minValue = [double]$values[0]
    $maxValue = [double]$values[$n - 1]
    $spread = if ($median -gt 0) { (($maxValue - $minValue) / $median) * 100.0 } else { 100.0 }

    $signs = @($trials | ForEach-Object { if ([long]$_.DeltaCounts -lt 0) { -1 } else { 1 } } | Sort-Object -Unique)
    $consistent = ($signs.Count -eq 1)
    $sign = if ($consistent) { [int]$signs[0] } else { 0 }
    # If forward wheel rotation produced negative raw counts, firmware I <motor> 1
    # will invert the encoder speed sign in a later, separately authorized phase.
    $invert = if ($consistent -and $sign -lt 0) { 1 } else { 0 }
    $stable = ($n -ge 3 -and $consistent -and $spread -le 5.0)

    return [pscustomobject]@{
        MotorId=$MotorId; Count=$n; Median=$median
        Rounded=[int][math]::Round($median, 0, [MidpointRounding]::AwayFromZero)
        Mean=[double]$mean; StdDev=[double]$stdDev
        SpreadPercent=[double]$spread; Sign=$sign
        SignConsistent=$consistent; Invert=$invert; Stable=$stable
    }
}

function Get-SelectedCalibrationWheel {
    if (-not $script:Calibration.Controls.ContainsKey("Wheel")) { return "L" }
    if ($script:Calibration.Controls.Wheel.SelectedIndex -eq 1) { return "R" }
    return "L"
}

function Update-CalibrationUi {
    $c = $script:Calibration.Controls
    if (-not $c -or $c.Count -eq 0) { return }

    $connected = ($null -ne $script:sp -and $script:sp.IsOpen)
    $firmwareOk = ($script:FirmwareCheck -and $script:FirmwareCheck.Checked)
    $rcOk = ($script:RcState -eq "off")
    $faultOk = ($script:Faults -eq "0000")
    $motionOk = [bool]$script:MotionOk
    $isolationOk = ($c.Safety.Checked -eq $true)

    $status = "串口: {0} | 固件确认: {1} | RC: {2} | Motion: {3} | Fault: {4}" -f `
        $(if($connected){"已连接"}else{"断开"}), `
        $(if($firmwareOk){"v1.2.1"}else{"未确认"}), `
        $script:RcState, `
        $(if($motionOk){"yes"}else{"no"}), `
        $script:Faults
    $c.State.Text = $status

    $canCapture = ($connected -and $firmwareOk -and $rcOk -and
                   $isolationOk -and -not $script:Calibration.Pending)
    $hasStart = ($null -ne $script:Calibration.Start)
    $c.CaptureStart.Enabled = ($canCapture -and -not $hasStart)
    $c.CaptureEnd.Enabled = ($canCapture -and $hasStart)
    $c.CancelTrial.Enabled = ($hasStart -and -not $script:Calibration.Pending)
    $c.Wheel.Enabled = (-not $hasStart -and -not $script:Calibration.Pending)
    $c.Turns.Enabled = (-not $hasStart -and -not $script:Calibration.Pending)

    $left = Get-CalibrationSummary "L"
    $right = Get-CalibrationSummary "R"

    foreach ($entry in @(@{Key="L"; Summary=$left}, @{Key="R"; Summary=$right})) {
        $s = $entry.Summary
        $label = $c["Summary" + $entry.Key]
        if ($s.Count -eq 0) {
            $label.Text = ("{0}: 尚无测量" -f $(if($entry.Key -eq "L"){"左轮 M0"}else{"右轮 M1"}))
            $label.ForeColor = $script:ColorMuted
        }
        else {
            $quality = if ($s.Stable) { "稳定（3 次以上，离散度 ≤5%）" }
                       elseif (-not $s.SignConsistent) { "方向符号不一致，需重测" }
                       else { "暂定 {0}/3 次" -f $s.Count }
            $label.Text = ("{0}: {1} counts/rev | {2} 次 | spread {3:N2}% | invert {4} | {5}" -f `
                $(if($entry.Key -eq "L"){"左轮 M0"}else{"右轮 M1"}), `
                $s.Rounded, $s.Count, $s.SpreadPercent, $s.Invert, $quality)
            $label.ForeColor = if ($s.Stable) { $script:ColorGreen } else { $script:ColorOrange }
        }
    }

    $c.Trials.BeginUpdate()
    $c.Trials.Items.Clear()
    foreach ($wheelId in @("L","R")) {
        foreach ($trial in $script:Calibration.Results[$wheelId]) {
            $wheelName = if ($wheelId -eq "L") { "左轮 M0" } else { "右轮 M1" }
            $c.Trials.Items.Add(("{0} #{1}: start {2}, end {3}, Δ {4}, {5} 圈 → {6:N2} counts/rev, sign {7}" -f `
                $wheelName, $trial.Index, $trial.StartPosition, $trial.EndPosition,
                $trial.DeltaCounts, $trial.Turns, $trial.CountsPerRev,
                $(if($trial.DeltaCounts -lt 0){"-"}else{"+"}))) | Out-Null
        }
    }
    $c.Trials.EndUpdate()

    $c.SaveButton.Enabled = ($left.Stable -and $right.Stable -and -not $script:Calibration.Pending -and -not $hasStart)
    $c.CopyButton.Enabled = (($left.Count -gt 0 -or $right.Count -gt 0) -and -not $script:Calibration.Pending)
    $c.ClearButton.Enabled = ($script:Calibration.Results[(Get-SelectedCalibrationWheel)].Count -gt 0 -and -not $script:Calibration.Pending -and -not $hasStart)

    if ($script:Calibration.Pending) {
        $c.CaptureState.Text = "正在请求新的 SR 快照；等待 encoder 0 和 encoder 1 两行..."
    }
    elseif ($hasStart) {
        $c.CaptureState.Text = ("起点已记录：{0} pos={1}，计划旋转 {2} 圈；完成后点击【读取终点】" -f `
            $(if($script:Calibration.Start.Wheel -eq "L"){"左轮 M0"}else{"右轮 M1"}),
            $script:Calibration.Start.Position, $script:Calibration.Start.Turns)
    }
    else {
        $c.CaptureState.Text = "尚未开始本次测量。先读取起点，再手动转动指定圈数，最后读取终点。"
    }
}

function Reset-CalibrationCapture {
    param([string]$Reason = "")
    $script:Calibration.Pending = $false
    $script:Calibration.PendingMode = ""
    $script:Calibration.SnapshotStarted = $false
    $script:Calibration.SnapshotL = $null
    $script:Calibration.SnapshotR = $null
    $script:Calibration.Start = $null
    if ($Reason) { Write-Log ("编码器标定：本次测量已取消：" + $Reason) }
    Update-CalibrationUi
}

function Complete-CalibrationSnapshot {
    if (-not $script:Calibration.Pending -or
        $null -eq $script:Calibration.SnapshotL -or
        $null -eq $script:Calibration.SnapshotR) { return }

    $mode = $script:Calibration.PendingMode
    $leftPos = [long]$script:Calibration.SnapshotL
    $rightPos = [long]$script:Calibration.SnapshotR
    $script:Calibration.Pending = $false
    $script:Calibration.PendingMode = ""
    $script:Calibration.SnapshotStarted = $false

    if ($mode -eq "Start") {
        $ctx = $script:Calibration.CaptureContext
        $position = if ($ctx.Wheel -eq "L") { $leftPos } else { $rightPos }
        $script:Calibration.Start = [pscustomobject]@{
            Wheel = $ctx.Wheel
            Turns = [int]$ctx.Turns
            Position = $position
            LeftPosition = $leftPos
            RightPosition = $rightPos
            CapturedAt = (Get-Date).ToString("o")
        }
        Write-Log ("标定起点：{0} pos={1}，计划 {2} 圈" -f $ctx.Wheel, $position, $ctx.Turns)
    }
    elseif ($mode -eq "End") {
        $start = $script:Calibration.Start
        if ($null -eq $start) {
            Write-Log "标定终点已收到，但起点不存在；请重新读取起点"
        }
        else {
            $endPosition = if ($start.Wheel -eq "L") { $leftPos } else { $rightPos }
            $delta = Get-QeiWrapDelta ([long]$start.Position) ([long]$endPosition)
            if ($delta -eq 0) {
                Write-Log "本次 QEI 增量为 0；未添加结果。请检查编码器供电、A/B 接线和手动旋转是否真正带动输出轴。"
                $script:Calibration.Start = $null
            }
            else {
                $list = $script:Calibration.Results[$start.Wheel]
                $trial = [pscustomobject]@{
                    Index = $list.Count + 1
                    Timestamp = (Get-Date).ToString("o")
                    StartPosition = [long]$start.Position
                    EndPosition = [long]$endPosition
                    DeltaCounts = [long]$delta
                    Turns = [int]$start.Turns
                    CountsPerRev = ([math]::Abs([double]$delta) / [double]$start.Turns)
                }
                $list.Add($trial)
                Write-Log ("标定完成：{0} Δ={1} / {2} 圈 = {3:N2} QEI counts/output rev" -f `
                    $start.Wheel, $delta, $start.Turns, $trial.CountsPerRev)
                $script:Calibration.Start = $null
            }
        }
    }

    $script:Calibration.SnapshotL = $null
    $script:Calibration.SnapshotR = $null
    Update-CalibrationUi
}

function Request-CalibrationSnapshot {
    param([ValidateSet("Start","End")][string]$Mode)

    if (-not $script:sp -or -not $script:sp.IsOpen) {
        Write-Log "标定失败：UART0 未连接"
        return
    }
    if (-not $script:FirmwareCheck -or -not $script:FirmwareCheck.Checked) {
        [System.Windows.Forms.MessageBox]::Show("请先在主窗口勾选【已确认板载固件 v1.2.1】。标定向导只针对该版 SR 输出格式。","固件版本未确认") | Out-Null
        return
    }
    if ($script:RcState -ne "off") {
        [System.Windows.Forms.MessageBox]::Show("必须先确认 RC=off，避免 ESP32 遥控接管。由于本向导要求物理隔离电机动力线，不以 motion ok / nFAULT 状态作为读取 QEI 的条件。","RC 状态未确认") | Out-Null
        return
    }
    if (-not $script:Calibration.Controls.Safety.Checked) {
        [System.Windows.Forms.MessageBox]::Show("请先确认 6V 电机驱动输出已物理隔离，且编码器仍保持供电。","尚未确认硬件隔离") | Out-Null
        return
    }
    if ($script:Calibration.Pending) { return }

    if ($Mode -eq "Start") {
        $wheel = Get-SelectedCalibrationWheel
        $turns = [int]$script:Calibration.Controls.Turns.Value
        $script:Calibration.CaptureContext = @{ Wheel=$wheel; Turns=$turns }
    }
    elseif ($null -eq $script:Calibration.Start) {
        [System.Windows.Forms.MessageBox]::Show("请先读取起点。","缺少起点") | Out-Null
        return
    }

    $script:Calibration.Pending = $true
    $script:Calibration.PendingMode = $Mode
    $script:Calibration.SnapshotStarted = $false
    $script:Calibration.SnapshotL = $null
    $script:Calibration.SnapshotR = $null
    $script:Calibration.PendingSince = Get-Date
    Update-CalibrationUi
    if (-not (Send-Cmd "S")) {
        $script:Calibration.Pending = $false
        $script:Calibration.PendingMode = ""
        Update-CalibrationUi
    }
}

function Import-EncoderCalibrationProfile {
    if ($script:Calibration.ProfileLoaded) { return }
    $script:Calibration.ProfileLoaded = $true
    $path = $script:Calibration.ProfilePath
    if (-not (Test-Path -LiteralPath $path)) { return }
    try {
        $doc = Get-Content -LiteralPath $path -Raw | ConvertFrom-Json
        foreach ($wheelId in @("L","R")) {
            $node = if ($wheelId -eq "L") { $doc.motors.left } else { $doc.motors.right }
            if ($null -eq $node -or $null -eq $node.trials) { continue }
            $script:Calibration.Results[$wheelId].Clear()
            foreach ($item in @($node.trials)) {
                if ([int]$item.turns -lt 1 -or [double]$item.countsPerRev -le 0) { continue }
                $script:Calibration.Results[$wheelId].Add([pscustomobject]@{
                    Index = [int]$item.index
                    Timestamp = [string]$item.timestamp
                    StartPosition = [long]$item.startPosition
                    EndPosition = [long]$item.endPosition
                    DeltaCounts = [long]$item.deltaCounts
                    Turns = [int]$item.turns
                    CountsPerRev = [double]$item.countsPerRev
                })
            }
        }
        Write-Log ("已载入本机标定档案：" + $path)
    }
    catch {
        Write-Log ("载入标定档案失败：" + $_.Exception.Message)
    }
}

function Save-EncoderCalibrationProfile {
    $left = Get-CalibrationSummary "L"
    $right = Get-CalibrationSummary "R"
    if (-not $left.Stable -or -not $right.Stable) {
        [System.Windows.Forms.MessageBox]::Show("左右两轮都需要至少 3 次、方向符号一致且离散度不超过 5% 的有效测量，才能保存为稳定标定档案。","标定尚未稳定") | Out-Null
        return
    }

    $profile = [ordered]@{
        schemaVersion = 1
        toolVersion = "R6 Encoder Calibration Bench v1.1.1"
        firmware = "R6_TM4C_Controller_CCS v1.2.1"
        method = "manual_output_shaft_revolutions"
        unit = "QEI quadrature counts per gearbox output-shaft revolution"
        generatedAt = (Get-Date).ToString("o")
        acceptance = "At least 3 trials per motor; consistent direction sign; max-min spread <= 5% of median."
        firmwareCompatibility = "v1.2.1 K <cpr> sets one shared CPR for both encoders; this profile stores independent L/R values and does not send K."
        motors = [ordered]@{
            left = [ordered]@{
                motorIndex = 0
                countsPerOutputRev = $left.Rounded
                medianCountsPerOutputRev = $left.Median
                meanCountsPerOutputRev = $left.Mean
                standardDeviation = $left.StdDev
                spreadPercent = $left.SpreadPercent
                invertForLogicalForward = $left.Invert
                sign = $left.Sign
                stable = $left.Stable
                trials = @($script:Calibration.Results.L | ForEach-Object {
                    [ordered]@{ index=$_.Index; timestamp=$_.Timestamp; startPosition=$_.StartPosition; endPosition=$_.EndPosition; deltaCounts=$_.DeltaCounts; turns=$_.Turns; countsPerRev=$_.CountsPerRev }
                })
            }
            right = [ordered]@{
                motorIndex = 1
                countsPerOutputRev = $right.Rounded
                medianCountsPerOutputRev = $right.Median
                meanCountsPerOutputRev = $right.Mean
                standardDeviation = $right.StdDev
                spreadPercent = $right.SpreadPercent
                invertForLogicalForward = $right.Invert
                sign = $right.Sign
                stable = $right.Stable
                trials = @($script:Calibration.Results.R | ForEach-Object {
                    [ordered]@{ index=$_.Index; timestamp=$_.Timestamp; startPosition=$_.StartPosition; endPosition=$_.EndPosition; deltaCounts=$_.DeltaCounts; turns=$_.Turns; countsPerRev=$_.CountsPerRev }
                })
            }
        }
    }

    try {
        $directory = Split-Path -Parent $script:Calibration.ProfilePath
        [void][System.IO.Directory]::CreateDirectory($directory)
        $json = $profile | ConvertTo-Json -Depth 10
        [System.IO.File]::WriteAllText($script:Calibration.ProfilePath, $json, [System.Text.UTF8Encoding]::new($false))
        Write-Log ("左右编码器标定档案已保存：" + $script:Calibration.ProfilePath)
        [System.Windows.Forms.MessageBox]::Show(
            ("标定档案已保存：`r`n{0}`r`n`r`n左轮：{1} counts/rev，invert={2}`r`n右轮：{3} counts/rev，invert={4}`r`n`r`n本工具没有向 TM4C 发送 K 命令。" -f `
             $script:Calibration.ProfilePath, $left.Rounded, $left.Invert, $right.Rounded, $right.Invert),
            "标定保存成功") | Out-Null
    }
    catch {
        [System.Windows.Forms.MessageBox]::Show(("保存失败：" + $_.Exception.Message),"保存标定档案失败") | Out-Null
    }
}

function Copy-EncoderCalibrationSummary {
    $left = Get-CalibrationSummary "L"
    $right = Get-CalibrationSummary "R"
    $text = @(
        "R6 encoder calibration — v1.1.0"
        ("Left M0: {0} counts/output-rev; trials={1}; spread={2:N2}%; invertForLogicalForward={3}; stable={4}" -f $left.Rounded,$left.Count,$left.SpreadPercent,$left.Invert,$left.Stable)
        ("Right M1: {0} counts/output-rev; trials={1}; spread={2:N2}%; invertForLogicalForward={3}; stable={4}" -f $right.Rounded,$right.Count,$right.SpreadPercent,$right.Invert,$right.Stable)
        "Firmware v1.2.1 K command is global/shared; no K command was sent."
    ) -join "`r`n"
    [Windows.Forms.Clipboard]::SetText($text)
    Write-Log "编码器标定摘要已复制到剪贴板"
}

function Show-EncoderCalibrationWindow {
    if (-not $script:sp -or -not $script:sp.IsOpen) {
        [System.Windows.Forms.MessageBox]::Show("请先连接 TM4C UART0。","尚未连接") | Out-Null
        return
    }
    if (-not $script:FirmwareCheck -or -not $script:FirmwareCheck.Checked) {
        [System.Windows.Forms.MessageBox]::Show("请先确认主窗口中的板载固件为 v1.2.1。","固件未确认") | Out-Null
        return
    }

    Import-EncoderCalibrationProfile

    $calForm = New-Object System.Windows.Forms.Form
    $script:Calibration.Window = $calForm
    $calForm.Text = "R6 Encoder Calibration — Phase 2"
    $calForm.ClientSize = [System.Drawing.Size]::new(980, 700)
    $calForm.MinimumSize = [System.Drawing.Size]::new(980, 700)
    $calForm.StartPosition = "CenterParent"
    $calForm.FormBorderStyle = [System.Windows.Forms.FormBorderStyle]::FixedDialog
    $calForm.MaximizeBox = $false
    $calForm.BackColor = $script:ColorBg
    $calForm.ForeColor = $script:ColorText
    $calForm.Font = $script:FontUi

    $safeGroup = New-Object System.Windows.Forms.GroupBox
    $safeGroup.Text = "开始前的硬件隔离确认（必须完成）"
    $safeGroup.Location = [System.Drawing.Point]::new(14, 12)
    $safeGroup.Size = [System.Drawing.Size]::new(952, 116)
    $safeGroup.ForeColor = $script:ColorText
    $safeGroup.BackColor = $script:ColorPanel
    $safeGroup.Font = $script:FontTitle
    [void]$calForm.Controls.Add($safeGroup)

    $safeText = Add-UiLabel $safeGroup `
        "关闭 6V 电机电源，并将左右电机的两根动力线从 DRV8874 OUT1/OUT2 物理隔离；只保留霍尔编码器 VCC、GND、A、B 供电/信号连接。TM4C 与编码器仍须供电、共地。不要只依赖软件停车。" `
        14 28 920 42 $script:FontUi $script:ColorText
    $safeText.AutoSize = $false
    $chkSafety = New-Object System.Windows.Forms.CheckBox
    $chkSafety.Text = "我已完成上述隔离；车轮已架空并做好转数标记；标定过程中不会给电机上电或发送运动命令。"
    $chkSafety.Location = [System.Drawing.Point]::new(14, 76)
    $chkSafety.Size = [System.Drawing.Size]::new(920, 28)
    $chkSafety.ForeColor = $script:ColorOrange
    $chkSafety.BackColor = $script:ColorPanel
    $chkSafety.Font = $script:FontBold
    [void]$safeGroup.Controls.Add($chkSafety)

    $measureGroup = New-Object System.Windows.Forms.GroupBox
    $measureGroup.Text = "单轮手动测量"
    $measureGroup.Location = [System.Drawing.Point]::new(14, 138)
    $measureGroup.Size = [System.Drawing.Size]::new(952, 142)
    $measureGroup.ForeColor = $script:ColorText
    $measureGroup.BackColor = $script:ColorPanel
    $measureGroup.Font = $script:FontTitle
    [void]$calForm.Controls.Add($measureGroup)

    [void](Add-UiLabel $measureGroup "选择电机" 16 31 80 24 $script:FontBold)
    $wheelCombo = New-Object System.Windows.Forms.ComboBox
    $wheelCombo.Location = [System.Drawing.Point]::new(98, 27)
    $wheelCombo.Size = [System.Drawing.Size]::new(140, 28)
    $wheelCombo.DropDownStyle = [System.Windows.Forms.ComboBoxStyle]::DropDownList
    [void]$wheelCombo.Items.Add("左轮 M0")
    [void]$wheelCombo.Items.Add("右轮 M1")
    $wheelCombo.SelectedIndex = 0
    $wheelCombo.BackColor = $script:ColorPanel2
    $wheelCombo.ForeColor = $script:ColorText
    [void]$measureGroup.Controls.Add($wheelCombo)
    [void](Add-UiLabel $measureGroup "完整输出轴圈数" 260 31 120 24 $script:FontBold)
    $turns = New-Object System.Windows.Forms.NumericUpDown
    $turns.Location = [System.Drawing.Point]::new(386, 27)
    $turns.Size = [System.Drawing.Size]::new(90, 28)
    $turns.Minimum = 1
    $turns.Maximum = 1000
    $turns.Increment = 1
    $turns.Value = 10
    $turns.BackColor = $script:ColorPanel2
    $turns.ForeColor = $script:ColorText
    [void]$measureGroup.Controls.Add($turns)
    [void](Add-UiLabel $measureGroup "建议每次 10 圈；以车轮/减速箱输出轴的标记为准，沿车辆前进滚动方向转动。" 492 31 440 25 $script:FontUi $script:ColorMuted)

    $btnStart = Add-UiButton $measureGroup "1. 读取起点 SR" 16 72 180 42 $script:ColorBlue
    $btnEnd = Add-UiButton $measureGroup "2. 读取终点 SR" 206 72 180 42 $script:ColorGreen
    $btnCancelTrial = Add-UiButton $measureGroup "取消本次测量" 396 72 150 42
    $lblCaptureState = Add-UiLabel $measureGroup "尚未开始本次测量。" 560 78 370 30 $script:FontUi $script:ColorOrange

    $summaryGroup = New-Object System.Windows.Forms.GroupBox
    $summaryGroup.Text = "独立标定结果（QEI counts / 输出轴 rev）"
    $summaryGroup.Location = [System.Drawing.Point]::new(14, 290)
    $summaryGroup.Size = [System.Drawing.Size]::new(952, 116)
    $summaryGroup.ForeColor = $script:ColorText
    $summaryGroup.BackColor = $script:ColorPanel
    $summaryGroup.Font = $script:FontTitle
    [void]$calForm.Controls.Add($summaryGroup)
    $summaryL = Add-UiLabel $summaryGroup "左轮 M0：尚无测量" 14 30 920 28 $script:FontBold $script:ColorMuted
    $summaryR = Add-UiLabel $summaryGroup "右轮 M1：尚无测量" 14 65 920 28 $script:FontBold $script:ColorMuted

    $trialsGroup = New-Object System.Windows.Forms.GroupBox
    $trialsGroup.Text = "测量记录（至少每侧 3 次；建议重复 10 圈）"
    $trialsGroup.Location = [System.Drawing.Point]::new(14, 416)
    $trialsGroup.Size = [System.Drawing.Size]::new(952, 190)
    $trialsGroup.ForeColor = $script:ColorText
    $trialsGroup.BackColor = $script:ColorPanel
    $trialsGroup.Font = $script:FontTitle
    [void]$calForm.Controls.Add($trialsGroup)
    $trialList = New-Object System.Windows.Forms.ListBox
    $trialList.Location = [System.Drawing.Point]::new(12, 28)
    $trialList.Size = [System.Drawing.Size]::new(925, 150)
    $trialList.BackColor = $script:ColorPanel2
    $trialList.ForeColor = $script:ColorText
    $trialList.Font = $script:FontMono
    [void]$trialsGroup.Controls.Add($trialList)

    $btnClear = Add-UiButton $calForm "清除所选电机记录" 14 620 180 38
    $btnCopy = Add-UiButton $calForm "复制标定摘要" 204 620 160 38
    $btnSave = Add-UiButton $calForm "保存稳定标定档案" 374 620 190 38 $script:ColorGreen
    $btnClose = Add-UiButton $calForm "关闭" 796 620 170 38

    $lblState = Add-UiLabel $calForm "等待状态检查..." 14 666 950 24 $script:FontMono $script:ColorMuted

    $script:Calibration.Controls = @{
        Safety=$chkSafety; Wheel=$wheelCombo; Turns=$turns
        CaptureStart=$btnStart; CaptureEnd=$btnEnd; CancelTrial=$btnCancelTrial
        CaptureState=$lblCaptureState; SummaryL=$summaryL; SummaryR=$summaryR
        Trials=$trialList; ClearButton=$btnClear; CopyButton=$btnCopy; SaveButton=$btnSave
        State=$lblState
    }

    $chkSafety.Add_CheckedChanged({ Update-CalibrationUi })
    $wheelCombo.Add_SelectedIndexChanged({ Update-CalibrationUi })
    $btnStart.Add_Click({ Request-CalibrationSnapshot "Start" })
    $btnEnd.Add_Click({ Request-CalibrationSnapshot "End" })
    $btnCancelTrial.Add_Click({ Reset-CalibrationCapture "用户取消" })
    $btnClear.Add_Click({
        $wheelId = Get-SelectedCalibrationWheel
        if ([System.Windows.Forms.MessageBox]::Show(
            ("确定清除{0}的全部测量记录？" -f $(if($wheelId -eq "L"){"左轮 M0"}else{"右轮 M1"})),
            "确认清除", [System.Windows.Forms.MessageBoxButtons]::YesNo,
            [System.Windows.Forms.MessageBoxIcon]::Warning) -eq [System.Windows.Forms.DialogResult]::Yes) {
            $script:Calibration.Results[$wheelId].Clear()
            Update-CalibrationUi
        }
    })
    $btnCopy.Add_Click({ Copy-EncoderCalibrationSummary })
    $btnSave.Add_Click({ Save-EncoderCalibrationProfile })
    $btnClose.Tag = $calForm
    $btnClose.Add_Click({ param($sender, $eventArgs); $sender.Tag.Close() })
    $calForm.Add_FormClosing({
        if ($script:Calibration.Pending) {
            $script:Calibration.Pending = $false
            $script:Calibration.PendingMode = ""
            $script:Calibration.SnapshotStarted = $false
        }
        $script:Calibration.Start = $null
        $script:Calibration.Window = $null
        $script:Calibration.Controls = @{}
    })

    Update-CalibrationUi
    [void]$calForm.ShowDialog($script:form)
    $calForm.Dispose()
}

function Parse-TelemetryLine {
    param([string]$Line)

    if ($Line -match '^T=(\d+)\s+VS=(\w+)\s+CS=(\w+)\s+L=(-?\d+)/(\d+)\s+R=(-?\d+)/(\d+)\s+C=(\d+)\s+F=([0-9A-Fa-f]+)') {
        $script:MotorState["L"].Rpm = [int]$Matches[4]
        $script:MotorState["L"].DutyActual = [int]$Matches[5]
        $script:MotorState["R"].Rpm = [int]$Matches[6]
        $script:MotorState["R"].DutyActual = [int]$Matches[7]
        $script:Faults = $Matches[9]
        $script:LastHeartbeat = $Line
        $script:statusLabels["Heartbeat"].Text = $Line
        $script:statusLabels["Fault"].Text = ("FAULT 0x" + $script:Faults)
        Update-MotorPanels
        return $true
    }

    if ($Line -match 'build\s+.*\bv(\d+\.\d+\.\d+)\b') {
        $script:FirmwareVersion = $Matches[1]
        $script:statusLabels["Firmware"].Text = ("固件版本：" + $script:FirmwareVersion)
        if ($script:FirmwareCheck) {
            $script:FirmwareCheck.Checked = ($script:FirmwareVersion -eq "1.2.1")
        }
    }
    if ($script:Calibration.Pending -and $Line -match '^uptime\s*:') {
        # A fresh detailed S response begins with uptime. Ignore any older
        # telemetry lines already buffered before this request.
        $script:Calibration.SnapshotStarted = $true
        $script:Calibration.SnapshotL = $null
        $script:Calibration.SnapshotR = $null
    }

    if ($Line -match '^motion ok\s*:\s*(yes|no)') {
        $script:MotionOk = ($Matches[1] -eq "yes")
        $script:statusLabels["Motion"].Text = ("驱动许可：" + $Matches[1])
    }
    if ($Line -match '^encoder cpr\s*:\s*(\d+)') {
        $script:EncoderCpr = [int]$Matches[1]
        $cprText = if ($script:EncoderCpr -gt 0) { "CPR $($script:EncoderCpr)" } else { "CPR 未标定" }
        $script:statusLabels["Cpr"].Text = $cprText
        Update-MotorPanels
    }
    if ($Line -match '^motor\s+0\s*:.*rpm\s+(-?\d+)\s+duty\s+(\d+).*PH\s+([HL]).*awake\s+([yn]).*drive\s+(\w+)') {
        $s = $script:MotorState["L"]
        $s.Rpm = [int]$Matches[1]; $s.DutyActual = [int]$Matches[2]
        $s.PH = $Matches[3]; $s.Awake = $Matches[4]; $s.Drive = $Matches[5]
        Update-OneMotorPanel "L"
    }
    if ($Line -match '^motor\s+1\s*:.*rpm\s+(-?\d+)\s+duty\s+(\d+).*PH\s+([HL]).*awake\s+([yn]).*drive\s+(\w+)') {
        $s = $script:MotorState["R"]
        $s.Rpm = [int]$Matches[1]; $s.DutyActual = [int]$Matches[2]
        $s.PH = $Matches[3]; $s.Awake = $Matches[4]; $s.Drive = $Matches[5]
        Update-OneMotorPanel "R"
    }
    if ($Line -match '^\s*encoder\s+0\s*:\s*pos\s+(-?\d+)\s+delta\s+(-?\d+)\s+counts/s\s+(-?\d+)') {
        $encPosition = [long]$Matches[1]
        $s = $script:MotorState["L"]
        $s.Pos = [int]$Matches[1]; $s.Delta = [int]$Matches[2]; $s.CountsPerSec = [int]$Matches[3]
        if ($script:Calibration.Pending -and $script:Calibration.SnapshotStarted) {
            $script:Calibration.SnapshotL = $encPosition
            Complete-CalibrationSnapshot
        }
        Update-OneMotorPanel "L"
    }
    if ($Line -match '^\s*encoder\s+1\s*:\s*pos\s+(-?\d+)\s+delta\s+(-?\d+)\s+counts/s\s+(-?\d+)') {
        $encPosition = [long]$Matches[1]
        $s = $script:MotorState["R"]
        $s.Pos = [int]$Matches[1]; $s.Delta = [int]$Matches[2]; $s.CountsPerSec = [int]$Matches[3]
        if ($script:Calibration.Pending -and $script:Calibration.SnapshotStarted) {
            $script:Calibration.SnapshotR = $encPosition
            Complete-CalibrationSnapshot
        }
        Update-OneMotorPanel "R"
    }
    if ($Line -match '^rc\s*:\s*(ARMED|off)(?:\s+(live))?') {
        $script:RcState = $Matches[1]
        if ($Matches[2]) { $script:RcState += " live" }
        $script:statusLabels["Rc"].Text = ("ESP32 遥控：" + $script:RcState)
    }
    if ($Line -match '^camera\s+1\s*:\s*(online|OFFLINE|DISABLED)') {
        $script:statusLabels["Camera"].Text = ("Camera 1：" + $Matches[1])
    }
    if ($Line -match '^faults\s*:\s*0x([0-9A-Fa-f]+)') {
        $script:Faults = $Matches[1]
        $script:statusLabels["Fault"].Text = ("FAULT 0x" + $script:Faults)
    }

    if ($script:Calibration.Window) { Update-CalibrationUi }
    return $false
}

function Read-SerialLines {
    if (-not $script:sp) { return }
    if (-not $script:sp.IsOpen) {
        Write-Log "串口已经关闭，已撤销本次连接状态"
        Close-BenchConnection
        return
    }
    try {
        # Explicit getter invocation lets PowerShell catch driver errors;
        # direct property access can silently yield null on getter failure.
        if ($script:sp.get_BytesToRead() -gt 0) {
            $script:rxBuffer += $script:sp.ReadExisting()
        }
        while ($script:rxBuffer.Contains("`n")) {
            $index = $script:rxBuffer.IndexOf("`n")
            $line = $script:rxBuffer.Substring(0, $index).TrimEnd([char]13)
            $script:rxBuffer = $script:rxBuffer.Substring($index + 1)
            if ([string]::IsNullOrWhiteSpace($line)) { continue }
            if (-not $script:HasResponse) {
                $script:HasResponse = $true
                $script:lblConnection.Text = ("{0}：串口已打开，已收到数据；运动仍受固件/RC/故障联锁限制" -f $script:sp.PortName)
                Write-Log "已收到串口数据"
            }
            $isHeartbeat = Parse-TelemetryLine $line
            if (-not $isHeartbeat) { Write-Log ("RX  " + $line) }
        }
        if ($script:rxBuffer.Length -gt 65536) {
            $script:rxBuffer = ""
            Write-Log "丢弃超过 64 KiB 且无换行的输入，请核对端口和 115200 波特率"
        }
        if ($script:Calibration.Pending -and
            ((Get-Date) - $script:Calibration.PendingSince).TotalSeconds -ge 4) {
            $failedMode = $script:Calibration.PendingMode
            $script:Calibration.Pending = $false
            $script:Calibration.PendingMode = ""
            $script:Calibration.SnapshotStarted = $false
            Write-Log ("编码器标定状态查询超时：{0}；未取得完整 encoder 0/1 快照，请重新查询 SR。" -f $failedMode)
            Update-CalibrationUi
        }

        if (-not $script:HasResponse -and -not $script:ResponseWarningShown -and
            ((Get-Date) - $script:ConnectedAt).TotalSeconds -ge 3) {
            $script:ResponseWarningShown = $true
            $script:lblConnection.Text = "串口已打开，但 S 查询尚无完整行响应；请核对端口及板载程序是否运行"
            Write-Log "串口打开成功；3 秒未收到完整行响应。这与端口无法打开是两类问题。"
        }
    }
    catch {
        Write-Log ("串口读取错误：" + $_.Exception.Message)
        Close-BenchConnection
    }
}

# ---- Main window -----------------------------------------------------------
$form = New-Object System.Windows.Forms.Form
$script:form = $form
$form.Text = "R6 Encoder Calibration Bench v1.1.1  |  TM4C v1.2.1"
if ($ReadOnly) { $form.Text += "  |  只读连接诊断" }
$form.ClientSize = [System.Drawing.Size]::new(1120, 790)
$form.MinimumSize = [System.Drawing.Size]::new(1120, 790)
$form.StartPosition = "CenterScreen"
$form.BackColor = $script:ColorBg
$form.ForeColor = $script:ColorText
$form.Font = $script:FontUi
$form.AutoScaleMode = [System.Windows.Forms.AutoScaleMode]::Font

# Connection bar
[void](Add-UiLabel $form "UART0 COM" 18 18 90 28 $script:FontBold)
$comboPort = New-Object System.Windows.Forms.ComboBox
$comboPort.Location = [System.Drawing.Point]::new(110, 15)
$comboPort.Size = [System.Drawing.Size]::new(120, 28)
$comboPort.DropDownStyle = [System.Windows.Forms.ComboBoxStyle]::DropDown
$comboPort.BackColor = $script:ColorPanel2
$comboPort.ForeColor = $script:ColorText
$comboPort.Font = $script:FontUi
[void]$form.Controls.Add($comboPort)
Refresh-ComPorts $comboPort

$btnRefresh = Add-UiButton $form "刷新端口" 240 13 90 32
$btnConnect = Add-UiButton $form "连接" 338 13 90 32 $script:ColorBlue
$btnStatus = Add-UiButton $form "状态 S" 438 13 82 32
$btnHelp = Add-UiButton $form "帮助 ?" 528 13 82 32

$lblFirmware = Add-UiLabel $form ("固件版本：" + $script:FirmwareVersion) 630 17 300 24 $script:FontBold $script:ColorMuted
$script:statusLabels["Firmware"] = $lblFirmware

$btnRefresh.Add_Click({
    Refresh-ComPorts $comboPort
    Write-Log "已刷新 COM 端口列表"
})

$btnConnect.Add_Click({
    if ($script:sp -and $script:sp.IsOpen) {
        Close-BenchConnection -SendStop
        Write-Log "串口已断开"
        return
    }

    $portName = $comboPort.Text.Trim().ToUpperInvariant()
    if ($portName -notmatch '^COM[1-9]\d*$') {
        [System.Windows.Forms.MessageBox]::Show(
            "请选择或输入 TM4C 对应的端口号，例如 COM11。",
            "缺少串口",
            [System.Windows.Forms.MessageBoxButtons]::OK,
            [System.Windows.Forms.MessageBoxIcon]::Warning) | Out-Null
        return
    }
    Close-BenchConnection
    try {
        # Assign ownership BEFORE Open so every failure is cleaned up.
        $script:sp = New-BenchSerialPort $portName
        $script:sp.Open()
        $script:ConnectedAt = Get-Date
        Update-ConnectionUi
        $script:lblConnection.Text = ("{0}：串口已打开，等待 S 查询响应" -f $portName)
        Write-Log ("串口打开成功：{0} {1} @ {2}, 8N1, handshake=None, DTR/RTS=False" -f $portName, $script:PortDescriptions[$portName], $Baud)
        [void](Send-Cmd "S")
    }
    catch {
        $rootError = $_.Exception.GetBaseException()
        Write-Log ("打开失败：{0}；{1}；{2}" -f $portName, $rootError.GetType().FullName, $rootError.Message)
        Close-BenchConnection
        $script:lblConnection.Text = ("{0} 打开失败：{1}" -f $portName, $rootError.Message)
    }
})

$btnStatus.Add_Click({ [void](Send-Cmd "S") })
$btnHelp.Add_Click({ [void](Send-Cmd "?") })

# Phase banner
$phasePanel = New-Object System.Windows.Forms.Panel
$phasePanel.Location = [System.Drawing.Point]::new(18, 55)
$phasePanel.Size = [System.Drawing.Size]::new(1084, 42)
$phasePanel.BackColor = $script:ColorPanel
[void]$form.Controls.Add($phasePanel)
[void](Add-UiLabel $phasePanel "阶段 1 / 3：开环 PWM 调速" 12 8 260 26 $script:FontBold $script:ColorGreen)
[void](Add-UiLabel $phasePanel "范围 -1000～+1000‰  |  正值=车辆前进逻辑  |  右轮 PH 镜像由固件处理" 285 9 510 24 $script:FontUi $script:ColorText)
$script:FirmwareCheck = New-Object System.Windows.Forms.CheckBox
$script:FirmwareCheck.Text = "已确认板载固件 v1.2.1"
$script:FirmwareCheck.Location = [System.Drawing.Point]::new(815, 8)
$script:FirmwareCheck.Size = [System.Drawing.Size]::new(250, 26)
$script:FirmwareCheck.ForeColor = $script:ColorOrange
$script:FirmwareCheck.BackColor = $script:ColorPanel
$script:FirmwareCheck.Font = $script:FontBold
[void]$phasePanel.Controls.Add($script:FirmwareCheck)

# Motor panels
function Add-MotorPanel {
    param([string]$MotorId, [string]$Title, [int]$X)
    $group = New-Object System.Windows.Forms.GroupBox
    $group.Text = $Title
    $group.Location = [System.Drawing.Point]::new($X, 110)
    $group.Size = [System.Drawing.Size]::new(530, 275)
    $group.ForeColor = $script:ColorText
    $group.BackColor = $script:ColorPanel
    $group.Font = $script:FontTitle
    [void]$form.Controls.Add($group)

    [void](Add-UiLabel $group "PWM 占空比（千分比）" 18 30 230 24 $script:FontBold)
    $numeric = New-Object System.Windows.Forms.NumericUpDown
    $numeric.Location = [System.Drawing.Point]::new(390, 27)
    $numeric.Size = [System.Drawing.Size]::new(105, 28)
    $numeric.Minimum = 0
    $numeric.Maximum = 1000
    $numeric.Increment = 10
    $numeric.Value = 800
    $numeric.BackColor = $script:ColorPanel2
    $numeric.ForeColor = $script:ColorText
    $numeric.Font = $script:FontBold
    [void]$group.Controls.Add($numeric)

    $track = New-Object System.Windows.Forms.TrackBar
    $track.Location = [System.Drawing.Point]::new(14, 58)
    $track.Size = [System.Drawing.Size]::new(500, 48)
    $track.Minimum = 0
    $track.Maximum = 1000
    $track.Value = 800
    $track.TickFrequency = 100
    $track.SmallChange = 10
    $track.LargeChange = 50
    $track.BackColor = $script:ColorPanel
    [void]$group.Controls.Add($track)

    $target = Add-UiLabel $group "指令：停止  |  设定 PWM：800‰ (80%)" 18 110 490 25 $script:FontBold $script:ColorBlue
    $actual = Add-UiLabel $group "实际：RPM N/A（CPR 未标定）  |  PWM 0‰  |  nSLEEP n  |  PH ?" 18 140 490 24 $script:FontUi
    $encoder = Add-UiLabel $group "QEI pos 0   delta 0   counts/s 0" 18 166 490 24 $script:FontMono $script:ColorMuted

    $btnForward = Add-UiButton $group "逻辑前进" 18 205 145 42 $script:ColorGreen
    $btnReverse = Add-UiButton $group "逻辑后退" 174 205 145 42 $script:ColorBlue
    $btnStop = Add-UiButton $group "停止本轮" 330 205 165 42 $script:ColorRed

    $script:MotorUi[$MotorId] = [pscustomobject]@{
        Group = $group; Track = $track; Numeric = $numeric
        Target = $target; Actual = $actual; Encoder = $encoder
    }
    foreach ($control in @($track, $numeric, $btnForward, $btnReverse, $btnStop)) {
        $control.Tag = $MotorId
        [void]$script:MotionControls.Add($control)
    }

    $trackHandler = {
        param($sender, $eventArgs)
        $MotorId = [string]$sender.Tag
        $track = $sender
        $numeric = $script:MotorUi[$MotorId].Numeric
        $value = [int]$track.Value
        $script:MotorState[$MotorId].Duty = $value
        if ($numeric.Value -ne [decimal]$value) { $numeric.Value = [decimal]$value }
        if ($value -eq 0) { $script:MotorState[$MotorId].Direction = 0 }

        if (-not $script:syncingSliders -and $script:syncCheck -and $script:syncCheck.Checked) {
            $otherId = if ($MotorId -eq "L") { "R" } else { "L" }
            $otherUi = $script:MotorUi[$otherId]
            if ($otherUi.Track.Value -ne $value) {
                $script:syncingSliders = $true
                $otherUi.Track.Value = $value
                $otherUi.Numeric.Value = [decimal]$value
                $script:MotorState[$otherId].Duty = $value
                if ($value -eq 0) { $script:MotorState[$otherId].Direction = 0 }
                $script:syncingSliders = $false
            }
        }
        Update-MotorPanels
        Schedule-DriveSend
    }
    $track.Add_ValueChanged($trackHandler)

    $numericHandler = {
        param($sender, $eventArgs)
        $MotorId = [string]$sender.Tag
        $numeric = $sender
        $track = $script:MotorUi[$MotorId].Track
        $value = [int]$numeric.Value
        if ($track.Value -ne $value) { $track.Value = $value }
        else {
            $script:MotorState[$MotorId].Duty = $value
            if ($value -eq 0) { $script:MotorState[$MotorId].Direction = 0 }
            Update-MotorPanels
            Schedule-DriveSend
        }
    }
    $numeric.Add_ValueChanged($numericHandler)

    $forwardHandler = {
        param($sender, $eventArgs)
        Set-MotorDirection ([string]$sender.Tag) 1
    }
    $reverseHandler = {
        param($sender, $eventArgs)
        Set-MotorDirection ([string]$sender.Tag) -1
    }
    $stopHandler = {
        param($sender, $eventArgs)
        Set-MotorStop ([string]$sender.Tag)
    }
    $btnForward.Add_Click($forwardHandler)
    $btnReverse.Add_Click($reverseHandler)
    $btnStop.Add_Click($stopHandler)
}

Add-MotorPanel "L" "左轮 M0" 18
Add-MotorPanel "R" "右轮 M1" 572

# Synchronised speed and vehicle commands
$script:syncCheck = New-Object System.Windows.Forms.CheckBox
$script:syncCheck.Text = "同步左右 PWM 滑块"
$script:syncCheck.Location = [System.Drawing.Point]::new(28, 395)
$script:syncCheck.Size = [System.Drawing.Size]::new(210, 26)
$script:syncCheck.ForeColor = $script:ColorText
$script:syncCheck.BackColor = $script:ColorBg
$script:syncCheck.Font = $script:FontBold
[void]$form.Controls.Add($script:syncCheck)

$btnBothForward = Add-UiButton $form "双轮逻辑前进" 255 391 155 38 $script:ColorGreen
$btnBothReverse = Add-UiButton $form "双轮逻辑后退" 420 391 155 38 $script:ColorBlue
$btnBothStop = Add-UiButton $form "双轮正常停止 B" 585 391 165 38 $script:ColorRed
$btnEStop = Add-UiButton $form "紧急停止 X" 760 391 135 38 ([System.Drawing.Color]::FromArgb(150, 35, 35))
$btnClear = Add-UiButton $form "清除故障 F" 905 391 150 38

$btnBothForward.Add_Click({
    $script:MotorState["L"].Direction = 1
    $script:MotorState["R"].Direction = 1
    Update-MotorPanels
    Send-Drive
})
$btnBothReverse.Add_Click({
    $script:MotorState["L"].Direction = -1
    $script:MotorState["R"].Direction = -1
    Update-MotorPanels
    Send-Drive
})
$btnBothStop.Add_Click({
    Set-AllStopped
    [void](Send-Cmd "B")
    $script:LastCommandedLeft = 0
    $script:LastCommandedRight = 0
})
$btnEStop.Add_Click({
    $answer = [System.Windows.Forms.MessageBox]::Show(
        "这会触发锁存式紧急停车，之后需要按 F 清除故障。确定继续？",
        "确认紧急停止", [System.Windows.Forms.MessageBoxButtons]::YesNo,
        [System.Windows.Forms.MessageBoxIcon]::Warning)
    if ($answer -eq [System.Windows.Forms.DialogResult]::Yes) {
        Set-AllStopped
        $script:MotionOk = $false
        $script:Faults = "ESTOP"
        $script:statusLabels["Motion"].Text = "驱动许可：no"
        $script:statusLabels["Fault"].Text = "FAULT：ESTOP"
        [void](Send-Cmd "X")
        $script:LastCommandedLeft = 0
        $script:LastCommandedRight = 0
    }
})
$btnClear.Add_Click({
    Set-AllStopped
    [void](Send-Cmd "F")
    Start-Sleep -Milliseconds 80
    [void](Send-Cmd "S")
    Write-Log "已请求清除故障并查询状态；清除成功不代表自动恢复运动，需重新按方向按钮"
})

# Status and log panels
$statusGroup = New-Object System.Windows.Forms.GroupBox
$statusGroup.Text = "实时状态 / QEI 反馈"
$statusGroup.Location = [System.Drawing.Point]::new(18, 445)
$statusGroup.Size = [System.Drawing.Size]::new(530, 265)
$statusGroup.ForeColor = $script:ColorText
$statusGroup.BackColor = $script:ColorPanel
$statusGroup.Font = $script:FontTitle
[void]$form.Controls.Add($statusGroup)

$script:statusLabels["Heartbeat"] = Add-UiLabel $statusGroup "等待 T=... 遥测" 14 30 500 24 $script:FontMono $script:ColorGreen
$script:statusLabels["Cpr"] = Add-UiLabel $statusGroup "CPR 未标定" 14 60 230 24 $script:FontBold $script:ColorOrange
$script:statusLabels["Rc"] = Add-UiLabel $statusGroup "ESP32 遥控：unknown" 250 60 250 24 $script:FontUi
$script:statusLabels["Camera"] = Add-UiLabel $statusGroup "Camera 1：unknown" 14 91 230 24 $script:FontUi
$script:statusLabels["Fault"] = Add-UiLabel $statusGroup "FAULT 0x----" 250 91 250 24 $script:FontBold $script:ColorOrange
$script:statusLabels["Motion"] = Add-UiLabel $statusGroup "驱动许可：unknown" 14 122 230 24 $script:FontUi
[void](Add-UiLabel $statusGroup "QEI 原始计数、delta、counts/s 显示在左右电机面板。" 14 153 500 24 $script:FontUi $script:ColorMuted)
[void](Add-UiLabel $statusGroup "RPM 在 CPR 标定前显示 N/A；本版本不发送 K、M、T 等闭环命令。" 14 181 500 40 $script:FontUi $script:ColorMuted)
[void](Add-UiLabel $statusGroup "PC 台架控制前请确认 rc: off；不要同时用手机摇杆控制。" 14 224 500 28 $script:FontBold $script:ColorOrange)

$logGroup = New-Object System.Windows.Forms.GroupBox
$logGroup.Text = "UART0 串口日志"
$logGroup.Location = [System.Drawing.Point]::new(572, 445)
$logGroup.Size = [System.Drawing.Size]::new(530, 265)
$logGroup.ForeColor = $script:ColorText
$logGroup.BackColor = $script:ColorPanel
$logGroup.Font = $script:FontTitle
[void]$form.Controls.Add($logGroup)

$script:txtLog = New-Object System.Windows.Forms.TextBox
$script:txtLog.Location = [System.Drawing.Point]::new(12, 27)
$script:txtLog.Size = [System.Drawing.Size]::new(505, 225)
$script:txtLog.Multiline = $true
$script:txtLog.ReadOnly = $true
$script:txtLog.ScrollBars = [System.Windows.Forms.ScrollBars]::Vertical
$script:txtLog.BackColor = $script:ColorPanel2
$script:txtLog.ForeColor = [System.Drawing.Color]::FromArgb(150, 225, 165)
$script:txtLog.Font = $script:FontMono
[void]$logGroup.Controls.Add($script:txtLog)
$script:txtLog.Add_DoubleClick({
    if ($script:txtLog.TextLength -gt 0) {
        [System.Windows.Forms.Clipboard]::SetText($script:txtLog.Text)
        Write-Log "日志已复制到剪贴板"
    }
})

# Explicitly separate PC bench control from ESP32 RC control.
$btnRcOff = Add-UiButton $form "关闭 ESP32 遥控 Y 0" 18 720 220 36
$btnRcOff.Add_Click({
    $script:RcState = "checking"
    $script:statusLabels["Rc"].Text = "ESP32 遥控：正在确认关闭状态"
    [void](Send-Cmd "Y 0")
    Start-Sleep -Milliseconds 80
    [void](Send-Cmd "S")
    Write-Log "已请求 Y 0，并查询 SR/S 状态；收到 rc: off 后才能发出非零 PC 命令"
})
[void](Add-UiLabel $form "阶段 2：独立测量左右 QEI counts/output-rev；阶段 3：PI 闭环恒 RPM" 260 724 640 28 $script:FontBold $script:ColorMuted)
$script:btnCalibration = Add-UiButton $form "阶段 2：编码器标定" 910 720 192 36 $script:ColorGreen
$script:btnCalibration.Add_Click({ Show-EncoderCalibrationWindow })

# Timers
$script:sendTimer = New-Object System.Windows.Forms.Timer
$script:sendTimer.Interval = 100
$script:sendTimer.Add_Tick({
    $script:sendTimer.Stop()
    if ($script:pendingDrive) {
        $script:pendingDrive = $false
        Send-Drive
    }
})

$script:readTimer = New-Object System.Windows.Forms.Timer
$script:readTimer.Interval = 40
$script:readTimer.Add_Tick({ Read-SerialLines })
$script:readTimer.Start()

$form.Add_FormClosing({
    Close-BenchConnection -SendStop
    if ($script:sendTimer) { $script:sendTimer.Stop(); $script:sendTimer.Dispose() }
    if ($script:readTimer) { $script:readTimer.Stop(); $script:readTimer.Dispose() }
})

$script:lblConnection = Add-UiLabel $form "未连接" 18 760 1084 24 $script:FontUi $script:ColorOrange
foreach ($control in @($btnBothForward, $btnBothReverse, $btnBothStop, $btnEStop, $btnClear, $btnRcOff, $script:syncCheck, $script:FirmwareCheck)) {
    [void]$script:MotionControls.Add($control)
}
Update-ConnectionUi
Write-Log "R6 Encoder Calibration Bench v1.1.1 已启动"
if ($ReadOnly) { Write-Log "只读诊断：只允许 S / ?；运动、停止、急停、清故障及 Y 0 均被禁用；断开不发送 B。" }
Write-Log "目标固件：CCS v1.2.1；UART0 115200 8N1"
Write-Log "先连接 COM，再确认 rc: off；默认 PWM 800‰（已验证基准），方向按钮启动"
Write-Log "开环命令格式：D <左轮 -1000..1000> <右轮 -1000..1000>"
Write-Log "双轮正常停止 B；紧急停止 X（锁存）；清故障 F"
Write-Log "阶段 2：点击【编码器标定】，以 S 状态快照手动测量左右输出轴 counts/rev；不发送 K/E"

[void]$form.ShowDialog()
