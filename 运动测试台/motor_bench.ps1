[CmdletBinding()]
param([switch]$SelfTest,[switch]$SmokeTest)
$ErrorActionPreference='Stop'
Add-Type -AssemblyName System.Windows.Forms,System.Drawing
[Windows.Forms.Application]::EnableVisualStyles()
$script:serial=$null
$script:buffer=''
$script:last=$null
$script:lastAt=[datetime]::MinValue
$script:verified=$false
$script:history=New-Object 'Collections.Generic.List[object]'
$script:writer=$null
$script:csv=$null
$script:tickBusy=$false
$script:missed=0

function Parse-Q3([string]$line) {
    if(!$line.StartsWith('Q3 ')) { return $null }
    $map=@{}
    foreach($pair in $line.Substring(3).Split(' ')) {
        if($pair -notmatch '^([A-Za-z][A-Za-z0-9]*)=(-?\d+)$') { return $null }
        [long]$n=0
        if(![long]::TryParse($Matches[2],[ref]$n)) { return $null }
        if($map.ContainsKey($Matches[1])) { return $null }
        $map[$Matches[1]]=$n
    }
    $keys='v ms f ok rc cl lease dt cpL cpR sgL sgR pL pR dL dR rL rR uL uR tL tR oL oR aL aR phL phR runL runR kpL kiL kpR kiR drop'.Split(' ')
    foreach($key in $keys) { if(!$map.ContainsKey($key)) { return $null } }
    if($map.v -ne 132 -or $map.cpL -ne 43423 -or $map.cpR -ne 43501 -or $map.sgL -ne 1 -or $map.sgR -ne -1) { return $null }
    foreach($key in 'ok rc cl lease phL phR runL runR'.Split(' ')) { if($map[$key] -notin 0,1) { return $null } }
    foreach($key in 'oL oR aL aR'.Split(' ')) { if($map[$key] -lt 0 -or $map[$key] -gt 1000) { return $null } }
    if($map.ms -lt 0 -or $map.ms -gt [uint32]::MaxValue -or $map.f -lt 0 -or $map.dt -lt 1) { return $null }
    return ([pscustomobject]$map)
}
function Can-Drive {
    return ($script:serial -and $script:serial.IsOpen -and $script:verified -and $script:last -and
        (([datetime]::UtcNow-$script:lastAt).TotalMilliseconds -lt 500) -and
        $script:last.ok -eq 1 -and $script:last.f -eq 0 -and $script:last.rc -eq 0)
}
function Log([string]$message) {
    if($script:logBox) {
        if($script:logBox.TextLength -gt 50000) { $script:logBox.Clear() }
        $script:logBox.AppendText($message+"`r`n")
    }
    if($script:writer) { $script:writer.WriteLine(('{0:o} {1}' -f [datetime]::Now,$message)); $script:writer.Flush() }
}
function Send([string]$command) {
    if(!$script:serial -or !$script:serial.IsOpen) { throw '串口未连接。' }
    $script:serial.Write($command+"`r`n")
    if($command -notin 'H','Q') { Log ('> '+$command) }
}
function Stop-All { if($script:serial -and $script:serial.IsOpen) { Send 'B' } }
function Disconnect {
    try { Stop-All } catch { Log $_.Exception.Message }
    if($script:serial) { $script:serial.Dispose(); $script:serial=$null }
    $script:verified=$false; $script:last=$null; $script:buffer=''
    if($script:writer) { $script:writer.Dispose(); $script:writer=$null }
    if($script:csv) { $script:csv.Dispose(); $script:csv=$null }
    if($script:connectButton) { $script:connectButton.Text='连接' }
}
function Drive([string]$command) {
    if(!(Can-Drive)) { throw '禁止运行：需要第三阶段固件、500ms 内的新状态、RC 关闭且无故障。' }
    Send $command
    if($command.StartsWith('D ')) { Send 'J' } # opt-in PC timeout for open loop
}
function Guard([scriptblock]$action) {
    try { & $action } catch { Log ('错误：'+$_.Exception.Message) }
}
function New-Label($parent,[string]$text,$x,$y,$w=200,$h=25) {
    $c=New-Object Windows.Forms.Label; $c.Text=$text; $c.SetBounds($x,$y,$w,$h); $parent.Controls.Add($c); return $c
}
function New-Button($parent,[string]$text,$x,$y,$w,[scriptblock]$action) {
    $c=New-Object Windows.Forms.Button; $c.Text=$text; $c.SetBounds($x,$y,$w,32)
    $c.Add_Click($action); $parent.Controls.Add($c); return $c
}
function New-Number($parent,$x,$y,$minimum,$maximum,$value,$decimals=0) {
    $c=New-Object Windows.Forms.NumericUpDown; $c.SetBounds($x,$y,100,28)
    $c.Minimum=$minimum; $c.Maximum=$maximum; $c.DecimalPlaces=$decimals; $c.Value=$value
    $parent.Controls.Add($c); return $c
}

if($SelfTest) {
    $fixture='Q3 v=132 ms=1000 f=0 ok=1 rc=0 cl=1 lease=1 dt=10 cpL=43423 cpR=43501 sgL=1 sgR=-1 pL=123 pR=-123 dL=20 dR=-20 rL=3000 rR=3000 uL=3010 uR=3010 tL=3000 tR=3000 oL=500 oR=510 aL=500 aR=510 phL=0 phR=0 runL=1 runR=1 kpL=2500 kiL=15000 kpR=2500 kiR=15000 drop=0'
    $parsed=Parse-Q3 $fixture
    if(!$parsed -or $parsed.rR -ne 3000) { throw 'Valid Q3 parse failed' }
    if($parsed.GetType().FullName -ne 'System.Management.Automation.PSCustomObject') { throw 'Q3 parser must return one PSCustomObject' }
    foreach($key in 'rL rR tL tR uL uR ms'.Split(' ')) {
        if($parsed.PSObject.Properties[$key].Value -is [array]) { throw ('Q3 field is not scalar: '+$key) }
    }
    foreach($bad in @($fixture.Replace('cpR=43501','cpR=43500'),$fixture.Replace('v=132','v=121'),$fixture.Replace('sgR=-1','sgR=1'),$fixture.Replace(' aR=510',''),($fixture+' ms=2'),($fixture+' broken'),$fixture.Replace('ok=1','ok=2'),$fixture.Replace('aL=500','aL=1001'))) {
        if(Parse-Q3 $bad) { throw 'Invalid frame accepted' }
    }
    if(Can-Drive) { throw 'Disconnected drive allowed' }
    $script:serial=[pscustomobject]@{IsOpen=$true}; $script:verified=$true
    $script:last=$parsed; $script:lastAt=[datetime]::UtcNow
    if(!(Can-Drive)) { throw 'Fresh valid state refused' }
    $script:lastAt=[datetime]::UtcNow.AddSeconds(-1)
    if(Can-Drive) { throw 'Stale state accepted' }
    $script:lastAt=[datetime]::UtcNow; $script:last.rc=1
    if(Can-Drive) { throw 'RC ownership bypassed' }
    $script:last.rc=0; $script:last.f=2048
    if(Can-Drive) { throw 'Fault bypassed' }
    'BENCH SELFTEST PASS: parser, compatibility, stale state, faults, RC and disconnected gating (14 assertions)'
    exit 0
}

$form=New-Object Windows.Forms.Form
$form.Text='R6 第三阶段 · 双轮 RPM / PI 测试台 v1.3.2'
$form.Size=New-Object Drawing.Size(1020,850); $form.MinimumSize=$form.Size
$form.Font=New-Object Drawing.Font('Microsoft YaHei UI',10)
$form.StartPosition='CenterScreen'
$ports=New-Object Windows.Forms.ComboBox; $ports.SetBounds(20,20,140,28); $ports.DropDownStyle='DropDownList'; $form.Controls.Add($ports)
function Refresh-Ports { $ports.Items.Clear(); foreach($p in [IO.Ports.SerialPort]::GetPortNames() | Sort-Object) { [void]$ports.Items.Add($p) }; if($ports.Items.Count) {$ports.SelectedIndex=0} }
$null=New-Button $form '刷新串口' 170 18 95 { Guard { Refresh-Ports } }
$script:connectButton=New-Button $form '连接' 275 18 100 { Guard {
    if($script:serial) { Disconnect; return }
    if(!$ports.SelectedItem) { throw '请选择串口。' }
    $script:serial=New-Object IO.Ports.SerialPort ([string]$ports.SelectedItem),115200,'None',8,'One'
    $script:serial.DtrEnable=$false; $script:serial.RtsEnable=$false
    $script:serial.ReadTimeout=30; $script:serial.WriteTimeout=50
    try {
        $script:serial.Open(); $script:serial.DiscardInBuffer()
        $script:last=$null; $script:verified=$false; $script:lastAt=[datetime]::MinValue
        $script:history.Clear(); $script:buffer=''; $script:missed=0
        $dir=Join-Path ([Environment]::GetFolderPath('LocalApplicationData')) 'R6MotorBench\phase3'
        [void][IO.Directory]::CreateDirectory($dir)
        $stamp=Get-Date -Format 'yyyyMMdd_HHmmss_fff'
        $script:writer=New-Object IO.StreamWriter (Join-Path $dir ($stamp+'.log')),$false,([Text.UTF8Encoding]::new($false))
        $script:csv=New-Object IO.StreamWriter (Join-Path $dir ($stamp+'.csv')),$false,([Text.UTF8Encoding]::new($false))
        $script:csv.WriteLine('pc_time,ms,target_L,target_R,rpm_L,rpm_R,instant_L,instant_R,duty_L,duty_R,applied_L,applied_R,faults,closed,lease,raw_L,raw_R,dt_ms')
        Log ('日志：'+$dir); Send 'Y 0'; Send 'B'; Send 'Q'
        $script:connectButton.Text='断开'
    } catch { Disconnect; throw }
} }
$null=New-Label $form '115200 · 8N1   |   L 4342.3 / R 4350.1   |   QEI +1 / -1' 395 23 590
$script:stateLabel=New-Label $form '未连接；先架空车轮。连接后会关闭 RC 并停车。' 20 62 960 30

$null=New-Label $form '闭环目标 RPM（+ 前进 / − 后退）' 20 105 470
$null=New-Label $form '左轮' 20 145 55; $targetL=New-Number $form 75 140 -45 45 0
$null=New-Label $form '右轮' 200 145 55; $targetR=New-Number $form 255 140 -45 45 0
$null=New-Button $form '应用双轮 RPM' 380 138 155 { Guard { Drive ('T {0} {1}' -f [int]$targetL.Value,[int]$targetR.Value) } }
$null=New-Label $form '开环有效 PWM（‰，±1000）' 20 190 400
$null=New-Label $form '左轮' 20 230 55; $pwmL=New-Number $form 75 225 -1000 1000 0
$null=New-Label $form '右轮' 200 230 55; $pwmR=New-Number $form 255 225 -1000 1000 0
$null=New-Button $form '应用双轮 PWM' 380 223 155 { Guard { Drive ('D {0} {1}' -f [int]$pwmL.Value,[int]$pwmR.Value) } }
$null=New-Label $form '按钮只在点击时下发，编辑数值不会驱动电机。' 20 270 590
$null=New-Button $form '停左轮' 20 305 110 { Guard { Send 'L' } }
$null=New-Button $form '停右轮' 140 305 110 { Guard { Send 'R' } }
$null=New-Button $form '两轮制动 B' 260 305 130 { Guard { Stop-All } }
$x=New-Button $form '紧急停止 X' 400 305 135 { Guard { Send 'X' } }; $x.BackColor=[Drawing.Color]::Salmon
$null=New-Button $form '清故障 F' 545 305 115 { Guard { Send 'F'; Send 'Q' } }
$null=New-Button $form '详细状态 S' 670 305 120 { Guard { Send 'S' } }

$null=New-Label $form '独立 PI 参数（起始值尚未实机整定，停车后设置）' 570 105 410 40
$null=New-Label $form '左 Kp / Ki' 570 155 105
$kpL=New-Number $form 680 150 0 100 25 2; $kiL=New-Number $form 790 150 0 1000 150 2
$null=New-Label $form '右 Kp / Ki' 570 200 105
$kpR=New-Number $form 680 195 0 100 25 2; $kiR=New-Number $form 790 195 0 1000 150 2
$null=New-Button $form '设置左右 PI' 680 240 210 { Guard {
    if(!(Can-Drive) -or $script:last.oL -ne 0 -or $script:last.oR -ne 0) { throw '请先停车并等待新状态。' }
    Send ('GL {0} {1}' -f [int]($kpL.Value*100),[int]($kiL.Value*100))
    Send ('GR {0} {1}' -f [int]($kpR.Value*100),[int]($kiR.Value*100))
} }
$script:readout=New-Label $form 'RPM / PWM：等待第三阶段状态' 20 355 960 55
$plot=New-Object Windows.Forms.Panel; $plot.SetBounds(20,415,950,160); $plot.BackColor=[Drawing.Color]::White; $form.Controls.Add($plot)
$plot.Add_Paint({ param($sender,$eventArgs)
    $g=$eventArgs.Graphics; $w=$sender.ClientSize.Width; $h=$sender.ClientSize.Height
    $g.DrawLine([Drawing.Pens]::LightGray,0,[int]($h/2),$w,[int]($h/2))
    $g.DrawString('最近 20 秒：左蓝 / 右橙，±60 RPM',$form.Font,[Drawing.Brushes]::Gray,4,2)
    $n=$script:history.Count
    if($n -lt 2) { return }
    for($i=1;$i -lt $n;$i++) {
        $a=$script:history[$i-1]; $b=$script:history[$i]
        $x1=[int](($i-1)*($w-1)/199); $x2=[int]($i*($w-1)/199)
        foreach($side in @('L','R')) {
            $pen=if($side -eq 'L'){[Drawing.Pens]::DodgerBlue}else{[Drawing.Pens]::DarkOrange}
            $sampleA=[double]$a[$side]; $sampleB=[double]$b[$side]
            $y1=[int]($h/2-[math]::Max(-60.0,[math]::Min(60.0,$sampleA))*$h/120.0)
            $y2=[int]($h/2-[math]::Max(-60.0,[math]::Min(60.0,$sampleB))*$h/120.0)
            $g.DrawLine($pen,$x1,$y1,$x2,$y2)
        }
    }
})
$script:logBox=New-Object Windows.Forms.TextBox; $script:logBox.SetBounds(20,590,950,180)
$script:logBox.Multiline=$true; $script:logBox.ReadOnly=$true; $script:logBox.ScrollBars='Vertical'; $form.Controls.Add($script:logBox)
$null=New-Label $form '电脑超时 750ms 自动制动；本台断联后不自动恢复运行。首次从低目标开始，确认符号再整定。' 20 777 970

$timer=New-Object Windows.Forms.Timer; $timer.Interval=100
$timer.Add_Tick({
    if($script:tickBusy) { return }; $script:tickBusy=$true
    try {
        if(!$script:serial -or !$script:serial.IsOpen) { return }
        $script:buffer+=$script:serial.ReadExisting()
        if($script:buffer.Length -gt 16384) { throw '接收数据异常，连接已关闭。' }
        while($script:buffer.Contains("`n")) {
            $end=$script:buffer.IndexOf("`n"); $line=$script:buffer.Substring(0,$end).Trim("`r")
            $script:buffer=$script:buffer.Substring($end+1)
            if(!$line) { continue }
            Log $line
            $q=Parse-Q3 $line
            if(!$q) { continue }
            # Require MCU time to advance; repeated buffered frames cannot renew health.
            if($script:last -and $q.ms -eq $script:last.ms) { continue }
            if($script:last -and $q.ms -lt $script:last.ms -and ($script:last.ms-$q.ms) -lt 2147483648) {
                Send 'B'; $script:verified=$false; throw '检测到固件重启，请重新连接。'
            }
            $script:last=$q; $script:lastAt=[datetime]::UtcNow; $script:verified=$true; $script:missed=0
            $script:stateLabel.Text=('已验证 v1.3.2 | 故障 0x{0:X4} | 许可 {1} | RC {2} | 闭环 {3} | PC超时保护 {4}' -f $q.f,$q.ok,$q.rc,$q.cl,$q.lease)
            # Convert every scaled Q3 value to a scalar Double first. This avoids
            # PowerShell treating a collection as the left operand of division.
            $rpmL = [double]$q.rL / 100.0
            $rpmR = [double]$q.rR / 100.0
            $targetLValue = [double]$q.tL / 100.0
            $targetRValue = [double]$q.tR / 100.0
            $instantL = [double]$q.uL / 100.0
            $instantR = [double]$q.uR / 100.0
            $script:readout.Text=('左：{0:F2} RPM（目标 {1:F2}） PWM 请求/实际 {2}/{3}‰  PH {4}    右：{5:F2} RPM（目标 {6:F2}） PWM {7}/{8}‰ PH {9}' -f $rpmL,$targetLValue,$q.oL,$q.aL,$q.phL,$rpmR,$targetRValue,$q.oR,$q.aR,$q.phR)
            $script:history.Add(@{L=[double]$rpmL;R=[double]$rpmR}); if($script:history.Count -gt 200){$script:history.RemoveAt(0)}; $plot.Invalidate()
            $values=@([datetime]::Now.ToString('o'),$q.ms,$targetLValue,$targetRValue,$rpmL,$rpmR,$instantL,$instantR,$q.oL,$q.oR,$q.aL,$q.aR,$q.f,$q.cl,$q.lease,$q.pL,$q.pR,$q.dt)
            $script:csv.WriteLine(($values | ForEach-Object { [Convert]::ToString($_,[Globalization.CultureInfo]::InvariantCulture) }) -join ','); $script:csv.Flush()
        }
        if($script:verified -and ([datetime]::UtcNow-$script:lastAt).TotalMilliseconds -ge 500) {
            if($script:missed -eq 0) { Send 'B'; Log '状态超过500ms未更新：已请求停车，停止心跳。' }
            $script:missed++; $script:stateLabel.Text='状态过期；运行已拦截，请检查连接。'
        }
        if($script:missed -eq 0 -and (Can-Drive) -and $script:last.lease -eq 1) { Send 'H' }
        Send 'Q'
    } catch {
        $err = $_
        $lineNo = $err.InvocationInfo.ScriptLineNumber
        $sourceLine = $err.InvocationInfo.Line
        Log ('控制台异常：{0} | motor_bench.ps1:{1} | {2}' -f $err.Exception.Message,$lineNo,($sourceLine.Trim()))
        Disconnect
    }
    finally { $script:tickBusy=$false }
})
$form.Add_FormClosing({ $timer.Stop(); Disconnect })
Refresh-Ports
if($SmokeTest) {
    $closer=New-Object Windows.Forms.Timer; $closer.Interval=400
    $closer.Add_Tick({
        $closer.Stop()
        $bitmap=New-Object Drawing.Bitmap $form.Width,$form.Height
        $form.DrawToBitmap($bitmap,(New-Object Drawing.Rectangle 0,0,$form.Width,$form.Height))
        $bitmap.Save((Join-Path $PSScriptRoot '..\evidence\bench_preview.png'),[Drawing.Imaging.ImageFormat]::Png)
        $bitmap.Dispose(); $form.Close()
    }); $closer.Start()
}
$timer.Start(); [void]$form.ShowDialog(); $timer.Dispose()
if($SmokeTest) { 'BENCH GUI SMOKE PASS: created, painted and closed; no serial port opened' }
