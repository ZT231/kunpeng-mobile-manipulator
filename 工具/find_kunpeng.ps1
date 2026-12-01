# ============================================================
#  查鲲鹏板 IP（find_kunpeng.ps1）
#  用法：先连手机热点，然后在 PowerShell 里执行
#      powershell -ExecutionPolicy Bypass -File .\find_kunpeng.ps1
#  原理：取「带默认网关的活跃网卡」所在 /24 网段，并发 ping 全段，
#        再对存活地址测 22 端口，最后抓 SSH banner 认板子。
# ============================================================
$ErrorActionPreference = 'SilentlyContinue'

# ---------- 1. 定位本机热点网段 ----------
$cfg = Get-NetIPConfiguration |
       Where-Object { $_.IPv4DefaultGateway -and $_.NetAdapter.Status -eq 'Up' } |
       Select-Object -First 1
if (-not $cfg) {
    Write-Host "[X] 没有找到带默认网关的活跃网卡。请先把电脑连上手机热点。" -ForegroundColor Red
    exit 1
}

$me     = $cfg.IPv4Address.IPAddress
$prefix = (($me -split '\.')[0..2]) -join '.'
$gw     = $cfg.IPv4DefaultGateway.NextHop

Write-Host ""
Write-Host "本机地址 : $me"
Write-Host "默认网关 : $gw"
Write-Host "扫描网段 : $prefix.0/24"
Write-Host ""

# ---------- 2. 并发 ping 全段（扫两轮，防止漏掉刚上线的设备） ----------
$alive = New-Object 'System.Collections.Generic.HashSet[string]'

foreach ($round in 1..2) {
    $list = @()
    foreach ($i in 1..254) {
        $ip = "$prefix.$i"
        $p  = New-Object System.Net.NetworkInformation.Ping
        $list += [PSCustomObject]@{ IP = $ip; Obj = $p; Task = $p.SendPingAsync($ip, 800) }
    }
    foreach ($x in $list) {
        try {
            $r = $x.Task.GetAwaiter().GetResult()
            if ($r.Status -eq 'Success') { [void]$alive.Add($x.IP) }
        } catch { }
    }
    Write-Host ("第 {0} 轮 ping 完成，存活 {1} 台" -f $round, $alive.Count)
}

# ---------- 3. 对存活地址测 22 端口（SSH） ----------
$sshHosts = @()
foreach ($ip in $alive) {
    $c  = New-Object System.Net.Sockets.TcpClient
    $ok = $false
    try {
        $ar = $c.BeginConnect($ip, 22, $null, $null)
        if ($ar.AsyncWaitHandle.WaitOne(1500, $false) -and $c.Connected) { $ok = $true }
    } catch { }
    $c.Close()
    if ($ok) { $sshHosts += $ip }
}

# ---------- 4. 抓 SSH banner，认板子 ----------
function Get-SshBanner([string]$ip) {
    $c = New-Object System.Net.Sockets.TcpClient
    try {
        $c.Connect($ip, 22)
        $s = $c.GetStream()
        $s.ReadTimeout = 1500
        $buf = New-Object byte[] 160
        $n = $s.Read($buf, 0, 160)
        if ($n -gt 0) { return ([System.Text.Encoding]::ASCII.GetString($buf, 0, $n)).Trim() }
    } catch { }
    finally { $c.Close() }
    return ""
}

Write-Host ""
if ($sshHosts.Count -eq 0) {
    Write-Host "[X] 网段内没有开放 22 端口的设备。" -ForegroundColor Red
    Write-Host "    可能原因："
    Write-Host "    1) 板子电源没接 / 没开机"
    Write-Host "    2) 板子 WiFi 连的是别的热点（不是这台手机）"
    Write-Host "    3) 手机热点开了「AP 隔离」或设备白名单，把板子挡在外面"
    Write-Host "    4) 板子连了有线，或处于 SoftAP 模式（那种情况地址固定 192.168.4.100）"
    exit 0
}

Write-Host "开放 22 端口的设备："
$found = $false
foreach ($ip in $sshHosts) {
    $banner = Get-SshBanner $ip
    $isBoard = $banner -match 'OpenSSH'
    $tag = if ($isBoard) { "<== 很可能是鲲鹏板（SSH-2.0-OpenSSH）" } else { "" }
    Write-Host ("  {0,-16} {1}  {2}" -f $ip, $banner, $tag)
    if ($isBoard -and -not $found) {
        Write-Host ""
        Write-Host ("下一步：  ssh root@{0}" -f $ip) -ForegroundColor Green
        $found = $true
    }
}
Write-Host ""
Write-Host "登录口令：openEuler"
