# Compatible con Windows PowerShell 5.1 y PowerShell 7.
<#
    analisis_3x.ps1 - Analiza los logs de medicion_3x.ps1 (3 rondas de telemetria $T)
    ---------------------------------------------------------------------------------
    Lee docs\bench\medicion3x_ronda{1,2,3}.log, extrae las lineas $T (JSON), calcula
    las metricas por ronda y la comparacion entre rondas, y escribe:
        - docs\bench\analisis3x.json   (todas las metricas en bruto, para el informe)
        - stdout con un resumen legible

    Uso: pwsh -NoProfile -File .\analisis_3x.ps1
#>
[CmdletBinding()]
param(
    [string]$Dir = 'C:\Users\asus\AutoNex\docs\bench'
)

$ErrorActionPreference = 'Stop'

function Mean([double[]]$v) { if ($v.Count -eq 0) { return [double]::NaN }; $s = 0.0; foreach ($x in $v) { $s += $x }; return $s / $v.Count }
function Std([double[]]$v) {
    if ($v.Count -lt 2) { return [double]::NaN }
    $m = Mean $v; $s = 0.0
    foreach ($x in $v) { $s += ($x - $m) * ($x - $m) }
    return [math]::Sqrt($s / ($v.Count - 1))
}
function Mn([double[]]$v) { if ($v.Count -eq 0) { return [double]::NaN }; $m = $v[0]; foreach ($x in $v) { if ($x -lt $m) { $m = $x } }; return $m }
function Mx([double[]]$v) { if ($v.Count -eq 0) { return [double]::NaN }; $m = $v[0]; foreach ($x in $v) { if ($x -gt $m) { $m = $x } }; return $m }
function R2($x, [int]$d = 3) { if ($null -eq $x -or [double]::IsNaN([double]$x)) { return 'n/a' }; return [math]::Round([double]$x, $d) }
function PctValid([double[]]$v) { if ($v.Count -eq 0) { return [double]::NaN }; $c = 0; foreach ($x in $v) { if ($x -eq 1) { $c++ } }; return 100.0 * $c / $v.Count }

$rounds = @()

foreach ($r in 1..3) {
    $path = Join-Path $Dir ("medicion3x_ronda{0}.log" -f $r)
    if (-not (Test-Path -LiteralPath $path)) { throw "Falta el log: $path" }

    $raw        = Get-Content -LiteralPath $path -Raw
    $allLines   = $raw -split "`n"
    $tLines     = @()
    $corrupt    = 0
    $corruptLines = @()
    $otherNonEmpty = @()

    foreach ($ln in $allLines) {
        $tl = $ln.TrimEnd("`r")
        if ($tl.Length -eq 0) { continue }
        if ($tl.StartsWith('$T')) {
            $json = $tl.Substring(2).Trim()
            if (-not $json.EndsWith('}')) { $corrupt++; $corruptLines += $tl; continue }   # truncada (fin de ronda)
            try { $tLines += ($json | ConvertFrom-Json) } catch { $corrupt++; $corruptLines += $tl }
        } elseif ($tl.StartsWith('$L')) {
            # barrido LiDAR: no se analiza, solo se cuenta
        } else {
            $otherNonEmpty += $tl
        }
    }

    $n = $tLines.Count
    if ($n -lt 2) { throw "Ronda $r : solo $n lineas `$T validas en $path" }

    # ---- series -------------------------------------------------------------
    $t     = [double[]]($tLines | ForEach-Object { $_.t })
    $t0    = $t[0]; $t1 = $t[$n - 1]
    $durMs = $t1 - $t0
    $durS  = $durMs / 1000.0

    # monotonia de t + eventos (huecos, saltos de lid_chk)
    $nonMono = 0; $maxGap = 0.0; $gapsOver200 = 0; $equalSteps = 0
    $gapEvents = @()
    $chkEvents = @()
    for ($i = 1; $i -lt $n; $i++) {
        $d = $t[$i] - $t[$i - 1]
        if ($d -le 0) { $nonMono++; if ($d -eq 0) { $equalSteps++ } }
        if ($d -gt $maxGap) { $maxGap = $d }
        if ($d -gt 200) {
            $gapsOver200++
            $gapEvents += [pscustomobject]@{
                t_prev = $t[$i - 1]; t = $t[$i]; dt_ms = $d
                imu_n_prev = $tLines[$i - 1].imu_n; imu_n = $tLines[$i].imu_n
                dt_ms_imu = $tLines[$i].imu_n - $tLines[$i - 1].imu_n
                lid_pk_prev = $tLines[$i - 1].lid_pk; lid_pk = $tLines[$i].lid_pk
                lid_rev_prev = $tLines[$i - 1].lid_rev; lid_rev = $tLines[$i].lid_rev
                yaw_prev = $tLines[$i - 1].yaw; yaw = $tLines[$i].yaw
            }
        }
        $dc = $tLines[$i].lid_chk - $tLines[$i - 1].lid_chk
        if ($dc -ne 0) {
            $chkEvents += [pscustomobject]@{
                indice = $i; t = $t[$i]; chk_prev = $tLines[$i - 1].lid_chk
                chk = $tLines[$i].lid_chk; delta = $dc
                lid_pk_prev = $tLines[$i - 1].lid_pk; lid_pk = $tLines[$i].lid_pk
                lid_rev = $tLines[$i].lid_rev
            }
        }
    }

    # ---- IMU ----------------------------------------------------------------
    $imuN   = [double[]]($tLines | ForEach-Object { $_.imu_n })
    $imuErr = [double[]]($tLines | ForEach-Object { $_.imu_err })
    $dps    = [double[]]($tLines | ForEach-Object { $_.dps })
    $bias   = [double[]]($tLines | ForEach-Object { $_.bias })
    $ax = [double[]]($tLines | ForEach-Object { $_.ax }); $ay = [double[]]($tLines | ForEach-Object { $_.ay }); $az = [double[]]($tLines | ForEach-Object { $_.az })
    $accOk = [double[]]($tLines | ForEach-Object { $_.acc_ok })
    $mag = [double[]](0..($n - 1) | ForEach-Object { [math]::Sqrt($ax[$_] * $ax[$_] + $ay[$_] * $ay[$_] + $az[$_] * $az[$_]) })

    $dImuN = $imuN[$n - 1] - $imuN[0]
    $imuHz = if ($durS -gt 0) { $dImuN / $durS } else { [double]::NaN }
    $dImuErr = $imuErr[$n - 1] - $imuErr[0]
    $imuErrMax = Mx $imuErr

    # ---- ToF ----------------------------------------------------------------
    $tofOk = [double[]]($tLines | ForEach-Object { $_.tof_ok })
    $tofAll = [double[]]($tLines | ForEach-Object { $_.tof_mm })
    $tofVal = [double[]]($tofAll | Where-Object { $tofAllOk -ne $null } ) # placeholder, se recalcula abajo
    $tofVal = @()
    for ($i = 0; $i -lt $n; $i++) { if ($tofOk[$i] -eq 1) { $tofVal += $tofAll[$i] } }
    $tofVal = [double[]]$tofVal
    $tofZero = 0; foreach ($x in $tofVal) { if ($x -le 0) { $tofZero++ } }

    # ---- LiDAR --------------------------------------------------------------
    $lidPk  = [double[]]($tLines | ForEach-Object { $_.lid_pk })
    $lidChk = [double[]]($tLines | ForEach-Object { $_.lid_chk })
    $lidRev = [double[]]($tLines | ForEach-Object { $_.lid_rev })
    $lidPts = [double[]]($tLines | ForEach-Object { $_.lid_pts })
    $lidRaw = [double[]]($tLines | ForEach-Object { $_.lid_raw })
    $dPk  = $lidPk[$n - 1]  - $lidPk[0]
    $dChk = $lidChk[$n - 1] - $lidChk[0]
    $dRev = $lidRev[$n - 1] - $lidRev[0]
    $dPts = $lidPts[$n - 1] - $lidPts[0]
    $dRaw = $lidRaw[$n - 1] - $lidRaw[0]
    $revS = if ($durS -gt 0) { $dRev / $durS } else { [double]::NaN }
    $ptsRev = if ($dRev -gt 0) { $dPts / $dRev } else { [double]::NaN }

    # ---- Encoder ------------------------------------------------------------
    $encOk   = [double[]]($tLines | ForEach-Object { $_.enc_ok })
    $enc     = [double[]]($tLines | ForEach-Object { $_.enc })
    $cps     = [double[]]($tLines | ForEach-Object { $_.cps })
    $distMm  = [double[]]($tLines | ForEach-Object { $_.dist_mm })
    $speed   = [double[]]($tLines | ForEach-Object { $_.speed_cm_s })
    $dEnc    = $enc[$n - 1] - $enc[0]
    $dDist   = $distMm[$n - 1] - $distMm[0]
    $encMin  = Mn $enc; $encMax = Mx $enc

    # ---- Servo / cmd --------------------------------------------------------
    $cmd = [double[]]($tLines | ForEach-Object { $_.cmd })
    $cmdUniq = ($cmd | Sort-Object -Unique)
    $cmdNonZero = 0; foreach ($x in $cmd) { if ($x -ne 0) { $cmdNonZero++ } }

    # ---- Camara -------------------------------------------------------------
    $camOk    = [double[]]($tLines | ForEach-Object { $_.cam_ok })
    $camBytes = [double[]]($tLines | ForEach-Object { $_.cam_bytes })
    $camLost  = [double[]]($tLines | ForEach-Object { $_.cam_lost })
    $dCamB    = $camBytes[$n - 1] - $camBytes[0]
    $dCamLost = $camLost[$n - 1] - $camLost[0]
    $camBs    = if ($durS -gt 0) { $dCamB / $durS } else { [double]::NaN }

    # ---- Yaw ----------------------------------------------------------------
    $yaw = [double[]]($tLines | ForEach-Object { $_.yaw })
    $yawDrift = $yaw[$n - 1] - $yaw[0]

    $rounds += [pscustomobject]@{
        ronda       = $r
        archivo     = $path
        muestras    = $n
        corruptas   = $corrupt
        corruptas_ejemplos = ($corruptLines | ForEach-Object { $_.Substring(0, [Math]::Min(160, $_.Length)) })
        huecos_gt200 = $gapEvents
        eventos_lid_chk = $chkEvents
        boot_en_log = (@($otherNonEmpty | Where-Object { $_ -like '*app_init*' -or $_ -like '*cpu_start*' -or $_ -like '*reset_reason*' }))
        otras_lineas= $otherNonEmpty.Count
        otras_ejemplos = ($otherNonEmpty | Select-Object -First 3)
        t_ini_ms    = $t0
        t_fin_ms    = $t1
        dur_s       = [math]::Round($durS, 3)
        muestras_por_s = R2 ($n / $durS)
        t_no_monotono = $nonMono
        t_pasos_iguales = $equalSteps
        t_gap_max_ms = $maxGap
        t_gaps_gt200 = $gapsOver200
        imu_delta   = $dImuN
        imu_n_ini   = $imuN[0]
        imu_n_fin   = $imuN[$n - 1]
        imu_hz      = R2 $imuHz 2
        imu_err_delta = $dImuErr
        imu_err_max = $imuErrMax
        dps_mean    = R2 (Mean $dps) 3
        dps_std     = R2 (Std $dps) 3
        dps_min     = R2 (Mn $dps) 3
        dps_max     = R2 (Mx $dps) 3
        bias_mean   = R2 (Mean $bias) 4
        ax_mean     = R2 (Mean $ax) 4
        ax_std      = R2 (Std $ax) 4
        ay_mean     = R2 (Mean $ay) 4
        ay_std      = R2 (Std $ay) 4
        az_mean     = R2 (Mean $az) 4
        az_std      = R2 (Std $az) 4
        acc_mag_mean= R2 (Mean $mag) 4
        acc_ok_pct  = R2 (PctValid $accOk) 2
        tof_ok_pct  = R2 (PctValid $tofOk) 2
        tof_n_valid = $tofVal.Count
        tof_zero_n  = $tofZero
        tof_mm_mean = R2 (Mean $tofVal) 2
        tof_mm_std  = R2 (Std $tofVal) 2
        tof_mm_min  = R2 (Mn $tofVal) 2
        tof_mm_max  = R2 (Mx $tofVal) 2
        lid_pk_delta  = $dPk
        lid_chk_delta = $dChk
        lid_chk_ini   = $lidChk[0]
        lid_chk_fin   = $lidChk[$n - 1]
        lid_pk_ini    = $lidPk[0]
        lid_pk_fin    = $lidPk[$n - 1]
        lid_rev_ini   = $lidRev[0]
        lid_rev_fin   = $lidRev[$n - 1]
        lid_rev_delta = $dRev
        lid_pts_delta = $dPts
        lid_raw_delta = $dRaw
        lid_rev_s     = R2 $revS 3
        lid_pts_por_rev = R2 $ptsRev 2
        lid_pk_s      = R2 ($dPk / $durS) 2
        enc_ok_pct  = R2 (PctValid $encOk) 2
        enc_ini     = $enc[0]
        enc_fin     = $enc[$n - 1]
        enc_delta   = $dEnc
        enc_min     = $encMin
        enc_max     = $encMax
        cps_mean    = R2 (Mean $cps) 4
        cps_std     = R2 (Std $cps) 4
        speed_mean  = R2 (Mean $speed) 4
        dist_ini    = $distMm[0]
        dist_fin    = $distMm[$n - 1]
        dist_delta  = R2 $dDist 2
        cmd_valores = ($cmdUniq -join ',')
        cmd_no_cero = $cmdNonZero
        cam_ok_pct  = R2 (PctValid $camOk) 2
        cam_bytes_delta = $dCamB
        cam_bytes_s = R2 $camBs 2
        cam_lost_delta = $dCamLost
        yaw_ini     = R2 $yaw[0] 4
        yaw_fin     = R2 $yaw[$n - 1] 4
        yaw_drift   = R2 $yawDrift 4
        yaw_min     = R2 (Mn $yaw) 4
        yaw_max     = R2 (Mx $yaw) 4
    }
}

# --- Comparacion entre rondas ------------------------------------------------
$metricas = @(
    'muestras_por_s', 'imu_hz', 'imu_err_max', 'dps_mean', 'dps_std', 'bias_mean',
    'ax_mean', 'ay_mean', 'az_mean', 'acc_mag_mean', 'acc_ok_pct',
    'tof_ok_pct', 'tof_mm_mean', 'tof_mm_std', 'cam_ok_pct',
    'lid_rev_s', 'lid_pts_por_rev', 'lid_pk_s', 'enc_ok_pct', 'cps_mean', 'cps_std',
    'cam_bytes_s', 'yaw_drift'
)
$comparacion = @()
foreach ($m in $metricas) {
    $vals = [double[]]($rounds | ForEach-Object { [double]$_.$m })
    $comparacion += [pscustomobject]@{
        metrica   = $m
        r1        = $vals[0]
        r2        = $vals[1]
        r3        = $vals[2]
        media     = R2 (Mean $vals) 3
        dispersion = R2 (Std $vals) 3
        rango     = R2 ((Mx $vals) - (Mn $vals)) 3
    }
}

# Deltas absolutos entre rondas (contadores que deben crecer o quedarse igual)
$contadores = @()
foreach ($m in @('imu_delta', 'imu_err_delta', 'lid_pk_delta', 'lid_chk_delta', 'lid_rev_delta', 'lid_pts_delta', 'enc_delta', 'dist_delta', 'cam_bytes_delta', 'cam_lost_delta')) {
    $contadores += [pscustomobject]@{
        contador = $m
        r1 = $rounds[0].$m
        r2 = $rounds[1].$m
        r3 = $rounds[2].$m
    }
}

# Continuidad de t y yaw entre rondas (detecta reinicios)
$entre = @()
for ($i = 1; $i -lt $rounds.Count; $i++) {
    $a = $rounds[$i - 1]; $b = $rounds[$i]
    $entre += [pscustomobject]@{
        par              = "r$($a.ronda)->r$($b.ronda)"
        t_fin_anterior   = $a.t_fin_ms
        t_ini_siguiente  = $b.t_ini_ms
        dt_entre_rondas_ms = $b.t_ini_ms - $a.t_fin_ms
        imu_n_fin_anterior = $a.imu_n_fin
        imu_n_ini_siguiente = $b.imu_n_ini
        reinicio_detectado = ($b.imu_n_ini -lt $a.imu_n_fin -or $b.t_ini_ms -lt $a.t_fin_ms -or $b.lid_rev_ini -lt $a.lid_rev_fin)
        lid_pk_fin_anterior = $a.lid_pk_fin
        lid_pk_ini_siguiente = $b.lid_pk_ini
        yaw_fin_anterior = $a.yaw_fin
        yaw_ini_siguiente= $b.yaw_ini
        dyaw_entre_rondas= R2 ($b.yaw_ini - $a.yaw_fin) 4
        enc_salto        = $b.enc_ini - $a.enc_fin
    }
}

$out = [pscustomobject]@{
    generado  = (Get-Date).ToString('s')
    rondas    = $rounds
    comparacion = $comparacion
    contadores  = $contadores
    entre_rondas = $entre
}

$jsonPath = Join-Path $Dir 'analisis3x.json'
$out | ConvertTo-Json -Depth 6 | ForEach-Object {
    [System.IO.File]::WriteAllText($jsonPath, $_, (New-Object System.Text.UTF8Encoding($false)))
}

Write-Host ""
Write-Host "=== COMPARACION ENTRE RONDAS ===" -ForegroundColor Cyan
$comparacion | Format-Table metrica, r1, r2, r3, media, dispersion, rango -AutoSize | Out-String -Width 200 | Write-Host
Write-Host "=== CONTADORES (deltas por ronda) ===" -ForegroundColor Cyan
$contadores | Format-Table -AutoSize | Out-String -Width 200 | Write-Host
Write-Host "=== ENTRE RONDAS (reinicios / continuidad) ===" -ForegroundColor Cyan
$entre | Format-Table -AutoSize | Out-String -Width 200 | Write-Host
Write-Host "=== ANOMALIAS: lineas truncadas, huecos de t y cambios de lid_chk ===" -ForegroundColor Cyan
foreach ($rd in $rounds) {
    Write-Host ("ronda {0}: truncadas={1} huecos>200ms={2} eventos lid_chk={3}" -f `
        $rd.ronda, $rd.corruptas, $rd.huecos_gt200.Count, $rd.eventos_lid_chk.Count)
    foreach ($cl in $rd.corruptas_ejemplos) { Write-Host ("   truncada: {0}" -f $cl) }
    foreach ($g in $rd.huecos_gt200) {
        Write-Host ("   hueco: t {0} -> {1} (dt {2} ms); d imu_n={3}; d lid_pk={4}; yaw {5}->{6}" -f `
            $g.t_prev, $g.t, $g.dt_ms, $g.dt_ms_imu, ($g.lid_pk - $g.lid_pk_prev), $g.yaw_prev, $g.yaw)
    }
    foreach ($c in $rd.eventos_lid_chk) {
        Write-Host ("   lid_chk: indice {0} t={1}  {2}->{3} (delta {4}); lid_pk {5}->{6}; lid_rev={7}" -f `
            $c.indice, $c.t, $c.chk_prev, $c.chk, $c.delta, $c.lid_pk_prev, $c.lid_pk, $c.lid_rev)
    }
    if ($rd.boot_en_log.Count -gt 0) { Write-Host ("   OJO ronda {0}: hay lineas de ARRANQUE en el log" -f $rd.ronda) -ForegroundColor Yellow }
}
Write-Host "=== DETALLE POR RONDA ===" -ForegroundColor Cyan
$rounds | Format-List | Out-String -Width 200 | Write-Host
Write-Host ("JSON: {0}" -f $jsonPath)
