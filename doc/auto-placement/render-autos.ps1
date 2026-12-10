param(
    [Parameter(Mandatory = $true)][string]$PosesPath,
    [Parameter(Mandatory = $true)][string]$OutDir
)

Add-Type -AssemblyName System.Drawing

# ---------- Robot footprint (inches), from the Pedro visualizer ----------
$RobotWidth  = 17.6
$RobotLength = 13.3

# ---------- Read the poses straight from Poses.java so the pictures always match the code ----------
$poses = @{}
$src = Get-Content -Raw -Path $PosesPath
foreach ($m in [regex]::Matches($src, 'Pose\s+(\w+)\s*=\s*P\.of\(\s*([\d.]+)\s*,\s*([\d.]+)\s*,\s*([\d.]+)\s*\)')) {
    $poses[$m.Groups[1].Value] = @{
        X = [double]$m.Groups[2].Value
        Y = [double]$m.Groups[3].Value
        H = [double]$m.Groups[4].Value
    }
}

# ---------- Canvas ----------
$S  = 6.0      # pixels per inch
$ML = 74; $MT = 96; $MR = 74; $MB = 168
$W  = [int]($ML + 144 * $S + $MR)
$H  = [int]($MT + 144 * $S + $MB)

function Get-FX([double]$x) { return [single]($ML + $x * $S) }
function Get-FY([double]$y) { return [single]($MT + (144.0 - $y) * $S) }

function New-Color([int]$a, [int]$r, [int]$g, [int]$b) { return [System.Drawing.Color]::FromArgb($a, $r, $g, $b) }

function Add-CenteredText($g, [string]$text, [double]$cx, [double]$cy, $font, $color, [bool]$halo) {
    $sz = $g.MeasureString($text, $font)
    $x = [single]($cx - $sz.Width / 2); $y = [single]($cy - $sz.Height / 2)
    if ($halo) {
        $bg = New-Object System.Drawing.SolidBrush (New-Color 225 255 255 255)
        $g.FillRectangle($bg, $x - 2, $y, $sz.Width + 4, $sz.Height)
        $bg.Dispose()
    }
    $br = New-Object System.Drawing.SolidBrush $color
    $g.DrawString($text, $font, $br, $x, $y)
    $br.Dispose()
}

function Add-FieldRect($g, [double]$x0, [double]$y0, [double]$x1, [double]$y1, $fill, $pen) {
    $px = Get-FX $x0; $py = Get-FY $y1
    $pw = [single](($x1 - $x0) * $S); $ph = [single](($y1 - $y0) * $S)
    if ($fill) { $b = New-Object System.Drawing.SolidBrush $fill; $g.FillRectangle($b, $px, $py, $pw, $ph); $b.Dispose() }
    if ($pen)  { $g.DrawRectangle($pen, $px, $py, $pw, $ph) }
}

function Add-Robot($g, $pose, $fill, $outline, [single]$lineWidth, [bool]$dashed) {
    $state = $g.Save()
    $g.TranslateTransform((Get-FX $pose.X), (Get-FY $pose.Y))
    $g.RotateTransform([single](-$pose.H))
    $l = [single]($RobotLength * $S); $w = [single]($RobotWidth * $S)
    if ($fill) { $b = New-Object System.Drawing.SolidBrush $fill; $g.FillRectangle($b, -$l / 2, -$w / 2, $l, $w); $b.Dispose() }
    $pen = New-Object System.Drawing.Pen $outline, $lineWidth
    if ($dashed) { $pen.DashStyle = [System.Drawing.Drawing2D.DashStyle]::Dash }
    $g.DrawRectangle($pen, -$l / 2, -$w / 2, $l, $w)
    # front edge + heading arrow
    $front = New-Object System.Drawing.Pen $outline, ([single]($lineWidth + 3))
    $g.DrawLine($front, $l / 2, -$w / 2, $l / 2, $w / 2)
    $arrow = New-Object System.Drawing.Pen $outline, ([single]2.5)
    $arrow.CustomEndCap = New-Object System.Drawing.Drawing2D.AdjustableArrowCap 4, 5
    $g.DrawLine($arrow, [single]0, [single]0, [single]($l / 2 + 22), [single]0)
    $pen.Dispose(); $front.Dispose(); $arrow.Dispose()
    $g.Restore($state)
}

function Get-Footprint($pose) {
    # axis-aligned box of the robot (headings here are multiples of 90)
    $rad = $pose.H * [Math]::PI / 180.0
    $c = [Math]::Abs([Math]::Cos($rad)); $s = [Math]::Abs([Math]::Sin($rad))
    $hx = ($RobotLength * $c + $RobotWidth * $s) / 2.0
    $hy = ($RobotLength * $s + $RobotWidth * $c) / 2.0
    return @{ X0 = $pose.X - $hx; X1 = $pose.X + $hx; Y0 = $pose.Y - $hy; Y1 = $pose.Y + $hy }
}

function Format-Gap([string]$name, [double]$gap) {
    if ($gap -lt 0.15) { return ('{0} 0.0 (TOUCHING)' -f $name) }
    return ('{0} {1:N1}' -f $name, $gap)
}

function Get-PathPoints($seg) {
    $pts = New-Object System.Collections.Generic.List[System.Drawing.PointF]
    if ($seg.Count -eq 2) {
        $a = $seg[0]; $b = $seg[1]
        $pts.Add((New-Object System.Drawing.PointF (Get-FX $a.X), (Get-FY $a.Y)))
        $pts.Add((New-Object System.Drawing.PointF (Get-FX $b.X), (Get-FY $b.Y)))
    } else {
        $a = $seg[0]; $c = $seg[1]; $b = $seg[2]
        for ($i = 0; $i -le 40; $i++) {
            $t = $i / 40.0; $u = 1 - $t
            $x = $u * $u * $a.X + 2 * $u * $t * $c.X + $t * $t * $b.X
            $y = $u * $u * $a.Y + 2 * $u * $t * $c.Y + $t * $t * $b.Y
            $pts.Add((New-Object System.Drawing.PointF (Get-FX $x), (Get-FY $y)))
        }
    }
    return ,$pts.ToArray()
}

# Blue pictures reuse the red label positions, turned 180 degrees about the field centre.
function Get-Anchor([bool]$isRed, [double]$x, [double]$y) {
    if ($isRed) { return @($x, $y) }
    return @((144.0 - $x), (144.0 - $y))
}

function New-AutoImage($auto) {
    $isRed = $auto.Red
    $p = $auto.Prefix
    $bmp = New-Object System.Drawing.Bitmap $W, $H
    $g = [System.Drawing.Graphics]::FromImage($bmp)
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::AntiAlias
    $g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::AntiAliasGridFit
    $g.Clear([System.Drawing.Color]::White)

    $fTitle = New-Object System.Drawing.Font 'Segoe UI', 20, ([System.Drawing.FontStyle]::Bold), ([System.Drawing.GraphicsUnit]::Pixel)
    $fSub   = New-Object System.Drawing.Font 'Segoe UI', 14, ([System.Drawing.FontStyle]::Regular), ([System.Drawing.GraphicsUnit]::Pixel)
    $fLabel = New-Object System.Drawing.Font 'Segoe UI', 13, ([System.Drawing.FontStyle]::Bold), ([System.Drawing.GraphicsUnit]::Pixel)
    $fSmall = New-Object System.Drawing.Font 'Segoe UI', 11, ([System.Drawing.FontStyle]::Regular), ([System.Drawing.GraphicsUnit]::Pixel)
    $fCap   = New-Object System.Drawing.Font 'Consolas', 13, ([System.Drawing.FontStyle]::Regular), ([System.Drawing.GraphicsUnit]::Pixel)
    $fCapB  = New-Object System.Drawing.Font 'Consolas', 13, ([System.Drawing.FontStyle]::Bold), ([System.Drawing.GraphicsUnit]::Pixel)

    $ink   = New-Color 255 30 30 30
    $grey  = New-Color 255 120 120 120
    $redC  = New-Color 255 200 30 30
    $blueC = New-Color 255 30 70 200

    # ----- field floor: red half, blue half, tiles -----
    Add-FieldRect $g 0 0 72 144 (New-Color 255 253 242 242) $null
    Add-FieldRect $g 72 0 144 144 (New-Color 255 241 245 254) $null
    $gridPen = New-Object System.Drawing.Pen (New-Color 255 214 214 214), 1
    for ($i = 24; $i -lt 144; $i += 24) {
        $g.DrawLine($gridPen, (Get-FX $i), (Get-FY 0), (Get-FX $i), (Get-FY 144))
        $g.DrawLine($gridPen, (Get-FX 0), (Get-FY $i), (Get-FX 144), (Get-FY $i))
    }
    $midPen = New-Object System.Drawing.Pen (New-Color 255 150 150 150), 1.5
    $midPen.DashStyle = [System.Drawing.Drawing2D.DashStyle]::Dash
    $g.DrawLine($midPen, (Get-FX 72), (Get-FY 0), (Get-FX 72), (Get-FY 144))
    for ($i = 0; $i -le 144; $i += 24) {
        Add-CenteredText $g ([string]$i) (Get-FX $i) ((Get-FY 0) + 12) $fSmall $grey $false
        Add-CenteredText $g ([string]$i) ((Get-FX 0) - 16) (Get-FY $i) $fSmall $grey $false
    }
    Add-CenteredText $g 'x (in)' (Get-FX 72) ((Get-FY 0) + 27) $fSmall $grey $false
    Add-CenteredText $g 'red side' (Get-FX 36) (Get-FY 71) $fSmall (New-Color 255 205 150 150) $false
    Add-CenteredText $g 'blue side' (Get-FX 108) (Get-FY 71) $fSmall (New-Color 255 150 165 215) $false

    # ----- hive frame (approximate footprint) -----
    $hivePen = New-Object System.Drawing.Pen (New-Color 255 110 110 110), 1.5
    Add-FieldRect $g 47.3 52.5 72 91.5 (New-Color 255 244 214 214) $null
    Add-FieldRect $g 72 52.5 96.7 91.5 (New-Color 255 212 222 246) $null
    Add-FieldRect $g 47.3 52.5 96.7 91.5 $null $hivePen
    Add-CenteredText $g 'RED HIVE' (Get-FX 59.6) (Get-FY 78) $fSmall $redC $false
    Add-CenteredText $g 'BLUE HIVE' (Get-FX 84.4) (Get-FY 66) $fSmall $blueC $false

    # ----- loading zones, gardens, flowers -----
    $redPen = New-Object System.Drawing.Pen $redC, 3
    $bluePen = New-Object System.Drawing.Pen $blueC, 3
    Add-FieldRect $g 0 96.7 10.5 120.5 (New-Color 60 200 30 30) $redPen
    Add-FieldRect $g 133.5 23.5 144 47.3 (New-Color 60 30 70 200) $bluePen
    Add-CenteredText $g 'RED LOADING ZONE' (Get-FX 14) (Get-FY 93.5) $fSmall $redC $true
    Add-CenteredText $g 'BLUE LOADING ZONE' (Get-FX 130) (Get-FY 50.5) $fSmall $blueC $true

    Add-FieldRect $g 0 0 23 2 (New-Color 255 200 30 30) $null
    Add-FieldRect $g 121 142 144 144 (New-Color 255 30 70 200) $null
    $pollenBrush = New-Object System.Drawing.SolidBrush (New-Color 255 240 170 20)
    $pollenPen = New-Object System.Drawing.Pen (New-Color 255 150 100 0), 1
    for ($i = 0; $i -lt 4; $i++) {
        foreach ($c in @(@((1.5 + 2.9 * $i), 1.5), @((142.5 - 2.9 * $i), 142.5))) {
            $r = [single](1.4 * $S)
            $g.FillEllipse($pollenBrush, (Get-FX $c[0]) - $r, (Get-FY $c[1]) - $r, 2 * $r, 2 * $r)
            $g.DrawEllipse($pollenPen, (Get-FX $c[0]) - $r, (Get-FY $c[1]) - $r, 2 * $r, 2 * $r)
        }
    }
    Add-CenteredText $g 'RED GARDEN (4 POLLEN)' (Get-FX 19) ((Get-FY 0) - 24) $fSmall $redC $true
    Add-CenteredText $g 'BLUE GARDEN (4 POLLEN)' (Get-FX 125) ((Get-FY 144) + 24) $fSmall $blueC $true

    $flowerBrush = New-Object System.Drawing.SolidBrush (New-Color 255 250 205 90)
    $flowerPen = New-Object System.Drawing.Pen (New-Color 255 160 105 0), 2
    # centre of the pollen hole: 48 in along the wall from a corner, 2.4 in out from the wall
    foreach ($f in @(@(48.0, 141.6, 0, -7), @(96.0, 2.4, 0, 7), @(2.4, 48.0, 8, 5.5), @(141.6, 96.0, -8, -5.5))) {
        $r = [single](2.4 * $S)
        $g.FillEllipse($flowerBrush, (Get-FX $f[0]) - $r, (Get-FY $f[1]) - $r, 2 * $r, 2 * $r)
        $g.DrawEllipse($flowerPen, (Get-FX $f[0]) - $r, (Get-FY $f[1]) - $r, 2 * $r, 2 * $r)
        Add-CenteredText $g 'FLOWER' (Get-FX ($f[0] + $f[2])) (Get-FY ($f[1] + $f[3])) $fSmall (New-Color 255 140 90 0) $false
    }

    # ----- field wall -----
    $wallPen = New-Object System.Drawing.Pen $ink, 4
    $g.DrawRectangle($wallPen, (Get-FX 0), (Get-FY 144), [single](144 * $S), [single](144 * $S))

    # ----- alliance areas (where the drive teams stand) -----
    foreach ($side in @(@('RED ALLIANCE AREA (drive team)', 24, $redC), @('BLUE ALLIANCE AREA (drive team)', ($W - 22), $blueC))) {
        $state = $g.Save()
        $g.TranslateTransform([single]$side[1], (Get-FY 72))
        $g.RotateTransform(-90)
        Add-CenteredText $g $side[0] 0 0 $fLabel $side[2] $false
        $g.Restore($state)
    }

    # ----- the path -----
    if ($isRed) { $pathColor = New-Color 255 150 20 20 } else { $pathColor = New-Color 255 20 50 160 }
    $pathPen = New-Object System.Drawing.Pen $pathColor, 3
    $pathPen.LineJoin = [System.Drawing.Drawing2D.LineJoin]::Round
    $dotBrush = New-Object System.Drawing.SolidBrush $pathColor
    foreach ($names in $auto.Segments) {
        $seg = @(); foreach ($n in $names) { $seg += ,$poses["${p}_$n"] }
        $pts = Get-PathPoints $seg
        $g.DrawLines($pathPen, $pts)
        # direction arrow at the middle of longer segments
        $mid = [int]($pts.Length / 2)
        if ($pts.Length -eq 2) { $a = $pts[0]; $b = $pts[1] } else { $a = $pts[$mid - 1]; $b = $pts[$mid + 1] }
        $first = $pts[0]; $last = $pts[$pts.Length - 1]
        $len = [Math]::Sqrt([Math]::Pow($last.X - $first.X, 2) + [Math]::Pow($last.Y - $first.Y, 2))
        if ($len -gt 15 * $S) {
            $mx = ($pts[0].X + $pts[$pts.Length - 1].X) / 2; $my = ($pts[0].Y + $pts[$pts.Length - 1].Y) / 2
            if ($pts.Length -gt 2) { $mx = $pts[$mid].X; $my = $pts[$mid].Y }
            $dx = $b.X - $a.X; $dy = $b.Y - $a.Y; $d = [Math]::Sqrt($dx * $dx + $dy * $dy)
            if ($d -gt 0) {
                $ux = $dx / $d; $uy = $dy / $d
                $tri = @(
                    (New-Object System.Drawing.PointF ([single]($mx + $ux * 9)), ([single]($my + $uy * 9))),
                    (New-Object System.Drawing.PointF ([single]($mx - $ux * 6 - $uy * 6)), ([single]($my - $uy * 6 + $ux * 6))),
                    (New-Object System.Drawing.PointF ([single]($mx - $ux * 6 + $uy * 6)), ([single]($my - $uy * 6 - $ux * 6)))
                )
                $g.FillPolygon($dotBrush, $tri)
            }
        }
        $g.FillEllipse($dotBrush, $last.X - 4, $last.Y - 4, 8, 8)
    }

    # ----- robots: stops (dashed), end (orange), start (green) -----
    foreach ($stop in $auto.Stops) {
        Add-Robot $g $poses["${p}_$($stop.Pose)"] $null (New-Color 255 120 120 120) 1.5 $true
    }
    $start = $poses["${p}_START"]
    $end = $poses["${p}_$($auto.End)"]
    Add-Robot $g $end (New-Color 120 255 150 30) (New-Color 255 190 90 0) 2.5 $false
    Add-Robot $g $start (New-Color 130 60 190 90) (New-Color 255 20 120 50) 2.5 $false

    # ----- dimension from the nearest wall the start robot is NOT touching -----
    $fp = Get-Footprint $start
    $dimPen = New-Object System.Drawing.Pen $ink, 1.5
    $dimPen.DashStyle = [System.Drawing.Drawing2D.DashStyle]::Dot
    $gl = $fp.X0; $gr = 144 - $fp.X1; $gb = $fp.Y0; $gt = 144 - $fp.Y1
    if ([Math]::Min($gl, $gr) -gt 0.15) {
        if ($gl -le $gr) { $xa = 0; $xb = $fp.X0; $gap = $gl } else { $xa = $fp.X1; $xb = 144; $gap = $gr }
        $g.DrawLine($dimPen, (Get-FX $xa), (Get-FY $start.Y), (Get-FX $xb), (Get-FY $start.Y))
        if ($start.Y -lt 72) { $ty = (Get-FY $start.Y) - 11 } else { $ty = (Get-FY $start.Y) + 12 }   # text on the field side of the line
        Add-CenteredText $g ('{0:N1} in' -f $gap) (Get-FX (($xa + $xb) / 2)) $ty $fLabel $ink $true
    }
    if ([Math]::Min($gb, $gt) -gt 0.15) {
        if ($gb -le $gt) { $ya = 0; $yb = $fp.Y0; $gap = $gb } else { $ya = $fp.Y1; $yb = 144; $gap = $gt }
        if ($start.X -lt 72) { $tx = $start.X + 5.5 } else { $tx = $start.X - 5.5 }
        $g.DrawLine($dimPen, (Get-FX $start.X), (Get-FY $ya), (Get-FX $start.X), (Get-FY $yb))
        Add-CenteredText $g ('{0:N1} in' -f $gap) (Get-FX $tx) (Get-FY (($ya + $yb) / 2)) $fLabel $ink $true
    }

    # ----- labels -----
    foreach ($lab in $auto.Labels) {
        $a = Get-Anchor $isRed $lab.X $lab.Y
        Add-CenteredText $g $lab.Text (Get-FX $a[0]) (Get-FY $a[1]) $fLabel $lab.Color $true
    }

    # ----- title -----
    if ($isRed) { $tc = $redC } else { $tc = $blueC }
    $tb = New-Object System.Drawing.SolidBrush $tc
    $ib = New-Object System.Drawing.SolidBrush $ink
    $g.DrawString($auto.Title, $fTitle, $tb, [single]$ML, [single]14)
    $g.DrawString(('Driver Station OpMode: {0}     {1}' -f $auto.OpMode, $auto.Summary), $fSub, $ib, [single]$ML, [single]44)

    # ----- caption -----
    $fe = Get-Footprint $end
    $y0 = (Get-FY 0) + 44
    $lines = @(
        @($true,  ('START  centre ({0:N1}, {1:N1}) in, heading {2:N0} deg.  Robot covers x {3:N1} to {4:N1}, y {5:N1} to {6:N1}.' -f $start.X, $start.Y, $start.H, $fp.X0, $fp.X1, $fp.Y0, $fp.Y1)),
        @($false, ('       gap to each wall (in):  {0}   {1}   {2}   {3}' -f (Format-Gap 'x=0' $gl), (Format-Gap 'x=144' $gr), (Format-Gap 'y=0' $gb), (Format-Gap 'y=144' $gt))),
        @($false, ('       {0}' -f $auto.StartNote)),
        @($true,  ('END    centre ({0:N1}, {1:N1}) in, heading {2:N0} deg.  Partly inside the LOADING ZONE = PARK, off the wall = LEAVE.' -f $end.X, $end.Y, $end.H)),
        @($false, ('Green = start, orange = end, dashed = stops. Arrow / thick edge = FRONT of the robot (intake side).')),
        @($false, ('Pedro coordinates, inches; (0,0) = bottom-left of this picture; grid = 24 in tiles. Robot drawn {0} wide x {1} long.' -f $RobotWidth, $RobotLength))
    )
    for ($i = 0; $i -lt $lines.Count; $i++) {
        if ($lines[$i][0]) { $f = $fCapB } else { $f = $fCap }
        $g.DrawString($lines[$i][1], $f, $ib, [single]$ML, [single]($y0 + 19 * $i))
    }

    $out = Join-Path $OutDir ($auto.File + '.png')
    $bmp.Save($out, [System.Drawing.Imaging.ImageFormat]::Png)
    $g.Dispose(); $bmp.Dispose()
    return $out
}

$ink   = New-Color 255 30 30 30
$green = New-Color 255 20 120 50
$orange = New-Color 255 190 90 0

$tipSegments = @(
    @('START', 'POINT1'),
    @('POINT2_START', 'POINT2'),
    @('POINT2', 'POINT3_CONTROL1', 'POINT3'),
    @('POINT4_START', 'POINT4_CONTROL1', 'POINT4'),
    @('POINT4', 'POINT5'),
    @('POINT5', 'POINT6'),
    @('POINT6', 'POINT7'),
    @('POINT8_START', 'POINT8'),
    @('POINT8', 'POINT9')
)
$tipStops = @(@{ Pose = 'POINT1' }, @{ Pose = 'POINT2' }, @{ Pose = 'POINT4' }, @{ Pose = 'POINT6' })
# label positions are given for RED; blue turns them 180 degrees about the field centre
$tipLabels = @(
    @{ Text = 'START';                         X = 64;  Y = 18.5;  Color = $green },
    @{ Text = '1: shoot 4 preload';            X = 39;  Y = 26;    Color = $ink },
    @{ Text = '2: intake 4 from GARDEN';       X = 17;  Y = 34;    Color = $ink },
    @{ Text = '3';                             X = 34;  Y = 101;   Color = $ink },
    @{ Text = '4 and 8: shoot';                X = 76;  Y = 124;   Color = $ink },
    @{ Text = '5-8: FLOWER if no tip';         X = 23;  Y = 136.5; Color = $ink },
    @{ Text = '9: END - park';                 X = 30;  Y = 107;   Color = $orange }
)
$parkSegments = @(, @('START', 'CONTROL1', 'POINT1'))
$parkLabels = @(
    @{ Text = 'START';        X = 28; Y = 137; Color = $green },
    @{ Text = 'END - park';   X = 31; Y = 112; Color = $orange }
)

$autos = @(
    @{ File = 'red-alliance-2-tip'; Title = 'Red Alliance 2 Tip - where to place the robot'; OpMode = 'RedAlliance2Tip'; Red = $true; Prefix = 'RED_2TIP'
       Summary = 'Shoot 4, pick up 4, shoot 4. No tip: 4 from the flower, shoot. Park'; Segments = $tipSegments; Stops = $tipStops; End = 'POINT9'; Labels = $tipLabels
       StartNote = 'BACK of the robot on the wall, front facing the hive. 4 POLLEN loaded. Turret facing forward.' },
    @{ File = 'blue-alliance-2-tip'; Title = 'Blue Alliance 2 Tip - where to place the robot'; OpMode = 'BlueAlliance2Tip'; Red = $false; Prefix = 'BLUE_2TIP'
       Summary = 'Shoot 4, pick up 4, shoot 4. No tip: 4 from the flower, shoot. Park'; Segments = $tipSegments; Stops = $tipStops; End = 'POINT9'; Labels = $tipLabels
       StartNote = 'BACK of the robot on the wall, front facing the hive. 4 POLLEN loaded. Turret facing forward.' },
    @{ File = 'red-alliance-no-shoot-close'; Title = 'Red Alliance No Shoot Close - where to place the robot'; OpMode = 'RedAllianceNoShootClose'; Red = $true; Prefix = 'RED_NO_SHOOT_CLOSE'
       Summary = 'Park only'; Segments = $parkSegments; Stops = @(); End = 'POINT1'; Labels = $parkLabels
       StartNote = 'LEFT side of the robot on the wall. 4 POLLEN must still be touching the robot (G304).' },
    @{ File = 'blue-alliance-no-shoot-close'; Title = 'Blue Alliance No Shoot Close - where to place the robot'; OpMode = 'BlueAllianceNoShootClose'; Red = $false; Prefix = 'BLUE_NO_SHOOT_CLOSE'
       Summary = 'Park only'; Segments = $parkSegments; Stops = @(); End = 'POINT1'; Labels = $parkLabels
       StartNote = 'LEFT side of the robot on the wall. 4 POLLEN must still be touching the robot (G304).' }
)

New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
foreach ($auto in $autos) { New-AutoImage $auto }
