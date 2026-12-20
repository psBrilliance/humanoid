# Capture the Creality Print window to a PNG (called by printwatch.py from WSL).
# Tries PrintWindow first (works even if other windows cover it), falls back to a plain screen copy.
# Exit codes: 0 ok, 1 no Creality Print window, 2 window minimized.
param([Parameter(Mandatory = $true)][string]$Out)
Add-Type -AssemblyName System.Drawing
Add-Type @"
using System; using System.Runtime.InteropServices;
public class CPWin {
  [StructLayout(LayoutKind.Sequential)] public struct RECT { public int L, T, R, B; }
  [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr h, out RECT r);
  [DllImport("user32.dll")] public static extern bool IsIconic(IntPtr h);
  [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
  [DllImport("user32.dll")] public static extern bool PrintWindow(IntPtr h, IntPtr hdc, uint flags);
}
"@
[CPWin]::SetProcessDPIAware() | Out-Null
$p = Get-Process CrealityPrint -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowHandle -ne 0 } | Select-Object -First 1
if (-not $p) { "error: no Creality Print window"; exit 1 }
$h = $p.MainWindowHandle
if ([CPWin]::IsIconic($h)) { "error: Creality Print is minimized"; exit 2 }
$r = New-Object CPWin+RECT; [CPWin]::GetWindowRect($h, [ref]$r) | Out-Null
$w = $r.R - $r.L; $ht = $r.B - $r.T

function Mostly-Black($bmp) {
  $black = 0; $n = 0
  for ($x = 0; $x -lt $bmp.Width; $x += [Math]::Max(1, [int]($bmp.Width / 40))) {
    for ($y = 0; $y -lt $bmp.Height; $y += [Math]::Max(1, [int]($bmp.Height / 40))) {
      $c = $bmp.GetPixel($x, $y); $n++; if (($c.R + $c.G + $c.B) -lt 6) { $black++ }
    }
  }
  return ($black / [Math]::Max(1, $n)) -gt 0.85
}

$bmp = New-Object System.Drawing.Bitmap $w, $ht
$g = [System.Drawing.Graphics]::FromImage($bmp)
$hdc = $g.GetHdc(); $ok = [CPWin]::PrintWindow($h, $hdc, 2); $g.ReleaseHdc($hdc)   # 2 = PW_RENDERFULLCONTENT
$method = "printwindow"
if (-not $ok -or (Mostly-Black $bmp)) {
  $g.CopyFromScreen($r.L, $r.T, 0, 0, $bmp.Size); $method = "screen"
}
$bmp.Save($Out, [System.Drawing.Imaging.ImageFormat]::Png); $g.Dispose(); $bmp.Dispose()
"ok method=$method size=${w}x${ht} title=$($p.MainWindowTitle)"
