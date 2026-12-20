# Setup: from a bare PC to the humanoid's CAD

Two scripts. Together they take a Windows PC with nothing on it to the point where it can build every printed part
of the robot (and make new ones from a text description, `cad/SHOWCASE.md`). Everything lives inside WSL (Linux on
Windows), so the Windows side stays clean, and one command removes it all.

| Script | Runs on | Does |
|---|---|---|
| `setup-windows.ps1` | Windows (PowerShell) | turns on WSL (one restart the first time), installs Ubuntu 24.04, installs git and curl, clones the repo, then runs the Linux script |
| `setup-wsl.sh` | Ubuntu (WSL or a real Linux PC) | system libraries for the CAD engine, [uv](https://docs.astral.sh/uv/), the CAD environment (`cad/.venv`: Python 3.12 + CadQuery), RobStride's RS01 model (`cad/vendor/`, SHA-256 checked), a test part, and Claude Code (skip it with `--no-claude`) |

Both are safe to run again: every step checks before it changes anything, so a second run just updates.

## On Windows

You need Windows 10 (version 2004 or later) or Windows 11, about 5 GB free, and virtualization turned on in the
BIOS/UEFI (it usually is; WSL says so if it isn't).

1. Open **PowerShell as administrator** (Start menu, type *PowerShell*, right-click, *Run as administrator*).
2. Download the script and run it with the repo's URL:

   ```powershell
   irm https://raw.githubusercontent.com/<owner>/humanoid/main/tools/setup/setup-windows.ps1 -OutFile $env:TEMP\setup-humanoid.ps1
   powershell -ExecutionPolicy Bypass -File $env:TEMP\setup-humanoid.ps1 -RepoUrl https://github.com/<owner>/humanoid.git
   ```

3. **The first time**, it turns on WSL and asks for a restart. Restart, open PowerShell as administrator again, and
   run the same second line again.
4. It installs Ubuntu and asks you to pick a **Linux user name and password** (any you like; the password is for
   `sudo`). If it leaves you at a Linux `$` prompt, type `exit` and it carries on.
5. The rest runs by itself: about 10 to 20 minutes on a fresh PC, most of it downloads.

Options: `-Branch <name>` (default `main`), `-Folder <name>` (default `humanoid`, in your Linux home),
`-Distro <name>` (default `Ubuntu-24.04`), `-NoClaude` (skip Claude Code).

## On Linux (or WSL you set up yourself)

```bash
sudo apt-get install -y git
git clone https://github.com/<owner>/humanoid.git ~/humanoid
bash ~/humanoid/tools/setup/setup-wsl.sh          # or --no-claude
```

## Then

Open the Ubuntu app (or `wsl -d Ubuntu-24.04` in PowerShell), then:

```bash
cd ~/humanoid
./cad/run python -m humanoid_cad.showcase     # the text -> part examples, seconds each
./cad/run build leg                           # both legs -> prints/leg/left, prints/leg/right (STL, STEP, pictures)
./cad/run build --list                        # every target (hip, pelvis, rover, ...)
claude                                        # Claude Code: describe a part, watch it get built (logs in the first time)
```

The parts show up in File Explorer at `\\wsl.localhost\Ubuntu-24.04\home\<your Linux user>\humanoid\prints`: open
the STLs in any slicer from there. Each folder's README says the material and how to print each part.

**Not set up here:** the simulator (`sim/`: it needs an NVIDIA GPU and pins its own torch/CUDA), Robot Lab, and the
Jetson case's downloaded model (only `./cad/run build electronics` needs it; see `cad/src/humanoid_cad/bench/jetson_case.py`).

## Removing it

In PowerShell: `wsl --unregister Ubuntu-24.04` deletes the Ubuntu install and everything in it (the repo, the
environment, the built parts). WSL itself stays on (`wsl --uninstall` removes that too).
