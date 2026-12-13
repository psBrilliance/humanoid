# tools/ — project upkeep

| Script | What |
|---|---|
| `backup.sh` | backs up the project so no single disk holds the only copy: pushes every git branch to the bare repo on the E: drive and only `main` to any other remote (GitHub), snapshots the Robot Lab database, and copies everything git doesn't hold (`private/`, prints, sim runs + videos + data, bench logs, slicer plates, vendor models) to `/mnt/e/Backups/humanoid`. Safe to rerun; never deletes from the backup |
| `privacy_check.py` | fails if anything personal would be published: e-mails, keys, passwords, MAC addresses, home-LAN IPs, plus your own list in `private/patterns.txt` (names, network names; never committed). Scans every file git would publish; `--push <range>` scans commits about to be pushed (their added lines, e-mails, messages). `./check` runs it |
| `git-hooks/pre-push` | runs the privacy check on every push except to `backup`, and refuses any push containing the private history (`private/history-root`). Turn on once per clone: `git config core.hooksPath tools/git-hooks` |

Run from anywhere: `~/humanoid/tools/backup.sh` (`HUMANOID_BACKUP=/other/dir` to change where). The backup holds private
things (Wi-Fi and SSH keys, the database): keep it private.
