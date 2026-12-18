"""F02 g7 en information parfaite (perf/oracle_run.py : carte, blessés et zone mortelle connus, radio infinie), commit
e9db78b. Hors de VSCode, sans blocage de la mise en veille. Attend que la série du dossier parent ait lancé sa dernière
partie et qu'il reste moins de 2 parties en cours (2 à la fois). Relancer ce script ne refait pas une partie terminée.
Avancement : avancement.txt ; sortie : console_*.txt."""
import os
import subprocess
import time

OUT = os.path.dirname(os.path.abspath(__file__))
PARENT = os.path.dirname(OUT)
ROOT = os.path.dirname(os.path.dirname(PARENT))
PY = os.path.join(ROOT, ".venv312", "Scripts", "python.exe")
TAG = "F02_oracle_s7"


def log(msg):
    with open(os.path.join(OUT, "avancement.txt"), "a", encoding="utf-8") as f:
        f.write(time.strftime("%d/%m %H:%M ") + msg + "\n")


def running() -> int:
    """Parties en cours sur la machine (lanceur du venv + interpréteur : 2 processus par partie)."""
    r = subprocess.run(["powershell", "-NoProfile", "-Command",
                        "@(Get-CimInstance Win32_Process -Filter \"name='python.exe'\" | Where-Object { $_.CommandLine "
                        "-match 'record_debug.py|oracle_run.py' }).Count"],
                       capture_output=True, text=True, creationflags=subprocess.CREATE_NO_WINDOW)
    try:
        return int(r.stdout.strip() or 0) // 2
    except ValueError:
        return 0


def parent_last_started() -> bool:
    p = os.path.join(PARENT, "avancement.txt")
    return os.path.exists(p) and "F03_toutes_zones_s7 : début" in open(p, encoding="utf-8").read()


console = os.path.join(OUT, f"console_{TAG}.txt")
if os.path.exists(console) and "\nDONE " in open(console, errors="replace").read():
    log(f"{TAG} : déjà terminée")
    raise SystemExit
log("en attente d'une place")
while not parent_last_started() or running() >= 2:
    time.sleep(60)
cmd = [PY, "-u", "perf/oracle_run.py", "--map", "MapFinal_2025_26_02", "--seed", "7", "--tag", TAG,
       "--out", os.path.relpath(OUT, ROOT), "--zones", "KILL_ZONE", "NO_GPS_ZONE", "--comm-range", "0",
       "--steps", "0", "--idle", "200", "--every", "4", "--bb"]
log(f"{TAG} : début")
with open(console, "w") as f:
    f.write(" ".join(cmd) + "\n")
    f.flush()
    r = subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT, creationflags=subprocess.CREATE_NO_WINDOW)
log(f"{TAG} : fin, code {r.returncode}")
