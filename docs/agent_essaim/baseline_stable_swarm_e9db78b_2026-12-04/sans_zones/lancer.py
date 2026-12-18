"""Finales 2025-26 SANS zone (commit e9db78b), mêmes graines que les parties avec zone, pour comparer aux colonnes
« sans zones » du challenge. Hors de VSCode, sans blocage de la mise en veille. 2 parties au plus sur la machine : attend
une place. Relancer ce script ne refait pas une partie terminée. Avancement : avancement.txt ; sortie : console_*.txt."""
import os
import subprocess
import time

OUT = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(OUT)))
PY = os.path.join(ROOT, ".venv312", "Scripts", "python.exe")
JOBS = [("F01_sans_zones_s11", "MapFinal_2025_26_01", 11),
        ("F02_sans_zones_s7", "MapFinal_2025_26_02", 7),
        ("F03_sans_zones_s7", "MapFinal_2025_26_03", 7)]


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
        return 99


def done(tag) -> bool:
    p = os.path.join(OUT, f"console_{tag}.txt")
    return os.path.exists(p) and "\nDONE " in open(p, errors="replace").read()


procs = []
log("en attente d'une place")
for tag, m, seed in JOBS:
    if done(tag):
        log(f"{tag} : déjà terminée")
        continue
    while running() >= 2:
        time.sleep(60)
        for t, p in procs[:]:
            if p.poll() is not None:
                log(f"{t} : fin, code {p.returncode}")
                procs.remove((t, p))
    cmd = [PY, "-u", "perf/record_debug.py", "--map", m, "--seed", str(seed), "--tag", tag,
           "--out", os.path.relpath(OUT, ROOT), "--steps", "0", "--idle", "200", "--every", "4", "--bb"]
    f = open(os.path.join(OUT, f"console_{tag}.txt"), "w")
    f.write(" ".join(cmd) + "\n")
    f.flush()
    procs.append((tag, subprocess.Popen(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT,
                                        creationflags=subprocess.CREATE_NO_WINDOW)))
    log(f"{tag} : début")
    time.sleep(20)                                      # le temps que la partie apparaisse dans la liste des processus
for t, p in procs:
    p.wait()
    log(f"{t} : fin, code {p.returncode}")
log("série terminée")
