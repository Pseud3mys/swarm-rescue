"""Les 4 parties (commit e9db78b), 2 par 2, hors de VSCode. Aucun blocage de la mise en veille : le PC peut dormir, les
parties reprennent au réveil. Relancer ce script (après un redémarrage) ne refait que les parties non terminées.
Avancement : avancement.txt ; sortie de chaque partie : console_*.txt."""
import concurrent.futures as cf
import os
import subprocess
import sys
import time

OUT = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(OUT))
ALL = ["NO_COM_ZONE", "NO_GPS_ZONE", "KILL_ZONE"]
JOBS = [("M02_toutes_zones_s7", "MapMedium02", ALL, 7),
        ("F01_sans_radio_s11", "MapFinal_2025_26_01", ["NO_COM_ZONE"], 11),
        ("F02_toutes_zones_s7", "MapFinal_2025_26_02", ALL, 7),
        ("F03_toutes_zones_s7", "MapFinal_2025_26_03", ALL, 7)]
PY = os.path.join(ROOT, ".venv312", "Scripts", "python.exe")


def log(msg):
    with open(os.path.join(OUT, "avancement.txt"), "a", encoding="utf-8") as f:
        f.write(time.strftime("%d/%m %H:%M ") + msg + "\n")


def run(job):
    tag, m, zones, seed = job
    console = os.path.join(OUT, f"console_{tag}.txt")
    if os.path.exists(console) and "\nDONE " in open(console, errors="replace").read():
        log(f"{tag} : déjà terminée")
        return
    cmd = [PY, "-u", "perf/record_debug.py", "--map", m, "--seed", str(seed), "--tag", tag,
           "--out", os.path.relpath(OUT, ROOT), "--steps", "0", "--idle", "200", "--every", "4", "--bb", "--zones", *zones]
    log(f"{tag} : début")
    with open(console, "w") as f:
        f.write(" ".join(cmd) + "\n")
        f.flush()
        r = subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT,
                           creationflags=subprocess.CREATE_NO_WINDOW)
    log(f"{tag} : fin, code {r.returncode}")


with cf.ThreadPoolExecutor(2) as ex:
    list(ex.map(run, JOBS))
log("série terminée")
