"""ターミナルの出力を PNG にする(マニュアルの写真用)。実際にコマンドを実行して、その出力を描く。IPv4 は x.x.x.x に伏せる。
python3 render_terminal_shots.py <outdir> <repo>"""
import os, re, sys, subprocess, pathlib, glob
os.environ.setdefault("SDL_VIDEODRIVER", "dummy"); os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
import pygame
OUT = pathlib.Path(sys.argv[1]); REPO = sys.argv[2]; OUT.mkdir(parents=True, exist_ok=True)
HOME = os.path.expanduser("~")
logs = sorted(glob.glob(os.path.join(HOME, "ntc_logs", "rxlog_*.csv")))
latest = logs[-1] if logs else os.path.join(HOME, "ntc_logs", "rxlog_NONE.csv")
JOBS = [
    ("t01_git_log", f"cd {REPO} && git log --stat -n 2 --format='%h %s' | head -n 14"),
    ("t02_ls_logs", f"ls -lt {HOME}/ntc_logs | head"),
    ("t03_grep_start_note", f"grep -E 'START|NOTE|STOP' {latest} | head -n 14"),
    ("t04_gui_log_tail", f"tail -n 20 {HOME}/ntc_gui.log | cut -c1-110"),
]
pygame.init()
fp = next((p for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",) if os.path.exists(p)), None)
font = pygame.font.Font(fp, 18)
for name, cmd in JOBS:
    r = subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=20)
    shown = cmd.replace(HOME, "~")
    body = (r.stdout + r.stderr).replace(HOME, "~")
    body = re.sub(r"\b\d{1,3}(\.\d{1,3}){3}\b", "x.x.x.x", body)
    lines = ["$ " + shown[:110]] + body.rstrip("\n").split("\n")
    lines = [l[:130] for l in lines][:30]
    w = max(font.size(l)[0] for l in lines) + 32; h = len(lines) * 24 + 28
    surf = pygame.Surface((max(w, 640), h)); surf.fill((24, 26, 32))
    for i, l in enumerate(lines):
        surf.blit(font.render(l, True, (120, 220, 140) if i == 0 else (214, 220, 228)), (16, 14 + i * 24))
    pygame.image.save(surf, str(OUT / f"{name}.png")); print("saved", name)
