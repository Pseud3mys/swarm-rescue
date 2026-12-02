"""Écriture des vidéos de debug et des replays (record_debug.py, replay_bb.py)."""
from __future__ import annotations


class FfmpegWriter:
    """Vidéo H.264 par ffmpeg (processus à part, la simulation n'attend pas l'encodage) : ~40 fois plus légère que le MJPG.
    MP4 fragmenté : lisible pendant l'enregistrement, et jusqu'au dernier fragment si la partie est coupée."""

    def __init__(self, exe, path, size, fps=30):
        import subprocess
        self.p = subprocess.Popen(
            [exe, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{size[0]}x{size[1]}", "-r", str(fps),
             "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p", "-g", "30",
             "-threads", "2", "-movflags", "+frag_keyframe+empty_moov+default_base_moof", "-flush_packets", "1", path],
            stdin=subprocess.PIPE)

    def write(self, frame) -> None:
        self.p.stdin.write(frame.tobytes())

    def release(self) -> None:
        self.p.stdin.close()
        self.p.wait()


def open_video(stem, size, fps=30):
    """H.264 (.mp4) si ffmpeg est installé, sinon MJPG (.avi). `stem` : chemin sans extension. Les dimensions doivent être
    paires pour le H.264 (cf. even)."""
    import shutil
    import cv2
    exe = shutil.which("ffmpeg")
    if exe and size[0] % 2 == 0 and size[1] % 2 == 0:
        return FfmpegWriter(exe, stem + ".mp4", size, fps)
    return cv2.VideoWriter(stem + ".avi", cv2.VideoWriter_fourcc(*"MJPG"), fps, size)


def even(frame):
    """Image à dimensions paires (une ligne / colonne retirée au besoin) : exigé par le H.264."""
    return frame[:frame.shape[0] // 2 * 2, :frame.shape[1] // 2 * 2]
