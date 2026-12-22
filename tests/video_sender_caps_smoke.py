"""Inspect actual receiver-side H264 dimensions for two requests from a fixed source."""
from pathlib import Path
import re
import shlex
import socket
import subprocess
import sys
import tempfile
import time


def exercise(launch, fixture, request, expected):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    receive_pipeline = [
        launch, "-v", "udpsrc", "address=127.0.0.1", f"port={port}",
        "caps=application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000",
        "!", "rtph264depay", "!", "h264parse", "!", "fakesink", "sync=false",
    ]
    pipeline = subprocess.check_output(
        [fixture, *map(str, request), str(port)], text=True
    ).strip()
    if f"bitrate={expected[3]} " not in pipeline:
        raise RuntimeError("Encoder did not receive the requested normalized bitrate")
    with tempfile.TemporaryDirectory() as directory:
        log = Path(directory) / "receiver.log"
        with log.open("w") as receiver_output:
            receiver = subprocess.Popen(receive_pipeline, stdout=receiver_output, stderr=subprocess.STDOUT)
            try:
                # A live source reaches PLAYING even before any UDP packets arrive.
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    if "New clock" in log.read_text():
                        break
                    if receiver.poll() is not None:
                        raise RuntimeError("GStreamer receiver exited before receiving packets")
                    time.sleep(0.02)
                else:
                    raise RuntimeError("GStreamer receiver did not start")
                subprocess.run(
                    [launch, "-q", *shlex.split(pipeline), "!", "fakesink", "sync=false"],
                    check=True, timeout=8,
                )
                lines = log.read_text().splitlines()
            finally:
                receiver.terminate()
                try:
                    receiver.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    receiver.kill()
                    receiver.wait()
    seen = []
    for line in lines:
        if "GstFakeSink" not in line or "video/x-h264" not in line:
            continue
        w = re.search(r"\bwidth=\(int\)(\d+)", line)
        h = re.search(r"\bheight=\(int\)(\d+)", line)
        fps = re.search(r"\bframerate=\(fraction\)(\d+)/1", line)
        if w and h and fps:
            seen.append(tuple(int(x[1]) for x in (w, h, fps)))
    if expected[:3] not in seen:
        raise RuntimeError(f"Expected receiver caps {expected[:3]}, got {seen or lines[-10:]}")
    print(f"H264 RTP loopback: receiver {expected[0]}x{expected[1]} at {expected[2]} fps; encoder target {expected[3]} kbps")


if __name__ == "__main__":
    launch_bin, fixture_bin = sys.argv[1:]
    exercise(launch_bin, fixture_bin, (641, 481, 29.7, 800), (640, 480, 30, 800))
    exercise(launch_bin, fixture_bin, (321, 241, 15, 350), (320, 240, 15, 350))
