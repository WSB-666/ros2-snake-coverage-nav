#!/usr/bin/env python3
"""Camera-only MJPEG preview. No ROS, chassis control, or camera setting writes."""
import argparse
import io
import ipaddress
import json
from pathlib import Path
import threading
import time
import tkinter as tk
from tkinter import ttk
import urllib.request

from PIL import Image, ImageTk

STATE = Path(__file__).resolve().parent.parent / 'local_state/camera_setup_status.json'


def jpeg_frames(buffer):
    """Return complete JPEG frames and preserve a partial trailing frame."""
    frames = []
    while True:
        begin = buffer.find(b'\xff\xd8')
        if begin < 0:
            return frames, buffer[-1:]
        end = buffer.find(b'\xff\xd9', begin + 2)
        if end < 0:
            return frames, buffer[begin:] if len(buffer) < 4 * 1024 * 1024 else b''
        frames.append(buffer[begin:end + 2])
        buffer = buffer[end + 2:]


class Preview:
    def __init__(self, address):
        self.url = f'http://{address}:81/stream'
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.frame = None
        self.received = 0.0
        self.sequence = 0
        self.shown = -1
        self.count = 0
        self.started = None
        self.fps = 0.0
        self.status = '正在连接相机…'
        self.root = tk.Tk()
        self.root.title('MicroROS 相机实时预览')
        self.root.geometry('850x730+90+80')
        self.root.minsize(660, 550)
        panel = ttk.Frame(self.root, padding=12)
        panel.pack(fill='both', expand=True)
        ttk.Label(panel, text='小车相机实时画面', font=('Sans', 18, 'bold')).pack()
        ttk.Label(panel, text=self.url).pack(pady=(6, 10))
        self.view = tk.Label(panel, text='等待实时画面', background='#20252b', foreground='white')
        self.view.pack(fill='both', expand=True)
        self.info = tk.StringVar(value=self.status)
        ttk.Label(panel, textvariable=self.info).pack(pady=10)
        ttk.Label(panel, text='仅预览相机；遥控、导航与自动跟随保持关闭。').pack()
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        threading.Thread(target=self.read_stream, daemon=True).start()
        self.root.after(33, self.tick)

    def read_stream(self):
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        while not self.stop.is_set():
            try:
                with opener.open(self.url, timeout=3) as response:
                    buffer = b''
                    while not self.stop.is_set():
                        data = response.read1(4096)
                        if not data:
                            raise OSError('stream ended')
                        frames, buffer = jpeg_frames(buffer + data)
                        # Decode only the newest complete frame when packets arrive in a burst.
                        for encoded in frames[-1:]:
                            try:
                                image = Image.open(io.BytesIO(encoded)).convert('RGB')
                                image.load()
                            except (OSError, ValueError):
                                continue
                            now = time.monotonic()
                            with self.lock:
                                if self.started is None:
                                    self.started = now
                                self.count += len(frames)
                                elapsed = now - self.started
                                if elapsed >= 2:
                                    self.fps = self.count / elapsed
                                    self.started = now
                                    self.count = 0
                                self.frame = image
                                self.received = now
                                self.sequence += 1
                                self.status = f'已连接 · {image.width} × {image.height} · 接收 {self.fps:.1f} 帧/秒'
            except Exception as exc:
                with self.lock:
                    self.status = f'相机连接中断（{type(exc).__name__}），正在重连…'
                    self.started = None
                    self.count = 0
                self.stop.wait(2)

    def tick(self):
        if self.stop.is_set():
            return
        with self.lock:
            frame = self.frame
            sequence = self.sequence
            age = time.monotonic() - self.received
            status = self.status
        if frame is not None and age > 2:
            self.view.configure(image='', text='画面已中断，等待相机恢复')
            self.shown = -1
            self.info.set('未收到新画面，正在等待或重连相机…')
        else:
            self.info.set(status)
            if frame is not None and sequence != self.shown:
                width, height = max(320, self.view.winfo_width()), max(240, self.view.winfo_height())
                image = frame.copy()
                scale = min(width / image.width, height / image.height)
                image = image.resize((max(1, int(image.width * scale)),
                                      max(1, int(image.height * scale))), Image.Resampling.BILINEAR)
                self.photo = ImageTk.PhotoImage(image)
                self.view.configure(image=self.photo, text='')
                self.shown = sequence
        self.root.after(33, self.tick)

    def close(self):
        self.stop.set()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description='小车网络相机预览')
    parser.add_argument('--state', type=Path, default=STATE, help='相机连接状态 JSON 文件')
    args = parser.parse_args()
    state = json.loads(args.state.read_text())
    address = str(ipaddress.IPv4Address(state['camera_ip']))
    if not ipaddress.IPv4Address(address).is_private:
        raise ValueError('Expected a local camera address')
    Preview(address).root.mainloop()


if __name__ == '__main__':
    main()
