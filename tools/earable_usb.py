#!/usr/bin/env python3
"""Control one or more OpenEarables over USB serial (needs: pip install pyserial).

  earable_usb.py list
  earable_usb.py cmd "status"                      send one command to every connected device
  earable_usb.py run --rate 100000 --play cw_30k_100000.wav --seconds 22
        start recording on all devices, wait --pre seconds, start playback, wait, stop.
        Every serial line (including the synchronisation records) is saved per device in
        a new folder sessions/<timestamp>/.

Stop recording before unplugging a device, otherwise the WAV file on its SD card is empty.
"""
import argparse, os, sys, threading, time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing: run  python3 -m pip install pyserial")

VID, PID = 0x2341, 0x805A   # Arduino Nano 33 BLE / OpenEarable, application mode


def find_ports():
    return sorted(p.device for p in list_ports.comports() if p.vid == VID and p.pid == PID)


class Device:
    def __init__(self, port, log_path=None):
        self.port = port
        self.ser = serial.Serial(port, 115200, timeout=0.2)
        self.lines = []
        self.lock = threading.Lock()
        self.log = open(log_path, "w") if log_path else None
        self.alive = True
        self.t0 = time.time()
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while self.alive:
            try:
                buf += self.ser.read(4096)
            except Exception as e:  # unplugged
                self._add(f"!! port error: {e}")
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._add(raw.decode(errors="replace").rstrip())

    def _add(self, text):
        with self.lock:
            self.lines.append(text)
        if self.log:
            self.log.write(f"{time.time():.6f} {text}\n")
            self.log.flush()

    def send(self, cmd, wait=1.5, expect=("OK", "ERR", "STATUS")):
        with self.lock:
            start = len(self.lines)
        if self.log:
            self.log.write(f"{time.time():.6f} > {cmd}\n")
        self.ser.write((cmd + "\n").encode())
        end = time.time() + wait
        while time.time() < end:
            with self.lock:
                new = self.lines[start:]
            for l in new:
                if l.startswith(expect):
                    return l
            time.sleep(0.01)
        return None

    def count(self, prefix):
        with self.lock:
            return sum(1 for l in self.lines if l.startswith(prefix))

    def find(self, text):
        with self.lock:
            return [l for l in self.lines if text in l]

    def close(self):
        self.alive = False
        time.sleep(0.3)
        self.ser.close()
        if self.log:
            self.log.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="action", required=True)
    sub.add_parser("list")
    c = sub.add_parser("cmd"); c.add_argument("command")
    r = sub.add_parser("run")
    r.add_argument("--rate", type=int, default=100000)
    r.add_argument("--gain", type=int, default=40, help="0..80 = -20..+20 dB (default 40 = 0 dB)")
    r.add_argument("--play", default=None, help="WAV file on the SD card to play")
    r.add_argument("--play-on", default="all", help="'all', 'none' or a device index (0, 1, ...)")
    r.add_argument("--pre", type=float, default=1.5, help="seconds of recording before playback starts")
    r.add_argument("--seconds", type=float, default=10.0, help="seconds to record after playback starts")
    r.add_argument("--out", default="sessions")
    args = ap.parse_args()

    ports = find_ports()
    if args.action == "list":
        print("\n".join(ports) if ports else "no OpenEarable found")
        return
    if not ports:
        sys.exit("no OpenEarable found on USB")

    if args.action == "cmd":
        for p in ports:
            d = Device(p)
            print(p, "->", d.send(args.command))
            d.close()
        return

    folder = os.path.join(args.out, time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(folder, exist_ok=True)
    devs = [Device(p, os.path.join(folder, f"dev{i}.log")) for i, p in enumerate(ports)]
    time.sleep(0.3)
    try:
        for i, d in enumerate(devs):
            print(f"dev{i} {d.port}: {d.send('status')}")
            d.send(f"time {int(time.time() * 1000)}")
            print(f"dev{i}: {d.send('sync on')}")
        for i, d in enumerate(devs):
            print(f"dev{i}: {d.send(f'rec {args.rate} {args.gain}', wait=6)}")
        time.sleep(args.pre)
        if args.play and args.play_on != "none":
            for i, d in enumerate(devs):
                if args.play_on in ("all", str(i)):
                    print(f"dev{i}: {d.send('play ' + args.play, wait=6)}")
        time.sleep(args.seconds)
        for i, d in enumerate(devs):
            print(f"dev{i}: {d.send('stop', wait=6)}")
        time.sleep(0.5)
        for i, d in enumerate(devs):
            names = [l.split("name: ")[-1] for l in d.find("WavRecorder: Constructor")]
            print(f"dev{i}: {d.send('status')}")
            print(f"dev{i}: file {names[-1] if names else '?'}; sync records {d.count('Y ')}")
    finally:
        for d in devs:
            d.close()
    print("log folder:", folder)


if __name__ == "__main__":
    main()
