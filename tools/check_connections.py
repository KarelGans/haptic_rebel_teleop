"""Deteksi koneksi Touch (USB) dan robot ReBeL (Ethernet/CRI). Tidak menggerakkan apa pun.

    python tools/check_connections.py
"""
import ipaddress
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rebel_teleop.config import load_config  # noqa: E402

OK, WARN, FAIL = "[ OK ]", "[WARN]", "[FAIL]"


def ps(cmd: str) -> str:
    r = subprocess.run(["powershell", "-NoProfile", "-Command", cmd], capture_output=True, text=True, timeout=30)
    return r.stdout.strip()


def check_touch(cfg) -> bool:
    print("== 3D Systems Touch ==")
    usb = ps("Get-PnpDevice -PresentOnly | ? InstanceId -match 'VID_2988' | % { $_.FriendlyName + '|' + $_.Status }")
    if not usb:
        print(f"{FAIL} Tidak ada device 3D Systems di USB. Colok kabel USB Touch.")
        return False
    print(f"{OK} USB: {usb}")
    gtdd = os.environ.get("GTDD_HOME", r"C:\Users\Public\Documents\3DSystems")
    conf = Path(gtdd) / "Default Device.config"
    if conf.exists():
        serial = next((l.split("=", 1)[1].strip() for l in conf.read_text(errors="ignore").splitlines()
                       if l.startswith("DeviceSerialNumber=")), "")
        print(f"{OK if serial else WARN} Config: {conf}  (serial: {serial or 'KOSONG -> belum di-pair di Touch Setup'})")
    else:
        print(f"{FAIL} {conf} tidak ada -> jalankan Touch_Setup.exe, Apply")
    if ps("Get-Process Touch_Setup,Touch_Diagnostic -ErrorAction SilentlyContinue"):
        print(f"{WARN} Touch Setup/Diagnostic sedang terbuka -> tutup dulu (device hanya bisa dipakai 1 program)")
    try:
        from rebel_teleop.haptic_device import TouchDevice
        dev = TouchDevice(cfg["haptics"]["device_name"]).start()
        s = dev.read()
        print(f"{OK} OpenHaptics OK: {dev.info.get('model')} serial={dev.info.get('serial')} "
              f"pos={s.position.round(1).tolist()} mm")
        dev.stop()
        return True
    except Exception as e:
        print(f"{FAIL} OpenHaptics: {e}")
        return False


def check_robot(cfg) -> bool:
    c = cfg["cri"]
    ip = c["ip"]
    print(f"\n== Robot igus ReBeL ({ip}:{c['port']}) ==")
    eth = ps("Get-NetAdapter -Physical | ? { $_.MediaType -eq '802.3' } | % { $_.Name + '|' + $_.Status + '|' + $_.LinkSpeed }")
    for line in eth.splitlines():
        name, status, speed = (line.split("|") + ["", ""])[:3]
        print(f"{OK if status == 'Up' else FAIL} Ethernet '{name}': {status} {speed}")
    target_net = ipaddress.ip_network(f"{ip}/24", strict=False)
    addrs = ps("Get-NetIPAddress -AddressFamily IPv4 | % { $_.InterfaceAlias + '|' + $_.IPAddress }").splitlines()
    same = [a for a in addrs if "|" in a and ipaddress.ip_address(a.split("|")[1]) in target_net]
    if same:
        print(f"{OK} IP laptop di subnet robot: {same}")
    else:
        print(f"{FAIL} Tidak ada IP laptop di {target_net}. Set Ethernet ke mis. "
              f"{target_net.network_address + 10}/24")
    try:
        t0 = time.time()
        s = socket.create_connection((ip, c["port"]), timeout=2.0)
        print(f"{OK} TCP {ip}:{c['port']} terbuka ({(time.time() - t0) * 1000:.0f} ms)")
    except OSError as e:
        print(f"{FAIL} TCP {ip}:{c['port']}: {e}")
        return False
    s.settimeout(2.0)
    buf = b""
    try:
        t0 = time.time()
        while b"CRIEND" not in buf and time.time() - t0 < 2.0:
            buf += s.recv(4096)
    except OSError:
        pass
    s.close()
    if b"STATUS" in buf:
        print(f"{OK} Robot mengirim STATUS CRI: {buf[:120].decode(errors='replace')}...")
        return True
    print(f"{WARN} Port terbuka tapi belum ada STATUS CRI (data: {buf[:80]!r})")
    return False


def main():
    cfg = load_config()
    t = check_touch(cfg)
    r = check_robot(cfg)
    print(f"\nRingkasan: Touch {'SIAP' if t else 'BELUM'} | Robot {'SIAP' if r else 'BELUM'}")


if __name__ == "__main__":
    main()
