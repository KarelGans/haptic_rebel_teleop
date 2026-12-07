# Teleoperasi igus ReBeL 2 dengan 3D Systems Touch

Stylus Touch (OpenHaptics) → target TCP → IK (dari `igus_rebel2.urdf`) → perintah sendi
→ **simulasi** (PyBullet) atau **robot asli** via protokol CRI igus (TCP 3920),
dengan umpan-balik gaya ke stylus. Python murni di Windows, tanpa ROS2.

```
TEEP_Projects/
├─ igus_rebel_description/      deskripsi robot (URDF/xacro/mesh) — tidak diubah
├─ OpenHaptics_Developer_Edition_v3.5.0/ , Touch_Device_Driver_2023.10.11.exe   (sudah terpasang)
└─ haptic_rebel_teleop/
   ├─ config.toml               SEMUA parameter (IP, skala, mapping, batas, gaya)
   ├─ run_teleop.py             program utama
   ├─ rebel_teleop/
   │   ├─ haptic_device.py      wrapper ctypes HDAPI (servo 1 kHz) + MockHaptic
   │   ├─ kinematics.py         FK / Jacobian / IK dari URDF
   │   ├─ cri_client.py         klien CRI (ALIVEJOG, CMD, parsing STATUS)
   │   ├─ robot_backends.py     SimRobot (PyBullet) & CriRobot (robot asli)
   │   └─ teleop.py             clutch, mapping, batas kerja, gaya, pengaman
   ├─ tools/
   │   ├─ check_setup.py        cek semua prasyarat
   │   ├─ test_haptic.py        uji Touch (posisi, tombol, gaya pegas)
   │   ├─ test_kinematics.py    validasi FK/IK
   │   ├─ test_robot_connection.py  uji CRI, verifikasi arah sendi, kalibrasi jog
   │   └─ view_sim.py           model ReBeL 2 di PyBullet + slider
   └─ generated/                URDF dengan path mesh absolut (dibuat otomatis)
```

## 1. Status instalasi di PC ini

| Komponen | Status |
|---|---|
| Touch Device Driver (`C:\Program Files\3D Systems\Touch Device Drivers`) | terpasang |
| OpenHaptics 3.5 (`OH_SDK_BASE=C:\OpenHaptics\Developer\3.5.0`), `hd.dll` di System32 | terpasang |
| Python 3.13 64-bit, numpy, pybullet | terpasang |

Di PC lain: pasang `Touch_Device_Driver_2023.10.11.exe`, lalu `OpenHaptics_Developer_Edition_v3.5.0.exe`,
lalu `pip install -r requirements.txt`. Cek dengan:

```powershell
cd TEEP_Projects\haptic_rebel_teleop
python tools\check_setup.py
```

## 2. Menyiapkan Touch

1. Colok USB Touch, buka **Touch Setup** (dari menu Start / folder driver), pastikan device muncul
   sebagai *Default Device*, lalu lakukan kalibrasi (masukkan stylus ke inkwell).
2. Uji: `python tools\test_haptic.py` — gerakkan stylus, angka posisi harus berubah;
   tahan **tombol 2** → terasa pegas lembut.

## 3. Uji di simulasi dulu

```powershell
python tools\view_sim.py                        # lihat model + slider sendi
python run_teleop.py --backend sim --gui        # Touch mengendalikan robot simulasi
python run_teleop.py --backend sim --gui --mock-haptic   # tanpa Touch
```

**Cara pakai:** tahan **tombol 1** (depan) = clutch/deadman. Selama ditahan, gerakan stylus
diteruskan (relatif, ×`scale`). Lepas = robot berhenti; pindahkan stylus lalu tekan lagi untuk
"menggeser" ruang kerja (indexing). Saat target melewati batas kerja/jangkauan/kecepatan,
stylus terasa ditarik balik.

Sesuaikan `device_to_robot` di `config.toml` dengan posisi berdiri operator terhadap robot.

## 4. Robot asli (igus ReBeL 2, controller iRC)

1. Jaringan: robot default `192.168.3.11`. Set IP statis PC mis. `192.168.3.10 / 255.255.255.0`.
   `ping 192.168.3.11`. Tutup iRC/CPRog di PC lain yang terhubung ke robot.
2. Baca status tanpa gerak:
   ```powershell
   python tools\test_robot_connection.py --raw
   ```
   Pastikan `POSJOINTCURRENT` terbaca. Gerakkan robot dengan pendant/iRC sedikit per sendi dan cek
   tanda/arah cocok dengan model; bila terbalik ubah `cri.joint_sign` / `cri.joint_offset_deg`.
3. Kalibrasi kecepatan jog (robot bergerak kecil!):
   ```powershell
   python tools\test_robot_connection.py --jog-test 6 10 1.0 --i-am-sure
   ```
   Isi hasilnya ke `cri.jog_deg_s_at_100pct`.
4. Dry-run (koneksi + perhitungan, robot **tidak** bergerak, jog dikirim 0):
   ```powershell
   python run_teleop.py --backend real
   ```
5. Gerak sungguhan:
   ```powershell
   python run_teleop.py --backend real --enable-motion
   ```

### Pengaman yang ada
- Deadman: tanpa tombol clutch, jog = 0. Data haptic basi (>0,1 s) atau status robot basi (>0,5 s) → stop.
- Robot asli **tidak** pernah digerakkan otomatis ke pose home; teleop selalu mulai dari posisi terukur.
- Batas sendi (factsheet −2°), kotak kerja + bola jangkauan TCP, batas kecepatan sendi 20°/s, jog maks 40 %.
- Selisih perintah vs terukur > 15° → stop & perlu tekan ulang clutch.
- ALIVEJOG 20 Hz: bila program mati, watchdog controller menghentikan robot.
- **Tetap** pegang E-stop. Atur `workspace_min/max` sesuai meja & rintangan sebelum `--enable-motion`.

## 5. Hal yang perlu diverifikasi pada hardware
- Kata kunci CRI (`ALIVEJOG`, `CMD Reset/Enable/MotionTypeJoint`, `POSJOINTCURRENT`) mengikuti
  dokumentasi CRI igus dan sudah diuji terhadap server tiruan, **belum** terhadap firmware Anda.
  Gunakan `--raw` untuk memastikannya.
- Arah/zero sendi CRI vs URDF (langkah 4.2) dan skala jog (langkah 4.3).
- TCP: default flange (`link6 + 42 mm`). Untuk gripper XEG-32 ubah `tcp_offset_xyz = [0,0,0.1012]`.

## 6. Troubleshooting
| Gejala | Solusi |
|---|---|
| `hdInitDevice ... 0x0302 Communication Error` | Touch belum dicolok / belum dikonfigurasi di Touch Setup |
| Stylus bergetar | turunkan `k_constraint`, naikkan `filter_tau_s`, atau naikkan `damping` sedikit |
| Robot terasa "berat"/tertinggal | wajar bila batas kecepatan tercapai; naikkan `max_joint_speed_deg_s` hati-hati atau turunkan `scale` |
| `Tidak menerima STATUS` | cek IP/kabel, firewall Windows (izinkan Python), koneksi lain ke robot |
| Arah gerak tidak intuitif | ubah `teleop.device_to_robot` |
