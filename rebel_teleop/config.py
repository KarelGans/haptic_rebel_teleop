"""Pemuatan config.toml dan resolusi path deskripsi robot."""
from __future__ import annotations

import re
import tomllib
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = PROJECT_ROOT / "config.toml"


def load_config(path: str | Path | None = None) -> dict:
    path = Path(path) if path else DEFAULT_CONFIG
    # utf-8-sig: toleran BOM (mis. file disimpan dengan Notepad)
    cfg = tomllib.loads(path.read_bytes().decode("utf-8-sig"))
    cfg["_root"] = path.resolve().parent
    return cfg


def description_dir(cfg: dict) -> Path:
    return (cfg["_root"] / cfg["paths"]["description_dir"]).resolve()


def urdf_path(cfg: dict) -> Path:
    p = description_dir(cfg) / cfg["paths"]["urdf"]
    if not p.exists():
        raise FileNotFoundError(f"URDF tidak ditemukan: {p}")
    return p


_MESH_RE = re.compile(r"file://\$\(find igus_rebel_description\)/meshes/([^\"']+)")


def resolved_urdf(cfg: dict) -> Path:
    """Tulis salinan URDF dengan path mesh absolut (tanpa $(find ...)) untuk PyBullet."""
    ddir = description_dir(cfg)
    src = urdf_path(cfg)
    mesh_dir = cfg["paths"].get("mesh_dir", "meshes")

    def repl(m: re.Match) -> str:
        rel = m.group(1)
        preferred = ddir / mesh_dir / rel
        return (preferred if preferred.exists() else ddir / "meshes" / rel).as_posix()

    text = _MESH_RE.sub(repl, src.read_text(encoding="utf-8"))
    text = text.replace("$(find igus_rebel_description)", ddir.as_posix())
    out = cfg["_root"] / "generated" / f"{src.stem}_resolved.urdf"
    out.parent.mkdir(exist_ok=True)
    out.write_text(text, encoding="utf-8")
    return out
