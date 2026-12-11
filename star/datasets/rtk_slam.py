"""RTK-SLAM dataset (rtk-slam-dataset.github.io): download and file locations."""
from __future__ import annotations

import subprocess
from pathlib import Path

import yaml

from ..data import fetch
from ..paths import REPO_ROOT, data_root

MANIFEST = REPO_ROOT / "datasets" / "rtk_slam" / "manifest.yaml"


def manifest() -> dict:
    return yaml.safe_load(MANIFEST.read_text())


def sequences() -> list[str]:
    return list(manifest()["sequences"])


def root() -> Path:
    return data_root() / "rtk_slam"


def bag_path(seq: str, slim: bool = True) -> Path:
    return root() / "bags" / (f"{seq}.slim.bag" if slim else f"{seq}.bag")


def clip_path(clip: str) -> Path:
    return root() / "clips" / f"{clip}.bag"


def clip_seq(clip: str) -> str:
    return manifest()["clips"][clip]["seq"]


def find_bag(name: str) -> Path:
    """Bag for a sequence (full preferred over slim) or a clip name."""
    if name in manifest().get("clips", {}):
        p = clip_path(name)
        if p.exists():
            return p
        raise FileNotFoundError(f"clip {name} missing; run `star fetch rtk_slam --clip {name}`")
    for slim in (False, True):
        p = bag_path(name, slim)
        if p.exists():
            return p
    raise FileNotFoundError(f"no bag for {name}; run `star fetch rtk_slam --seq {name}`")


def eval_repo() -> Path:
    return root() / "rtk-slam-eval"


def ground_truth_csv(seq: str) -> Path:
    return eval_repo() / "ground_truth" / f"{seq}.csv"


def rtk_txt(seq: str) -> Path:
    return eval_repo() / "data" / seq / "rtk.txt"


def calib_yaml() -> Path:
    return eval_repo() / "calib" / "calib.yaml"


def fetch_eval_repo() -> Path:
    m = manifest()["eval_repo"]
    dst = eval_repo()
    if not (dst / ".git").exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["git", "clone", "-q", m["url"], str(dst)], check=True)
    subprocess.run(["git", "-C", str(dst), "checkout", "-q", m["commit"]], check=True)
    return dst


def fetch_sequence(seq: str, slim: bool = True, t_start=None, t_end=None, out: Path | None = None) -> Path:
    m = manifest()
    info = m["sequences"][seq]
    url = m["hf"]["url"].format(revision=m["hf"]["revision"], path=info["path"])
    out = out or bag_path(seq, slim)
    if out.exists():
        print(f"{out} exists, skipping")
        return out
    out.parent.mkdir(parents=True, exist_ok=True)
    print(f"fetching {seq} ({'slim' if slim else 'full'}) -> {out}")
    if slim:
        fetch.fetch_slim(url, out, info["size"], m["slim_topics"], t_start, t_end)
    else:
        fetch.fetch_full(url, out, info["size"], info["sha256"])
    return out


def fetch_clip(clip: str) -> Path:
    """Slim-fetch the first `duration` seconds of a sequence and keep only `topics`."""
    from ..convert.bag import Options, rewrite

    c = manifest()["clips"][clip]
    out = clip_path(clip)
    if out.exists():
        print(f"{out} exists, skipping")
        return out
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_name(out.stem + ".chunks.bag")
    if not tmp.exists():
        m = manifest()
        info = m["sequences"][c["seq"]]
        url = m["hf"]["url"].format(revision=m["hf"]["revision"], path=info["path"])
        print(f"fetching clip {clip}: {c['seq']} first {c['duration']} s")
        fetch.fetch_slim(url, tmp, info["size"], c["topics"], 0, c["duration"], relative=True)
    counts = rewrite(tmp, out, Options(include_topics=c["topics"], t_start=0, t_end=c["duration"],
                                       relative_time=True), overwrite=True)
    print(f"clip {out}: {counts} ({out.stat().st_size / 1e6:.0f} MB)")
    tmp.unlink()
    tmp.with_name(tmp.name + ".json").unlink(missing_ok=True)
    return out
