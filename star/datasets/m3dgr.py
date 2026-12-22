"""M3DGR, the corridor sequences (a ground robot with a Livox Mid-360): download, conversion, file
locations and calibration. What was verified about the data: datasets/m3dgr/README.md."""
from __future__ import annotations

import http.cookiejar
import subprocess
import urllib.parse
import urllib.request
from pathlib import Path

import numpy as np
import yaml

from ..data import fetch
from ..paths import REPO_ROOT, data_root

MANIFEST = REPO_ROOT / "datasets" / "m3dgr" / "manifest.yaml"
BOARD_POSES = REPO_ROOT / "datasets" / "m3dgr" / "board_poses.yaml"
USER_AGENT = "Mozilla/5.0 (X11; Linux x86_64; rv:140.0) Gecko/20100101 Firefox/140.0"   # OneDrive answers 403 to a short one


def manifest() -> dict:
    return yaml.safe_load(MANIFEST.read_text())


def sequences() -> list[str]:
    return list(manifest()["sequences"])


def root() -> Path:
    return data_root() / "m3dgr"


def raw_bag(seq: str) -> Path:
    """The bag as downloaded, with the cameras."""
    return root() / "raw" / f"{seq}.bag"


def gt_path(seq: str) -> Path:
    return root() / "raw" / f"GT{seq}.txt"


def bag_path(seq: str) -> Path:
    """The converted bag: Mid-360 and its IMU only."""
    return root() / "bags" / f"{seq}.bag"


def find_bag(seq: str) -> Path:
    if not bag_path(seq).exists():
        raise FileNotFoundError(f"no bag for {seq}; run `star fetch m3dgr --seq {seq}`")
    return bag_path(seq)


def repo() -> Path:
    """Clone of the dataset's repository (official script); see fetch_repo."""
    return root() / "M3DGR"


def imu_T_camera() -> np.ndarray:
    """Pose of the colour camera (optical frame) in the frame of our poses, the Mid-360's IMU."""
    T = np.eye(4)
    for name in ("camera_to_mid360", "mid360_to_imu"):
        e = manifest()["extrinsics"][name]
        step = np.eye(4)
        step[:3, :3] = np.reshape(e["R"], (3, 3))
        step[:3, 3] = e["T"]
        T = step @ T
    return T


def fetch_repo() -> Path:
    """Only the files at the top (the baselines in the repository are large)."""
    m = manifest()["repo"]
    dst = repo()
    if not (dst / ".git").exists():
        dst.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["git", "clone", "-q", "--filter=blob:none", "--no-checkout", m["url"], str(dst)], check=True)
        # not `clone --sparse`: git 2.25 fails there
        subprocess.run(["git", "-C", str(dst), "sparse-checkout", "init"], check=True)
    subprocess.run(["git", "-C", str(dst), "checkout", "-q", m["commit"]], check=True)
    return dst


def resolve_share(share: str) -> tuple[str, dict[str, str]]:
    """Download address of a public OneDrive share link, and the headers it needs.

    Opening the link gives an anonymous session cookie and redirects to a page whose address names
    the file (`spopath`); the page's own download button then uses the address built here."""
    if share.startswith("file://"):
        return share, {}
    jar = http.cookiejar.CookieJar()
    opener = urllib.request.build_opener(urllib.request.HTTPCookieProcessor(jar))
    opener.addheaders = [("User-Agent", USER_AGENT)]
    for _ in range(2):   # the first visit only sets the cookie
        with opener.open(share, timeout=60) as r:
            page = r.geturl()
    path = urllib.parse.parse_qs(urllib.parse.urlsplit(page).query).get("spopath")
    if not path:
        raise IOError(f"{share} did not lead to a file page (got {page})")
    url = manifest()["onedrive"]["download"].format(path=urllib.parse.quote(path[0], safe=""))
    request = urllib.request.Request(url)
    jar.add_cookie_header(request)
    return url, {"User-Agent": USER_AGENT, "Cookie": request.get_header("Cookie", "")}


def fetch_sequence(seq: str) -> None:
    """Download the bag and the truth of `seq` and check size and sha256."""
    info = manifest()["sequences"][seq]
    for key, out in (("gt", gt_path(seq)), ("bag", raw_bag(seq))):
        if out.exists():
            print(f"{out} exists, skipping")
            continue
        out.parent.mkdir(parents=True, exist_ok=True)
        f = info[key]
        print(f"fetching {out.name} -> {out}")
        url, headers = resolve_share(f["share"])
        fetch.fetch_full(url, out, f["size"], f["sha256"], headers=headers)


def convert_sequence(seq: str) -> None:
    """Keep the Mid-360 and its IMU, under the topic names our configurations use. The messages are
    not changed (the acceleration stays in g)."""
    from ..convert.bag import Options, rewrite

    out = bag_path(seq)
    if out.exists():
        print(f"{out} exists, skipping")
        return
    out.parent.mkdir(parents=True, exist_ok=True)
    topics = manifest()["topics"]
    counts = rewrite(raw_bag(seq), out, Options(include_topics=list(topics), rename=topics))
    print(f"{out}: " + ", ".join(f"{n} {t}" for t, n in sorted(counts.items())))
