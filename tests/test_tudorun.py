"""The TudoRun download and conversion, against a local copy laid out like the Hugging Face repo."""
import pytest
import yaml

from test_convert import read_raw
from star.convert.bag import Options, rewrite
from star.data.fetch import sha256sum
from star.datasets import tudorun


@pytest.fixture
def fake_remote(ros1_bag, tmp_path, monkeypatch):
    remote = tmp_path / "remote" / "TudoRun"
    topics = {"/livox/lidar": "/robot1/livox/lidar", "/livox/imu": "/robot1/livox/imu"}
    rewrite(ros1_bag, remote / "TudoRun01", Options(livox="v2", include_topics=list(topics), rename=topics))
    (remote / "GT").mkdir()
    (remote / "GT" / "TudoRun01_gt.txt").write_text("0 0 0 0 0 0 0 1\n")
    (remote / "readme.txt").write_text("t_L_gt: [-0.067, -0.043, -0.045]\n")
    entry = lambda p: {"size": (remote / p).stat().st_size, "sha256": sha256sum(remote / p)}
    db3 = next((remote / "TudoRun01").glob("*.db3")).name
    m = {"hf": {"revision": "abc", "url": f"file://{remote}/{{path}}"},
         "topics": {v: k for k, v in topics.items()}, "t_L_gt": [-0.067, -0.043, -0.045],
         "common": {"readme.txt": entry("readme.txt")},
         "sequences": {"TudoRun01": {p: entry(p) for p in (f"TudoRun01/{db3}", "TudoRun01/metadata.yaml", "GT/TudoRun01_gt.txt")}}}
    (tmp_path / "manifest.yaml").write_text(yaml.safe_dump(m))
    monkeypatch.setattr(tudorun, "MANIFEST", tmp_path / "manifest.yaml")
    monkeypatch.setenv("STAR_DATA_ROOT", str(tmp_path / "data"))
    return m


def test_fetch_and_convert(fake_remote, ros1_bag, tmp_path):
    tudorun.fetch_sequence("TudoRun01")
    assert (tudorun.root() / "raw" / "REVISION").read_text() == "abc\n"
    assert tudorun.gt_path("TudoRun01").exists()
    tudorun.convert_sequence("TudoRun01")
    a = read_raw(ros1_bag)
    b30, b10 = read_raw(tudorun.bag_path("TudoRun01", 30)), read_raw(tudorun.bag_path("TudoRun01", 10))
    assert set(b30) == set(b10) == {"/livox/lidar", "/livox/imu"}
    assert b30["/livox/imu"] == b10["/livox/imu"] == a["/livox/imu"]          # the acceleration is not touched
    assert len(b30["/livox/lidar"]) == len(a["/livox/lidar"]) == 10 and len(b10["/livox/lidar"]) == 3


def test_fetch_refuses_a_file_that_differs_from_the_manifest(fake_remote, tmp_path):
    fake_remote["common"]["readme.txt"]["sha256"] = "0" * 64
    (tmp_path / "manifest.yaml").write_text(yaml.safe_dump(fake_remote))
    with pytest.raises(IOError, match="sha256"):
        tudorun.fetch_sequence("TudoRun01")


def test_manifest_and_lever():
    assert tudorun.sequences() == [f"TudoRun{i:02d}" for i in range(1, 9)]
    for files in tudorun.manifest()["sequences"].values():
        assert all(len(f["sha256"]) == 64 and f["size"] > 0 for f in files.values())
    assert tudorun.gt_lever([-0.011, -0.023, 0.044]) == pytest.approx([-0.078, -0.066, -0.001])
