"""Slim (chunk-selective) bag download, exercised against a local file:// URL."""
from rosbags.highlevel import AnyReader

from conftest import T0
from star.data import rosbag1
from star.data.fetch import fetch_full, fetch_slim, sha256sum


def messages(path, topics=None):
    with AnyReader([path]) as r:
        conns = [c for c in r.connections if topics is None or c.topic in topics]
        return [(c.topic, t, bytes(raw)) for c, t, raw in r.messages(connections=conns)]


def test_index_roundtrip(ros1_bag):
    data = ros1_bag.read_bytes()
    bh = rosbag1.parse_bag_header(data[:len(rosbag1.MAGIC) + rosbag1.BAG_HEADER_RECORD_LEN])
    conns, chunks = rosbag1.parse_index(data[bh.index_pos:])
    assert len(conns) == bh.conn_count == 3 and len(chunks) == bh.chunk_count > 3
    assert sum(sum(c.counts.values()) for c in chunks) == 200 + 10 + 10


def test_slim_keeps_selected_topics_exactly(ros1_bag, tmp_path):
    out = tmp_path / "slim.bag"
    summary = fetch_slim(f"file://{ros1_bag}", out, ros1_bag.stat().st_size, ["/livox/lidar"])
    assert out.stat().st_size == summary["size"] < ros1_bag.stat().st_size
    assert messages(out, ["/livox/lidar"]) == messages(ros1_bag, ["/livox/lidar"])
    assert (tmp_path / "slim.slim.json").exists()


def test_slim_time_window(ros1_bag, tmp_path):
    out = tmp_path / "win.bag"
    t0, t1 = (T0 + 300_000_000) / 1e9, (T0 + 500_000_000) / 1e9
    fetch_slim(f"file://{ros1_bag}", out, ros1_bag.stat().st_size, ["/livox/imu", "/livox/lidar"], t0, t1)
    got = {(tp, t) for tp, t, _ in messages(out)}
    want = {(tp, t) for tp, t, _ in messages(ros1_bag, ["/livox/imu", "/livox/lidar"])
            if t0 * 1e9 <= t <= t1 * 1e9}
    assert want <= got  # whole chunks are kept, so a superset of the window


def test_full_fetch_checks_sha(ros1_bag, tmp_path):
    out = tmp_path / "full.bag"
    fetch_full(f"file://{ros1_bag}", out, ros1_bag.stat().st_size, sha256sum(ros1_bag))
    assert out.read_bytes() == ros1_bag.read_bytes()
