"""Regression tests for the TIVTC plugin.

The synthetic source is generated in-process with std.ModifyFrame, so no source
plugin or external media is needed.  Golden hashes were recorded from the
original (unoptimised) plugin; set TIVTC_REFERENCE_DLL to also compare every
frame and frame property against another build of the plugin on the fly.
"""

import array
import ctypes
import hashlib
import json
import os
import sys
import tempfile
import unittest

import vapoursynth as vs

HERE = os.path.dirname(os.path.abspath(__file__))
GOLDEN = os.path.join(HERE, "golden_hashes.json")
NF = 12
WIDTH = 160
HEIGHT = 96

_clip_cache = {}


def load_plugin(core, path):
    core.std.LoadPlugin(path)


def make_clip(core, mode=0, bits=8, sub_w=1, sub_h=1):
    key = (mode, bits, sub_w, sub_h)
    if key in _clip_cache:
        return _clip_cache[key]
    fmt = core.query_video_format(vs.YUV, vs.INTEGER, bits, sub_w, sub_h)
    base = core.std.BlankClip(width=WIDTH, height=HEIGHT, format=fmt, length=NF, fpsnum=30000, fpsden=1001)
    maxv = (1 << bits) - 1

    def gen(n, f):
        out = f.copy()
        for p in range(out.format.num_planes):
            pw = out.width >> (out.format.subsampling_w if p else 0)
            ph = out.height >> (out.format.subsampling_h if p else 0)
            stride = out.get_stride(p)
            buf = bytearray(stride * ph)
            if bits == 8:
                for y in range(ph):
                    row = bytearray(pw)
                    for x in range(pw):
                        if mode == 0:
                            # temporal moving pattern with periodic field jumps
                            v = ((x * 3 + y * 5 + (n // 2) * 17) ^ (x * y * 7 + n * 29)) & 255
                            if n % 5 == 2:
                                v = ((x * 11 + y * 3 + n * 13) ^ 0x5A) & 255
                        elif mode == 1:
                            cx = (n * 7) % pw
                            cy = (n * 3) % ph
                            dx = x - cx
                            dy = y - cy
                            v = (40 + (y * 120 // max(ph, 1)) + (100 if dx * dx + dy * dy < 400 else 0)
                                 + ((x * 7 + y * 3 + n * 5) % 37)) & 255
                        else:
                            v = ((x + n * 5) ^ (y * 3)) & 255
                        if p:
                            v = (v * 3 // 4 + 64 + n * 7 + ((x if p == 1 else y) * 3)) & 255
                        row[x] = v
                    buf[y * stride:y * stride + pw] = row
            else:
                for y in range(ph):
                    row = array.array("H", [0]) * pw
                    for x in range(pw):
                        if mode == 0:
                            v = ((x * 3 + y * 5 + (n // 2) * 17) ^ (x * y * 7 + n * 29)) & 255
                            if n % 5 == 2:
                                v = ((x * 11 + y * 3 + n * 13) ^ 0x5A) & 255
                        else:
                            cx = (n * 7) % pw
                            cy = (n * 3) % ph
                            dx = x - cx
                            dy = y - cy
                            v = (40 + (y * 120 // max(ph, 1)) + (100 if dx * dx + dy * dy < 400 else 0)
                                 + ((x * 7 + y * 3 + n * 5) % 37)) & 255
                        if p:
                            v = (v * 3 // 4 + 64 + n * 7 + ((x if p == 1 else y) * 3)) & 255
                        row[x] = v * maxv // 255
                    raw = row.tobytes()
                    buf[y * stride:y * stride + len(raw)] = raw
            ctypes.memmove(out.get_write_ptr(p), bytes(buf), len(buf))
        return out

    clip = core.std.ModifyFrame(base, base, gen)
    _clip_cache[key] = clip
    return clip


def frame_hash(f):
    bps = f.format.bits_per_sample
    ps = 2 if bps > 8 else 1
    parts = []
    for p in range(f.format.num_planes):
        ptr = f.get_read_ptr(p)
        stride = f.get_stride(p)
        w = f.width >> (f.format.subsampling_w if p else 0)
        h = f.height >> (f.format.subsampling_h if p else 0)
        raw = ctypes.string_at(ptr, stride * h)
        parts.append(hashlib.blake2b(b"".join(raw[y * stride:y * stride + w * ps] for y in range(h)),
                                     digest_size=16).digest())
    return b"".join(parts).hex()


def frame_props(f):
    props = dict(f.props)
    props.pop("_DurationNum", None)
    props.pop("_DurationDen", None)
    return repr(sorted(props.items()))


def output_signature(core, case, ovr_text):
    clip = make_clip(core, case.get("mode", 0), case.get("bits", 8),
                     case.get("sub_w", 1), case.get("sub_h", 1))
    kwargs = dict(case["tfm"])
    if kwargs.pop("ovr", False):
        fd, path = tempfile.mkstemp(suffix=".txt")
        try:
            with os.fdopen(fd, "w", encoding="ascii") as fh:
                fh.write(ovr_text)
            kwargs["ovr"] = path
            return _run_node(core, case, clip, kwargs)
        finally:
            os.unlink(path)
    return _run_node(core, case, clip, kwargs)


def _run_node(core, case, clip, kwargs):
    if case.get("clip2") is not None:
        c2 = case["clip2"]
        kwargs["clip2"] = make_clip(core, c2.get("mode", 1), case.get("bits", 8),
                                    case.get("sub_w", 1), case.get("sub_h", 1))
    node = core.tivtc.TFM(clip, **kwargs)
    if case.get("tdecimate"):
        node = core.tivtc.TDecimate(node, **case["tdecimate"])
    nout = min(case.get("nout", node.num_frames), node.num_frames)
    result = []
    for i in range(nout):
        f = node.get_frame(i)
        result.append([frame_hash(f), frame_props(f)])
    return result


def cases():
    ovr = "# alternating combed/clean\n" + "".join(
        f"{i} {'+' if i % 2 == 0 else '-'}\n" for i in range(NF))
    return [
        ("default_clean_and_combed", {"tfm": {"order": 1, "PP": 6, "mode": 1, "ovr": True}}, ovr),
        ("pp4_clip2", {"clip2": {}, "tfm": {"order": 1, "PP": 4, "mode": 1, "ovr": True}}, ovr),
        ("pp5_clip2", {"clip2": {"mode": 2}, "tfm": {"order": 1, "PP": 5, "mode": 3, "ovr": True}}, ovr),
        ("pp6_clip2", {"clip2": {"mode": 1}, "tfm": {"order": 1, "PP": 6, "mode": 1, "ovr": True}}, ovr),
        ("pp7_clip2", {"clip2": {"mode": 2}, "tfm": {"order": 1, "PP": 7, "mode": 2, "ovr": True}}, ovr),
        ("pp6_10bit_420", {"bits": 10, "clip2": {"mode": 2}, "tfm": {"order": 1, "PP": 6, "mode": 1, "ovr": True}}, ovr),
        ("pp7_16bit_422", {"bits": 16, "sub_w": 1, "sub_h": 0, "clip2": {"mode": 2}, "tfm": {"order": 1, "PP": 7, "mode": 1, "ovr": True}}, ovr),
        ("pp6_yuv444", {"sub_w": 0, "sub_h": 0, "clip2": {"mode": 2}, "tfm": {"order": 1, "PP": 6, "mode": 1, "ovr": True}}, ovr),
        ("slow0", {"clip2": {"mode": 1}, "tfm": {"order": 1, "slow": 0, "PP": 6, "mode": 3, "ovr": True}}, ovr),
        ("slow2", {"clip2": {"mode": 1}, "tfm": {"order": 1, "slow": 2, "PP": 5, "mode": 3, "ovr": True}}, ovr),
        ("mode6_all_combed", {"clip2": {"mode": 2}, "tfm": {"order": 1, "PP": 6, "mode": 6, "cthresh": -1}}, ""),
        ("display_clip2", {"clip2": {"mode": 1}, "tfm": {"order": 1, "PP": 6, "mode": 1, "display": True, "ovr": True}}, ovr),
        ("tfm_tdecimate", {"clip2": {"mode": 1}, "tfm": {"order": 1, "PP": 6, "mode": 1, "ovr": True},
                           "tdecimate": {"mode": 0, "cycle": 5, "cycleR": 1}}, ovr),
    ]


class TIVTCRegressionTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.core = vs.core
        dll = os.environ.get("TIVTC_DLL")
        if dll:
            load_plugin(cls.core, dll)
        elif not hasattr(cls.core, "tivtc"):
            raise RuntimeError("tivtc plugin not loaded; set TIVTC_DLL")
    def test_golden(self):
        with open(GOLDEN, "r", encoding="utf-8") as fh:
            golden = json.load(fh)
        for name, case, ovr in cases():
            with self.subTest(case=name):
                got = output_signature(self.core, case, ovr)
                self.assertEqual(got, golden[name], f"output changed for {name}")

    def test_reference_runtime(self):
        ref = os.environ.get("TIVTC_REFERENCE_DLL")
        if not ref:
            self.skipTest("set TIVTC_REFERENCE_DLL to compare against another build")
        fd, dump_path = tempfile.mkstemp(suffix=".json")
        os.close(fd)
        try:
            env = dict(os.environ)
            env["TIVTC_DLL"] = ref
            import subprocess
            subprocess.run([sys.executable, os.path.abspath(__file__), "--dump", dump_path],
                           env=env, check=True)
            with open(dump_path, "r", encoding="utf-8") as fh:
                expected = json.load(fh)
            for name, case, ovr in cases():
                with self.subTest(case=name):
                    self.assertEqual(output_signature(self.core, case, ovr), expected[name],
                                     f"output differs from reference for {name}")
        finally:
            if os.path.exists(dump_path):
                os.unlink(dump_path)


def dump_outputs(core, path):
    result = {}
    for name, case, ovr in cases():
        result[name] = output_signature(core, case, ovr)
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(result, fh)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--dump":
        core = vs.core
        dll = os.environ.get("TIVTC_DLL")
        if dll:
            load_plugin(core, dll)
        dump_outputs(core, sys.argv[2])
    else:
        unittest.main(verbosity=2)
