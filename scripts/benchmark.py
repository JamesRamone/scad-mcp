#!/usr/bin/env python3
"""Performance and scaling benchmark harness for scad-mcp.

Measures high-poly eval/render/section/export latency, STL vs 3MF output size,
high-valence pinch-vertex topology speed, flush-contact overlapping-AABB BVH
performance, multi-part scaling + token budget, and timeout enforcement.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import zipfile
from pathlib import Path


def resolve_binary() -> str:
    env_bin = os.environ.get("SCAD_MCP_BIN")
    if env_bin:
        return env_bin
    repo_root = Path(__file__).resolve().parent.parent
    for candidate in (
        repo_root / "target" / "release" / "scad-mcp",
        repo_root / "target" / "debug" / "scad-mcp",
    ):
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return str(candidate)
    which = shutil.which("scad-mcp")
    if which:
        return which
    sys.exit(
        "ERROR: Could not find scad-mcp binary. Build with `cargo build --release` "
        "or set SCAD_MCP_BIN."
    )


class McpClient:
    def __init__(self, binary: str, env: dict[str, str] | None = None):
        full_env = os.environ.copy()
        if env:
            full_env.update(env)
        self.proc = subprocess.Popen(
            [binary, "mcp"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=full_env,
        )
        self._id = 0

    def call_tool(self, name: str, arguments: dict) -> dict:
        assert self.proc.stdin and self.proc.stdout
        self._id += 1
        req = {
            "jsonrpc": "2.0",
            "id": self._id,
            "method": "tools/call",
            "params": {"name": name, "arguments": arguments},
        }
        self.proc.stdin.write(json.dumps(req) + "\n")
        self.proc.stdin.flush()
        return json.loads(self.proc.stdout.readline())

    def close(self):
        try:
            if self.proc.stdin:
                self.proc.stdin.close()
        except Exception:
            pass
        try:
            self.proc.wait(timeout=3)
        except Exception:
            self.proc.kill()


def main() -> int:
    binary = resolve_binary()
    bin_kb = Path(binary).stat().st_size / 1024.0
    print(f"Binary: {binary} ({bin_kb:.1f} KB)\n")
    tmp = Path(tempfile.mkdtemp(prefix="scad_mcp_bench_"))

    try:
        mcp = McpClient(binary)

        print("## High-Poly Mesh Scaling (sphere)")
        print(f"{'$fn':>5} | {'Tris':>8} | {'Eval+PNG':>9} | {'CachedSec':>10} | {'STL':>9} | {'3MF':>9} | CRC")
        print("-" * 72)
        for fn in (64, 128, 256, 360):
            code = f"$fn = {fn};\nsphere(r=20);\n"
            t0 = time.perf_counter()
            r_ev = mcp.call_tool("eval", {"code": code, "render": True})
            t_ev = (time.perf_counter() - t0) * 1000
            assert r_ev["result"]["isError"] is False

            t0 = time.perf_counter()
            r_sec = mcp.call_tool("section", {"code": code, "axis": "z", "offset": 0.0})
            t_sec = (time.perf_counter() - t0) * 1000
            assert r_sec["result"]["isError"] is False

            out_stl = tmp / f"s_{fn}.stl"
            out_3mf = tmp / f"s_{fn}.3mf"
            mcp.call_tool("export", {"code": code, "out": str(out_stl), "format": "stl"})
            mcp.call_tool("export", {"code": code, "out": str(out_3mf), "format": "3mf"})
            stl_sz = out_stl.stat().st_size
            mf_sz = out_3mf.stat().st_size
            tris = (stl_sz - 84) // 50
            with zipfile.ZipFile(out_3mf) as zf:
                crc = "OK" if zf.testzip() is None else "FAIL"
            print(
                f"{fn:5d} | {tris:8d} | {t_ev:7.0f}ms | {t_sec:8.1f}ms | "
                f"{stl_sz/1024:7.1f}KB | {mf_sz/1024:7.1f}KB | {crc}"
            )

        print("\n## Topology & BVH Stress")
        for label, code in [
            ("Cone apex valence 3000", "$fn = 3000;\ncylinder(r1=10, r2=0, h=10);\n"),
            (
                "Flush overlapping-AABB ($fn=128)",
                '$fn = 128;\npart("a") { cylinder(r=25,h=5); translate([22,0,5]) cylinder(r=3,h=30); }\n'
                'part("b") translate([0,0,5]) cylinder(r=18,h=25);\n',
            ),
            (
                "Flush overlapping-AABB ($fn=256)",
                '$fn = 256;\npart("a") { cylinder(r=25,h=5); translate([22,0,5]) cylinder(r=3,h=30); }\n'
                'part("b") translate([0,0,5]) cylinder(r=18,h=25);\n',
            ),
        ]:
            t0 = time.perf_counter()
            resp = mcp.call_tool("eval", {"code": code, "render": False})
            dt = (time.perf_counter() - t0) * 1000
            first = resp["result"]["content"][0]["text"].splitlines()[0]
            print(f"  {label:<34} {dt:6.0f}ms | {first}")

        print("\n## Multi-Part Scaling & Output Token Budget")
        for nparts in (5, 15, 30):
            code = f'for (i = [0:{nparts-1}]) part(str("p", i)) translate([i*12, 0, 0]) cube([10, 10, 10]);\n'
            t0 = time.perf_counter()
            resp = mcp.call_tool("eval", {"code": code, "render": True})
            dt = (time.perf_counter() - t0) * 1000
            txt = resp["result"]["content"][0]["text"]
            pairs = nparts * (nparts - 1) // 2
            print(
                f"  N={nparts:2d} ({pairs:3d} pairs): {dt:7.0f}ms | "
                f"{len(txt):5d} chars (~{len(txt)//4} tokens)"
            )

        mcp.close()

        print("\n## Timeout Enforcement (SCAD_MCP_TIMEOUT_SECS=2)")
        mcp_to = McpClient(binary, env={"SCAD_MCP_TIMEOUT_SECS": "2"})
        t0 = time.perf_counter()
        resp_to = mcp_to.call_tool(
            "eval",
            {"code": "$fn=200; minkowski() { sphere(10); sphere(10); }", "render": False},
        )
        dt = (time.perf_counter() - t0) * 1000
        mcp_to.close()
        print(
            f"  minkowski kill: {dt:.0f}ms | isError={resp_to['result']['isError']} | "
            f"{resp_to['result']['content'][0]['text'].splitlines()[-1]}"
        )
        return 0
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
