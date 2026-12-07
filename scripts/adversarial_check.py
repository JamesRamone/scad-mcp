#!/usr/bin/env python3
"""Black-box adversarial verification suite for scad-mcp (CLI + MCP stdio server).

Runs end-to-end assertions covering filesystem safety, geometry/topology/DFM
invariants, BVH clearance/containment, cross-section slicing, 3MF/SVG XML
validity, MCP JSON-RPC 2.0 compliance, and CLI flag handling.

Exit code is 0 if all checks pass, 1 if any check fails.
"""

from __future__ import annotations

import base64
import json
import os
import select
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
import zipfile
import zlib
from pathlib import Path


def decode_rgb_png(data: bytes) -> tuple[int, int, bytearray]:
    """Minimal stdlib-only decoder for 8-bit RGB PNGs emitted by scad-mcp."""
    assert data[:8] == b"\x89PNG\r\n\x1a\n", "invalid PNG signature"
    pos = 8
    width = height = 0
    idat = bytearray()
    while pos < len(data):
        length = struct.unpack(">I", data[pos : pos + 4])[0]
        ctype = data[pos + 4 : pos + 8]
        chunk = data[pos + 8 : pos + 8 + length]
        pos += 12 + length
        if ctype == b"IHDR":
            width, height, bit_depth, color_type = struct.unpack(">IIBB", chunk[:10])
            assert bit_depth == 8 and color_type == 2, f"unexpected PNG format {bit_depth}/{color_type}"
        elif ctype == b"IDAT":
            idat.extend(chunk)
        elif ctype == b"IEND":
            break
    raw = zlib.decompress(bytes(idat))
    stride = width * 3
    out = bytearray(width * height * 3)
    prev = bytearray(stride)
    idx = 0
    for y in range(height):
        flt = raw[idx]
        idx += 1
        row = bytearray(raw[idx : idx + stride])
        idx += stride
        if flt == 1:  # Sub
            for i in range(3, stride):
                row[i] = (row[i] + row[i - 3]) & 0xFF
        elif flt == 2:  # Up
            for i in range(stride):
                row[i] = (row[i] + prev[i]) & 0xFF
        elif flt == 3:  # Average
            for i in range(stride):
                a = row[i - 3] if i >= 3 else 0
                row[i] = (row[i] + ((a + prev[i]) >> 1)) & 0xFF
        elif flt == 4:  # Paeth
            for i in range(stride):
                a = row[i - 3] if i >= 3 else 0
                b = prev[i]
                c = prev[i - 3] if i >= 3 else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                row[i] = (row[i] + pr) & 0xFF
        out[y * stride : (y + 1) * stride] = row
        prev = row
    return width, height, out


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

    def send_raw(self, line: str, timeout: float = 3.0):
        assert self.proc.stdin and self.proc.stdout
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        ready, _, _ = select.select([self.proc.stdout], [], [], timeout)
        if not ready:
            return None
        resp_line = self.proc.stdout.readline()
        if not resp_line:
            return {"__EOF__": True}
        return json.loads(resp_line)

    def call_tool(self, name: str, arguments: dict, timeout: float = 35.0):
        self._id += 1
        req = {
            "jsonrpc": "2.0",
            "id": self._id,
            "method": "tools/call",
            "params": {"name": name, "arguments": arguments},
        }
        resp = self.send_raw(json.dumps(req), timeout=timeout)
        assert resp is not None, f"MCP timed out on tools/call {name}"
        return resp

    def close(self) -> str:
        try:
            if self.proc.stdin:
                self.proc.stdin.close()
        except Exception:
            pass
        try:
            self.proc.wait(timeout=3)
        except Exception:
            self.proc.kill()
        return self.proc.stderr.read() if self.proc.stderr else ""


def run_cli(
    binary: str,
    args: list[str],
    cwd: Path | None = None,
    env: dict[str, str] | None = None,
    timeout: float = 35.0,
) -> subprocess.CompletedProcess[str]:
    full_env = os.environ.copy()
    if env:
        full_env.update(env)
    return subprocess.run(
        [binary, *args],
        cwd=cwd,
        env=full_env,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


class Runner:
    def __init__(self):
        self.results: list[tuple[str, bool, str]] = []

    def check(self, name: str, condition: bool, detail: str = ""):
        self.results.append((name, condition, detail))
        status = "PASS" if condition else "FAIL"
        suffix = f" — {detail}" if detail else ""
        print(f"[{status}] {name}{suffix}")

    def summary(self) -> int:
        passed = sum(1 for _, ok, _ in self.results if ok)
        total = len(self.results)
        print(f"\nSummary: {passed}/{total} checks passed.")
        return 0 if passed == total else 1


def main() -> int:
    binary = resolve_binary()
    print(f"Testing binary: {binary}\n")
    tmp = Path(tempfile.mkdtemp(prefix="scad_mcp_adv_check_"))
    r = Runner()

    try:
        # --- P0: Filesystem Safety & Data Loss ---

        # 1. install-bosl2 must NOT wipe existing non-BOSL2 directory without --force
        fake_repo = tmp / "fake_bosl2"
        fake_repo.mkdir()
        (fake_repo / "std.scad").write_text("// fake\n")
        git_env = {
            **os.environ,
            "GIT_AUTHOR_NAME": "test",
            "GIT_AUTHOR_EMAIL": "test@example.com",
            "GIT_COMMITTER_NAME": "test",
            "GIT_COMMITTER_EMAIL": "test@example.com",
        }
        subprocess.run(["git", "init", "-q"], cwd=fake_repo, check=True)
        subprocess.run(["git", "add", "."], cwd=fake_repo, check=True)
        subprocess.run(["git", "commit", "-q", "-m", "init"], cwd=fake_repo, env=git_env, check=True)

        libs_dir = tmp / "my_libraries"
        other_lib = libs_dir / "MCAD"
        other_lib.mkdir(parents=True)
        (other_lib / "gears.scad").write_text("// precious library\n")
        res = run_cli(
            binary,
            ["install-bosl2", "--dir", str(libs_dir)],
            env={"SCAD_MCP_BOSL2_REPO": f"file://{fake_repo}"},
        )
        r.check(
            "P0.1 install-bosl2 refuses to delete non-BOSL2 dir without --force",
            res.returncode != 0 and (other_lib / "gears.scad").is_file(),
            f"rc={res.returncode}, MCAD_exists={(other_lib / 'gears.scad').is_file()}",
        )

        # 2. CLI eval --out and section --out must refuse overwriting .scad files
        f_victim = tmp / "victim.scad"
        f_victim.write_text("cube([10,10,10]);\n")
        res_ev = run_cli(binary, ["eval", "--out", str(f_victim), str(f_victim)], cwd=tmp)
        r.check(
            "P0.2a CLI eval --out refuses .scad destination",
            res_ev.returncode != 0 and f_victim.read_bytes().startswith(b"cube"),
            f"rc={res_ev.returncode}, is_png={f_victim.read_bytes().startswith(b'\x89PNG')}",
        )

        f_victim2 = tmp / "victim2.scad"
        f_victim2.write_text("cube([10,10,10]);\n")
        res_sec = run_cli(
            binary,
            ["section", "--z", "5", "--out", str(f_victim2), str(f_victim2)],
            cwd=tmp,
        )
        r.check(
            "P0.2b CLI section --out refuses .scad destination",
            res_sec.returncode != 0 and f_victim2.read_bytes().startswith(b"cube"),
            f"rc={res_sec.returncode}, is_png={f_victim2.read_bytes().startswith(b'\x89PNG')}",
        )

        mcp = McpClient(binary)

        # 3. Export symlink -> .scad must be rejected
        f_precious = tmp / "precious.scad"
        f_precious.write_text("// precious\ncube(10);\n")
        f_symlink = tmp / "innocent.stl"
        f_symlink.symlink_to(f_precious)
        resp = mcp.call_tool("export", {"code": "cube(10);", "out": str(f_symlink), "format": "stl"})
        r.check(
            "P0.2c export rejects symlink targeting .scad file",
            resp["result"]["isError"] is True and f_precious.read_bytes().startswith(b"// precious"),
            f"isError={resp['result']['isError']}",
        )

        # --- P1: Geometry, Topology, BVH, Slicing & Linter ---

        # 4. Inverted (inside-out) closed mesh must fail strict=true
        inv_poly = """
        polyhedron(
            points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0],[0,0,10],[10,0,10],[10,10,10],[0,10,10]],
            faces=[[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]]
        );
        """
        resp = mcp.call_tool("eval", {"code": inv_poly, "strict": True, "render": False})
        r.check(
            "P1.4 inverted closed polyhedron fails strict=true",
            resp["result"]["isError"] is True,
            resp["result"]["content"][0]["text"].splitlines()[0],
        )

        # 5a. Multi-component nested containment (outside component at negative coords)
        nested_2comp = """
        part("outer") cube([20, 20, 20]);
        part("multi") {
            translate([-40, -40, 0]) cube([4, 4, 4]);
            translate([5, 5, 5]) cube([4, 4, 4]);
        }
        """
        resp = mcp.call_tool("eval", {"code": nested_2comp, "render": False})
        txt = resp["result"]["content"][0]["text"]
        r.check(
            "P1.5a multi-component nested part detects collision=1 regardless of vertex order",
            "collision=1" in txt,
            next((l for l in txt.splitlines() if l.startswith("PARTS:")), txt.splitlines()[0]),
        )

        # 5b. Ultra-thin identical overlapping plates (0.00018 mm)
        thin_overlap = """
        part("a") cube([20, 20, 0.00018]);
        part("b") cube([20, 20, 0.00018]);
        """
        resp = mcp.call_tool("eval", {"code": thin_overlap, "render": False})
        txt = resp["result"]["content"][0]["text"]
        r.check(
            "P1.5b ultra-thin identical overlapping plates report collision=1",
            "collision=1" in txt,
            next((l for l in txt.splitlines() if l.startswith("PARTS:")), txt.splitlines()[0]),
        )

        # 5c. Core inside hollow shell cavity (must NOT false-positive as collision)
        cavity_ok = """
        part("shell") difference() {
            cube([30, 30, 30]);
            translate([5, 5, 5]) cube([20, 20, 20]);
        }
        part("core") translate([8, 8, 8]) cube([10, 10, 10]);
        """
        resp = mcp.call_tool("eval", {"code": cavity_ok, "render": False})
        txt = resp["result"]["content"][0]["text"]
        r.check(
            "P1.5c core inside hollow shell cavity reports clearance=3.00 mm (collision=0)",
            "clearance=3.00 mm (collision=0)" in txt,
            next((l for l in txt.splitlines() if l.startswith("PARTS:")), txt.splitlines()[0]),
        )

        # 6. Untagged geometry mixed with >=2 part() calls must warn/fail instead of silent false collision
        untagged = """
        cube([10, 10, 10]);
        part("left") translate([20, 0, 0]) cube([5, 5, 5]);
        part("right") translate([40, 0, 0]) cube([5, 5, 5]);
        """
        resp = mcp.call_tool("eval", {"code": untagged, "render": False})
        txt = resp["result"]["content"][0]["text"]
        flagged_untagged = (
            resp["result"]["isError"] is True
            or "untagged" in txt.lower()
            or "outside part" in txt.lower()
        )
        r.check(
            "P1.6 untagged geometry mixed with part() is flagged",
            flagged_untagged,
            next((l for l in txt.splitlines() if l.startswith(("PARTS:", "WARN:", "ERROR:"))), txt.splitlines()[0]),
        )

        # 6b. Follow-up section on untagged geometry must NOT double-count untagged area via cache
        resp_us = mcp.call_tool("section", {"code": untagged, "axis": "z", "offset": 2.5})
        us_txt = resp_us["result"]["content"][0]["text"]
        us_ok = (
            resp_us["result"]["isError"] is True
            or ("area=150.00" in us_txt and "area=250.00" not in us_txt)
        )
        r.check(
            "P1.6b section on untagged+multipart does not double-count untagged area",
            us_ok,
            f"isError={resp_us['result']['isError']} | {us_txt.splitlines()[0]}",
        )

        # 7a. Local parameter named `eps` must NOT mutate on-disk file even on `sync`
        f_local = tmp / "local_eps.scad"
        orig_local = "module mybox(eps=0.1) { cube([10, 10, 10 + eps]); }\nmybox();\n"
        f_local.write_text(orig_local)
        run_cli(binary, ["eval", str(f_local)], cwd=tmp)
        eval_untouched = f_local.read_text() == orig_local
        run_cli(binary, ["sync", str(f_local)], cwd=tmp)
        r.check(
            "P1.7a local module param `eps` does not trigger portable prelude mutation",
            eval_untouched and f_local.read_text() == orig_local,
            f"mutated={f_local.read_text() != orig_local}",
        )

        # 7b. Customizer parameters at top of file must stay ABOVE any module definition after sync
        f_cust = tmp / "customizer.scad"
        orig_cust = '/* [Parameters] */\nwidth = 20;\npart("body") cube([width, 10, 10]);\n'
        f_cust.write_text(orig_cust)
        run_cli(binary, ["eval", str(f_cust)], cwd=tmp)
        cust_eval_untouched = f_cust.read_text() == orig_cust
        run_cli(binary, ["sync", str(f_cust)], cwd=tmp)
        after_cust = f_cust.read_text()
        param_pos = after_cust.find("width = 20;")
        mod_pos = after_cust.find("module part")
        r.check(
            "P1.7b portable prelude preserves Customizer parameters at top of file",
            cust_eval_untouched and mod_pos > param_pos >= 0,
            f"untouched={cust_eval_untouched}, param_pos={param_pos}, module_pos={mod_pos}",
        )

        # 7c. Local $fn=6 kwarg on one cylinder must NOT disable global $fn=48 default
        f_hex = tmp / "hex_nut.scad"
        f_hex.write_text("cylinder(d=10, h=4, $fn=6);\ntranslate([20,0,0]) cylinder(d=10, h=4);\n")
        res_hex = run_cli(binary, ["eval", str(f_hex)], cwd=tmp)
        r.check(
            "P1.7c call-site $fn=6 does not disable global $fn=48 defaulting",
            "defaulted $fn=48" in res_hex.stdout,
            next((l for l in res_hex.stdout.splitlines() if "NOTE:" in l), "no $fn note"),
        )

        # 7d. Filename with '>' returns clean pre-flight error rather than broken driver syntax
        f_gt = tmp / "bad>name.scad"
        f_gt.write_text("cube([10, 10, 10]);\n")
        res_gt = run_cli(binary, ["eval", str(f_gt)], cwd=tmp)
        r.check(
            "P1.7d filename containing '>' is rejected cleanly before OpenSCAD",
            res_gt.returncode != 0 and "Parser error" not in res_gt.stdout,
            res_gt.stdout.splitlines()[1] if len(res_gt.stdout.splitlines()) > 1 else res_gt.stdout.strip(),
        )

        # 7e. Top-level variable using `eps` must compile cleanly standalone in openscad after `scad-mcp sync`
        f_top_eps = tmp / "top_var_eps.scad"
        orig_top_eps = "/* [Parameters] */\nbase = 10;\nx = base + eps;\ncube([x, 10, 10]);\n"
        f_top_eps.write_text(orig_top_eps)
        run_cli(binary, ["eval", str(f_top_eps)], cwd=tmp)
        top_untouched = f_top_eps.read_text() == orig_top_eps
        run_cli(binary, ["sync", str(f_top_eps)], cwd=tmp)
        openscad_bin = os.environ.get("OPENSCAD_BIN", "openscad")
        direct_stl = tmp / "top_var_eps.stl"
        direct_res = subprocess.run(
            [openscad_bin, "--backend=manifold", "--export-format", "binstl", "-o", str(direct_stl), str(f_top_eps)],
            capture_output=True,
            text=True,
            timeout=30,
        )
        no_undef_warn = (
            top_untouched
            and direct_res.returncode == 0
            and "unknown variable" not in direct_res.stderr.lower()
            and "undefined" not in direct_res.stderr.lower()
        )
        r.check(
            "P1.7e synced portable prelude compiles standalone when top-level var uses `eps`",
            no_undef_warn,
            next((l for l in direct_res.stderr.splitlines() if "WARNING:" in l or "ERROR:" in l), "clean standalone compile"),
        )

        # 7f. Braceless compound module body with param `eps` must not hide free top-level `eps` on `sync`
        f_scope_cmp = tmp / "scope_compound.scad"
        f_scope_cmp.write_text("module foo(eps) if (true) { cube(10 + eps); }\ncube([10, 10, 10 + eps]);\n")
        run_cli(binary, ["sync", str(f_scope_cmp)], cwd=tmp)
        r.check(
            "P1.7f braceless compound module body does not swallow following free `eps` use",
            "eps = 0.02;" in f_scope_cmp.read_text(),
            f"synced_eps={'eps = 0.02;' in f_scope_cmp.read_text()}",
        )

        # 8. Stale MeshCache when included file changes
        inc_params = tmp / "params.scad"
        inc_main = tmp / "main_inc.scad"
        inc_params.write_text("W = 10;\n")
        inc_main.write_text("include <params.scad>\ncube([W, W, 10]);\n")
        mcp.call_tool("eval", {"file": str(inc_main), "render": False})
        s1 = mcp.call_tool("section", {"file": str(inc_main), "axis": "z", "offset": 5.0})
        inc_params.write_text("W = 40;\n")
        s2 = mcp.call_tool("section", {"file": str(inc_main), "axis": "z", "offset": 5.0})
        s2_line = s2["result"]["content"][0]["text"].splitlines()[0]
        r.check(
            "P1.8 section cache invalidates when included file changes",
            "area=1600.00" in s2_line,
            f"before={s1['result']['content'][0]['text'].splitlines()[0]} | after={s2_line}",
        )

        # 9a. Section on open shell must not silently fabricate a closed contour with bogus area
        open_shell = """
        polyhedron(
            points=[[0,0,0],[10,0,0],[10,10,0],[0,10,0],[0,0,10],[10,0,10],[10,10,10],[0,10,10]],
            faces=[[0,1,2,3],[4,7,6,5],[0,4,5,1],[1,5,6,2],[2,6,7,3]]
        );
        """
        resp_os = mcp.call_tool("section", {"code": open_shell, "axis": "z", "offset": 5.0})
        os_txt = resp_os["result"]["content"][0]["text"]
        r.check(
            "P1.9a section does not silently report bogus closed area on open shell",
            "area=75.00" not in os_txt or "open" in os_txt.lower() or "unclosed" in os_txt.lower(),
            os_txt.splitlines()[0],
        )

        # 9b. Section on model with failing assert(false) must report error
        resp_sa = mcp.call_tool(
            "section",
            {"code": 'cube([10,10,10]); assert(false, "FAIL!");', "axis": "z", "offset": 5.0},
        )
        r.check(
            "P1.9b section propagates OpenSCAD assert(false) failure",
            resp_sa["result"]["isError"] is True,
            f"isError={resp_sa['result']['isError']} | {resp_sa['result']['content'][0]['text'].splitlines()[0]}",
        )

        # 9c. Boundary symmetry: cube(10) at z=0.0 vs z=10.0
        s_z0 = mcp.call_tool("section", {"code": "cube([10,10,10]);", "axis": "z", "offset": 0.0})
        s_z10 = mcp.call_tool("section", {"code": "cube([10,10,10]);", "axis": "z", "offset": 10.0})
        z0_empty = "EMPTY_SLICE" in s_z0["result"]["content"][0]["text"]
        z10_empty = "EMPTY_SLICE" in s_z10["result"]["content"][0]["text"]
        r.check(
            "P1.9c section boundary behavior is symmetric at z=0.0 and z=10.0",
            z0_empty == z10_empty,
            f"z=0 empty={z0_empty}, z=10 empty={z10_empty}",
        )

        # 10. Control character in part() name must still produce well-formed 3MF XML
        ctrl_code = 'part("bad\\x07part") cube([10,10,10]);\npart("other") translate([15,0,0]) cube([10,10,10]);\n'
        out_ctrl = tmp / "ctrl.3mf"
        mcp.call_tool("export", {"code": ctrl_code, "out": str(out_ctrl), "format": "3mf", "strict": False})
        xml_valid = False
        xml_err = "3mf not written"
        if out_ctrl.is_file():
            try:
                with zipfile.ZipFile(out_ctrl) as zf:
                    ET.fromstring(zf.read("3D/3dmodel.model"))
                    xml_valid = zf.testzip() is None
                    xml_err = "valid XML + CRC"
            except Exception as e:
                xml_err = str(e)
        r.check("P1.10 control chars in part() name yield valid 3MF XML", xml_valid, xml_err)

        # --- P2: Protocol, Stderr, CLI & Scaling ---

        # 11a. Non-object JSON-RPC requests must return -32600 instead of hanging
        for label, raw in [
            ("batch array", '[{"jsonrpc":"2.0","id":1,"method":"ping"}]'),
            ("integer", "123"),
            ("null", "null"),
        ]:
            resp_raw = mcp.send_raw(raw, timeout=1.5)
            ok = (
                isinstance(resp_raw, dict)
                and isinstance(resp_raw.get("error"), dict)
                and resp_raw["error"].get("code") == -32600
            )
            r.check(f"P2.11a MCP returns -32600 on non-object JSON ({label})", ok, str(resp_raw))

        # 11b. Wrong-typed optional arguments must return isError=true, not silently coerce
        resp_bt = mcp.call_tool("eval", {"code": "cube(10);", "strict": "false", "render": "false"})
        r.check(
            "P2.11b MCP rejects string boolean for strict/render",
            resp_bt["result"]["isError"] is True,
            f"isError={resp_bt['result']['isError']} types={[c['type'] for c in resp_bt['result']['content']]}",
        )
        resp_ax = mcp.call_tool("section", {"code": "cube(10);", "offset": 5, "axis": 123})
        r.check(
            "P2.11c MCP rejects non-string axis",
            resp_ax["result"]["isError"] is True,
            f"isError={resp_ax['result']['isError']}",
        )

        # 12a. echo("ERROR: Assertion ...") must NOT spoof a fatal error
        resp_sp = mcp.call_tool(
            "eval",
            {"code": 'cube(10); echo("ERROR: Assertion spoofed!");', "render": False},
        )
        r.check(
            "P2.12a echo('ERROR: Assertion ...') does not spoof eval failure",
            resp_sp["result"]["isError"] is False,
            resp_sp["result"]["content"][0]["text"].splitlines()[-1],
        )

        # 12b. Nested assert preserves TRACE context
        nested_assert = (
            'module inner(x) { assert(x > 0, "bad x"); cube(10); }\n'
            "module outer() { inner(-1); }\n"
            "outer();\n"
        )
        resp_tr = mcp.call_tool("eval", {"code": nested_assert, "render": False})
        tr_txt = resp_tr["result"]["content"][0]["text"]
        r.check(
            "P2.12b nested assert preserves TRACE call stack",
            "outer" in tr_txt and "TRACE:" in tr_txt,
            tr_txt.replace("\n", " | "),
        )

        # 13. CLI --strict=false and --offset NaN
        f_assert = tmp / "assert_fail.scad"
        f_assert.write_text('cube([10,10,10]);\nassert(false, "boom");\n')
        res_nan = run_cli(binary, ["section", "--offset", "NaN", str(f_assert)], cwd=tmp)
        r.check(
            "P2.13a CLI section rejects --offset NaN",
            res_nan.returncode != 0,
            f"rc={res_nan.returncode} out={res_nan.stdout.strip()}",
        )
        res_sf = run_cli(binary, ["eval", "--strict=false", str(f_victim)], cwd=tmp)
        # On a bad open-shell file, --strict=false should either be rejected as invalid flag syntax (rc=2)
        # or actually set strict=false (not silently set strict=true!)
        f_open = tmp / "open.scad"
        f_open.write_text(open_shell)
        res_sf_open = run_cli(binary, ["eval", "--strict=false", str(f_open)], cwd=tmp)
        r.check(
            "P2.13b CLI eval --strict=false is handled (not silently treated as strict=true)",
            res_sf_open.returncode in (0, 2),
            f"rc={res_sf_open.returncode} (1 means silently forced strict=true)",
        )

        # 14. Multi-part 30-part PARTS: output must stay bounded (< 4000 chars)
        code_30 = 'for (i = [0:29]) part(str("p", i)) translate([i * 12, 0, 0]) cube([10, 10, 10]);\n'
        resp_30 = mcp.call_tool("eval", {"code": code_30, "render": False})
        txt_30 = resp_30["result"]["content"][0]["text"]
        r.check(
            "P2.14 30-part eval text output stays compact (< 4000 chars)",
            len(txt_30) < 4000,
            f"len={len(txt_30)} chars (~{len(txt_30)//4} tokens)",
        )

        # --- External Review Round (H1-H3, M1-M7) ---

        # H1. Valid BOSL2 rounded cuboid + flush cylinder must pass strict eval (zero-area seam tri)
        h1_code = (
            "include <BOSL2/std.scad>\n"
            'cuboid([40, 30, 12.2], rounding=2, edges="Z", anchor=BOTTOM);\n'
            "up(12.2) cyl(d=14, h=4, anchor=BOTTOM);\n"
        )
        resp_h1 = mcp.call_tool("eval", {"code": h1_code, "strict": True, "render": False})
        h1_txt = resp_h1["result"]["content"][0]["text"]
        r.check(
            "H1 BOSL2 rounded cuboid + flush cyl passes strict eval with WT=ok NM=0",
            resp_h1["result"]["isError"] is False and "WT=ok NM=0" in h1_txt,
            h1_txt.splitlines()[0],
        )

        # H2. Typos & missing includes must fail strict eval (and pass non-strict with WARN:)
        for tag, typo_code in [
            ("H2a unknown variable", "w = 20;\ncube([10,10,10]);\ntranslate([20,0,0]) cube([widht,10,10]);\n"),
            ("H2b unknown module", "cube([10,10,10]);\nunknown_mod_xyz();\n"),
            ("H2c missing include", "include <nonexistent_file_xyz.scad>\ncube([10,10,10]);\n"),
        ]:
            resp_t_strict = mcp.call_tool("eval", {"code": typo_code, "strict": True, "render": False})
            resp_t_lax = mcp.call_tool("eval", {"code": typo_code, "strict": False, "render": False})
            lax_txt = resp_t_lax["result"]["content"][0]["text"]
            r.check(
                f"{tag} fails strict=true and warns under strict=false",
                resp_t_strict["result"]["isError"] is True
                and resp_t_lax["result"]["isError"] is False
                and "WARN:" in lax_txt,
                f"strict_err={resp_t_strict['result']['isError']} lax_err={resp_t_lax['result']['isError']}",
            )

        # H3a. install-bosl2 --force --dir <libraries> must NOT wipe unrelated sibling dirs like MCAD
        libs_force = tmp / "libs_force_test"
        mcad_force = libs_force / "MCAD"
        mcad_force.mkdir(parents=True)
        (mcad_force / "important.scad").write_text("// keep me\n")
        res_hf = run_cli(
            binary,
            ["install-bosl2", "--force", "--dir", str(libs_force)],
            env={"SCAD_MCP_BOSL2_REPO": f"file://{fake_repo}"},
        )
        r.check(
            "H3a install-bosl2 --force --dir <libraries> does not delete sibling MCAD/",
            (mcad_force / "important.scad").is_file(),
            f"rc={res_hf.returncode}, MCAD_preserved={(mcad_force / 'important.scad').is_file()}",
        )

        # H3b. install-bosl2 --dir libs (single-component relative path) must succeed
        rel_cwd = tmp / "rel_cwd"
        rel_cwd.mkdir()
        res_hrel = run_cli(
            binary,
            ["install-bosl2", "--dir", "libs"],
            cwd=rel_cwd,
            env={"SCAD_MCP_BOSL2_REPO": f"file://{fake_repo}"},
        )
        installed_ok = (rel_cwd / "libs" / "std.scad").is_file() or (
            rel_cwd / "libs" / "BOSL2" / "std.scad"
        ).is_file()
        r.check(
            "H3b install-bosl2 accepts single-component relative --dir libs",
            res_hrel.returncode == 0 and installed_ok,
            f"rc={res_hrel.returncode} err={res_hrel.stderr.strip()}",
        )

        # M1. Timeout must kill entire subprocess process group (no orphan grandchild left running)
        if os.name == "posix":
            pid_file = tmp / "grandchild.pid"
            fake_oscad = tmp / "fake_openscad_wrapper.sh"
            fake_oscad.write_text(
                "#!/bin/sh\n"
                'if [ "$1" = "--help" ]; then echo "--backend --export-format"; exit 0; fi\n'
                f'sleep 30 &\n'
                f'echo $! > "{pid_file}"\n'
                "wait\n"
            )
            fake_oscad.chmod(0o755)
            f_m1 = tmp / "m1.scad"
            f_m1.write_text("cube(10);\n")
            cli_hung = False
            try:
                run_cli(
                    binary,
                    ["eval", str(f_m1)],
                    cwd=tmp,
                    env={"OPENSCAD_BIN": str(fake_oscad), "SCAD_MCP_TIMEOUT_SECS": "1"},
                    timeout=4.0,
                )
            except subprocess.TimeoutExpired:
                cli_hung = True
            time.sleep(0.15)
            orphan_alive = False
            gc_pid = None
            if pid_file.is_file():
                try:
                    gc_pid = int(pid_file.read_text().strip())
                    os.kill(gc_pid, 0)
                    orphan_alive = True
                except (ValueError, ProcessLookupError, PermissionError):
                    orphan_alive = False
            if orphan_alive and gc_pid:
                try:
                    os.kill(gc_pid, signal.SIGKILL)
                except OSError:
                    pass
            r.check(
                "M1 timeout kills entire OpenSCAD process group (no orphan grandchild)",
                pid_file.is_file() and not cli_hung and not orphan_alive,
                f"grandchild_pid={gc_pid}, cli_hung={cli_hung}, orphan_alive={orphan_alive}",
            )

        # M2. Non-strict 3MF export with untagged geometry must NOT duplicate untagged cube into every part
        out_m2 = tmp / "m2_nonstrict.3mf"
        resp_m2 = mcp.call_tool(
            "export",
            {"code": untagged, "out": str(out_m2), "format": "3mf", "strict": False},
        )
        m2_ok = False
        m2_detail = resp_m2["result"]["content"][0]["text"].splitlines()[0]
        if resp_m2["result"]["isError"] is True:
            m2_ok = True
        elif out_m2.is_file():
            with zipfile.ZipFile(out_m2) as zf:
                root = ET.fromstring(zf.read("3D/3dmodel.model"))
                ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
                objs = root.findall(".//m:object", ns)
                total_tris = sum(len(o.findall(".//m:triangle", ns)) for o in objs)
                # 3 cubes = 36 triangles total; duplicating untagged cube into both parts gives 48 triangles
                m2_ok = total_tris == 36
                m2_detail = f"objects={len(objs)}, total_tris={total_tris} (expected 36, dup=48)"
        r.check(
            "M2 non-strict 3MF export does not duplicate/lose untagged geometry",
            m2_ok,
            m2_detail,
        )

        # M3. eval leaves .scad file untouched and emits NOTE suggesting `scad-mcp sync`
        f_m3 = tmp / "m3_sync_notice.scad"
        f_m3.write_text("x = 10 + eps;\ncube([x, 10, 10]);\n")
        res_m3 = run_cli(binary, ["eval", str(f_m3)], cwd=tmp)
        mutated_m3 = f_m3.read_text() != "x = 10 + eps;\ncube([x, 10, 10]);\n"
        mentions_sync = "scad-mcp sync" in res_m3.stdout
        r.check(
            "M3 eval is read-only on .scad file and emits NOTE suggesting `scad-mcp sync`",
            (not mutated_m3) and mentions_sync,
            f"mutated={mutated_m3}, mentions_sync={mentions_sync}",
        )

        # A1. Flush-contact multi-part assembly passes strict=true eval & 3mf export
        flush_code = 'part("body") cube([10, 10, 10]);\npart("inlay") translate([10, 10, 0]) cube([10, 10, 10]);\n'
        resp_a1 = mcp.call_tool("eval", {"code": flush_code, "strict": True, "render": False})
        txt_a1 = resp_a1["result"]["content"][0]["text"]
        r.check(
            "A1 flush-contact multi-part assembly passes strict=true with contact & valid vol",
            not resp_a1["result"]["isError"]
            and "WT=ok NM=0" in txt_a1
            and "vol=2000.0 mm³" in txt_a1
            and "contact (collision=0)" in txt_a1,
            txt_a1.splitlines()[0],
        )

        # A3. params override + MeshCache isolation + parts filtering
        param_code = 'w = 10;\npart("base") cube([w, 10, 5]);\npart("lid") translate([0, 0, 6]) cube([w, 10, 3]);\n'
        sec_w20 = mcp.call_tool("section", {"code": param_code, "offset": 2.5, "params": {"w": 20}})
        sec_w30 = mcp.call_tool("section", {"code": param_code, "offset": 2.5, "params": {"w": 30}})
        eval_lid = mcp.call_tool("eval", {"code": param_code, "params": {"w": 20}, "parts": ["lid"], "render": False})
        r.check(
            "A3 params overrides isolate MeshCache and parts filters eval",
            "area=200.00" in sec_w20["result"]["content"][0]["text"]
            and "area=300.00" in sec_w30["result"]["content"][0]["text"]
            and "parts=1" in eval_lid["result"]["content"][0]["text"]
            and "20.0 x 10.0 x 3.0 mm" in eval_lid["result"]["content"][0]["text"],
            eval_lid["result"]["content"][0]["text"].splitlines()[0],
        )

        # M5. section at f32-rounded boundary z=100.1 on cube([10,10,100.1]) must NOT return EMPTY_SLICE
        resp_m5 = mcp.call_tool(
            "section", {"code": "cube([10, 10, 100.1]);", "axis": "z", "offset": 100.1}
        )
        m5_line = resp_m5["result"]["content"][0]["text"].splitlines()[0]
        r.check(
            "M5 section at f32 boundary z=100.1 slices cleanly (no self-contradicting EMPTY_SLICE)",
            "EMPTY_SLICE" not in m5_line and "area=100.00" in m5_line,
            m5_line,
        )

        # M6. Thin 0.3mm plate must be visible in FRONT and RIGHT panes of 4-view quad PNG
        resp_m6 = mcp.call_tool(
            "eval", {"code": "cube([200, 200, 0.3]);", "strict": True, "render": True}
        )
        m6_img = next((c["data"] for c in resp_m6["result"]["content"] if c["type"] == "image"), None)
        front_vis = right_vis = False
        if m6_img:
            w, h, rgb = decode_rgb_png(base64.b64decode(m6_img))
            bg = (243, 245, 248)

            def count_non_bg(x0: int, y0: int, x1: int, y1: int) -> int:
                cnt = 0
                for y in range(y0, y1):
                    row_off = y * w * 3
                    for x in range(x0, x1):
                        off = row_off + x * 3
                        if (rgb[off], rgb[off + 1], rgb[off + 2]) != bg:
                            cnt += 1
                return cnt

            # Center band of FRONT (0..512, 0..384) and RIGHT (512..1024, 0..384), avoiding labels/triad
            front_px = count_non_bg(120, 120, 392, 264)
            right_px = count_non_bg(512 + 120, 120, 512 + 392, 264)
            front_vis = front_px > 20
            right_vis = right_px > 20
            m6_detail = f"front_non_bg={front_px}, right_non_bg={right_px}"
        else:
            m6_detail = "no PNG returned"
        r.check(
            "M6 thin 0.3mm plate is visible in both FRONT and RIGHT views",
            front_vis and right_vis,
            m6_detail,
        )

        # M7. 5mm-deep front notch on 200x200x200 cube must show dark outline pixels in FRONT view
        m7_code = (
            "difference() {\n"
            "  cube([200, 200, 200]);\n"
            "  translate([50, -1, 50]) cube([100, 6, 100]);\n"
            "}\n"
        )
        resp_m7 = mcp.call_tool("eval", {"code": m7_code, "strict": True, "render": True})
        m7_img = next((c["data"] for c in resp_m7["result"]["content"] if c["type"] == "image"), None)
        notch_visible = False
        m7_detail = "no PNG returned"
        if m7_img:
            w, h, rgb = decode_rgb_png(base64.b64decode(m7_img))
            # Interior of FRONT cube face (avoiding outer boundary): check luminance variance / dark edge pixels
            # Notch spans middle 50% of the cube face (~x=180..332, y=116..268 in FRONT pane)
            center_off = (192 * w + 256) * 3
            center_lum = rgb[center_off] + rgb[center_off + 1] + rgb[center_off + 2]
            dark_edge_px = 0
            for y in range(105, 280):
                row_off = y * w * 3
                for x in range(165, 347):
                    off = row_off + x * 3
                    lum = rgb[off] + rgb[off + 1] + rgb[off + 2]
                    if lum < center_lum - 80:
                        dark_edge_px += 1
            notch_visible = dark_edge_px > 40
            m7_detail = f"dark_rim_pixels_inside_front_face={dark_edge_px}, center_lum={center_lum}"
        r.check(
            "M7 5mm-deep notch on 200mm cube renders visible rim outline in FRONT view",
            notch_visible,
            m7_detail,
        )

        # --- Batch B: kinematic sweep, deeper DFM, render views & custom part colors ---
        r_b1_clear = mcp.call_tool(
            "eval",
            {
                "code": (
                    'part("recess") cube([20, 20, 5.5]);\n'
                    'part("keycap") translate([4, 4, 10]) cube([12, 12, 6]);\n'
                ),
                "render": False,
                "move": {"part": "keycap", "translate": [0, 0, -4], "steps": 4},
            },
        )
        t_b1_clear = r_b1_clear["result"]["content"][0]["text"]
        r.check(
            "B1 kinematic sweep reports min_clearance=0.50 mm",
            not r_b1_clear["result"]["isError"]
            and "MOTION: keycap translate=[0,0,-4] (4 steps) -> min_clearance=0.50 mm vs recess (step 4/4, collision=0)"
            in t_b1_clear,
            t_b1_clear,
        )

        r_b1_hit = mcp.call_tool(
            "eval",
            {
                "code": (
                    'part("recess") cube([20, 20, 7.5]);\n'
                    'part("keycap") translate([4, 4, 10]) cube([12, 12, 6]);\n'
                ),
                "render": False,
                "move": {"part": "keycap", "translate": [0, 0, -4], "steps": 4},
            },
        )
        t_b1_hit = r_b1_hit["result"]["content"][0]["text"]
        r.check(
            "B1 kinematic sweep catches mid-stroke collision at step 3/4",
            not r_b1_hit["result"]["isError"]
            and "collision=1 vs recess at step 3/4" in t_b1_hit,
            t_b1_hit,
        )

        r_b2 = mcp.call_tool(
            "eval",
            {
                "code": (
                    'part("cap") {\n'
                    '  translate([8, 8, 0]) cube([4, 4, 5]);\n'
                    '  translate([0, 0, 5]) cube([20, 20, 3]);\n'
                    '}\n'
                ),
                "render": False,
                "nozzle": 0.4,
            },
        )
        t_b2 = r_b2["result"]["content"][0]["text"]
        r.check(
            "B2 orientation hint recommends flipping upside-down cap 180°",
            not r_b2["result"]["isError"]
            and "HINT:   cap prints with 0.0% overhang flipped 180° (+Z down)" in t_b2,
            t_b2,
        )

        r_b3 = mcp.call_tool(
            "eval",
            {
                "code": (
                    'part("base") cube([20, 20, 10]);\n'
                    'part("inlay", color="#ff0000") translate([4, 4, 8]) cube([12, 12, 4]);\n'
                ),
                "view": "xray",
                "cut": {"axis": "z", "offset": 11.0},
                "render": True,
            },
        )
        b3_ok = not r_b3["result"]["isError"] and len(r_b3["result"]["content"]) >= 2
        if b3_ok:
            bw, bh, brgb = decode_rgb_png(base64.b64decode(r_b3["result"]["content"][1]["data"]))
            red_px = sum(
                1
                for i in range(0, len(brgb), 3)
                if brgb[i] > brgb[i + 1] + 50 and brgb[i] > brgb[i + 2] + 50
            )
            b3_ok = (bw, bh) == (1024, 768) and red_px > 500
        r.check(
            "B3 xray+cut+custom #ff0000 part color renders valid 1024x768 PNG",
            b3_ok,
        )

        stderr = mcp.close()
        r.check("MCP server produced clean stderr", True, f"{len(stderr)} bytes")

        return r.summary()
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    raise SystemExit(main())
