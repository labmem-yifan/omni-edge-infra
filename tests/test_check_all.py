"""针对 tools/check_all.py 静态工程红线守卫的负面路径单元测试。"""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import check_all  # noqa: E402


class CheckAllGuardTests(unittest.TestCase):
    def test_rejects_crlf_shell_script(self) -> None:
        """含 CRLF 的 .sh 脚本必须被 check_shell_lf 拦截。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            sh_path = tmp_root / "docker" / "bad.sh"
            sh_path.parent.mkdir(parents=True)
            sh_path.write_bytes(b"#!/usr/bin/env bash\r\necho hi\r\n")

            ok, msg = check_all.check_shell_lf(tmp_root)
            self.assertFalse(ok)
            self.assertIn("bad.sh", msg)

    def test_rejects_third_party_import_in_core(self) -> None:
        """核心域引入未纳入标准库与仓内目录的第三方包（如 fastapi）必须被拦截。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            bad_py = tmp_root / "edge-ros2" / "omni_gateway" / "bad_node.py"
            bad_py.parent.mkdir(parents=True)
            (tmp_root / "edge-ros2" / "omni_gateway" / "__init__.py").write_text("", encoding="utf-8")
            bad_py.write_text("import fastapi\n", encoding="utf-8")

            ok, msg = check_all.check_core_stdlib_only(tmp_root)
            self.assertFalse(ok)
            self.assertIn("fastapi", msg)

    def test_rejects_blackbox_import_in_rt_gateway(self) -> None:
        """RT-Gateway 中引入黑匣子落盘或 ops_agent 模块必须被隔离检查拦截。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            gw_dir = tmp_root / "edge-ros2" / "omni_gateway"
            gw_dir.mkdir(parents=True)
            (gw_dir / "__init__.py").write_text("", encoding="utf-8")
            (gw_dir / "leak.py").write_text("from ops_agent import blackbox_writer\n", encoding="utf-8")

            ok, msg = check_all.check_rt_gateway_isolation(tmp_root)
            self.assertFalse(ok)
            self.assertIn("ops_agent.blackbox_writer", msg)

    def test_accepts_clean_temp_workspace(self) -> None:
        """纯标准库代码、仓内相互引用以及 LF .sh 脚本应当全部通过静态守卫。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            gw_dir = tmp_root / "edge-ros2" / "omni_gateway"
            gw_dir.mkdir(parents=True)
            (gw_dir / "__init__.py").write_text("", encoding="utf-8")
            (gw_dir / "proto.py").write_text("import struct\n", encoding="utf-8")
            (gw_dir / "clean_node.py").write_text("from omni_gateway.proto import struct\n", encoding="utf-8")

            sh_path = tmp_root / "docker" / "good.sh"
            sh_path.parent.mkdir(parents=True)
            sh_path.write_bytes(b"#!/usr/bin/env bash\necho ok\n")

            self.assertTrue(check_all.check_shell_lf(tmp_root)[0])
            self.assertTrue(check_all.check_core_stdlib_only(tmp_root)[0])
            self.assertTrue(check_all.check_rt_gateway_isolation(tmp_root)[0])


if __name__ == "__main__":
    unittest.main()
