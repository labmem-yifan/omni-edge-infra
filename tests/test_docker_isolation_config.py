"""RDK X5 三容器硬隔离配置、Dockerfile 与安装脚本的纯标准库正负向单元测试。"""

from __future__ import annotations

import ast
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DOCKER_DIR = ROOT / "docker"
if str(DOCKER_DIR) not in sys.path:
    sys.path.insert(0, str(DOCKER_DIR))

import verify_compose_isolation as vci  # noqa: E402

VALID_COMPOSE_BASE = """\
services:
  rt-gateway:
    image: omni-edge-infra/ros2-gateway:rdkx5-humble
    cpuset: "6-7"
    mem_limit: 512m
    memswap_limit: 512m
    shm_size: 64m
    network_mode: host
    cap_add:
      - NET_ADMIN
      - SYS_NICE
    ulimits:
      memlock:
        soft: 268435456
        hard: 268435456
    volumes:
      - ..:/workspace:ro

  ai-perception:
    image: omni-edge-infra/tros-perception:rdkx5-humble
    cpuset: "2-5"
    mem_limit: 3g
    memswap_limit: 3g
    shm_size: 512m
    devices:
      - /dev/ion:/dev/ion
      - /dev/bpu:/dev/bpu
      - /dev/bpu_core0:/dev/bpu_core0
    volumes:
      - /opt/tros/humble:/opt/tros/humble:ro
      - /userdata/.roslog:/userdata/.roslog

  ops-agent:
    image: omni-edge-infra/ops-agent:rdkx5-humble
    cpuset: "0-1"
    cpu_shares: 256
    mem_limit: 1g
    memswap_limit: 1g
    shm_size: 128m
    volumes:
      - ..:/workspace:ro
      - ../blackbox_dumps:/data/blackbox
"""


class DockerIsolationConfigTests(unittest.TestCase):
    def test_real_compose_passes_all_six_invariants_and_exact_specs(self) -> None:
        compose_path = DOCKER_DIR / "docker-compose.rdkx5.yml"
        self.assertTrue(compose_path.is_file())

        report = vci.verify_compose_file(compose_path)
        self.assertTrue(report.passed, f"真实编排校验失败: {report.violations}")
        self.assertEqual(len(report.checks), 6)
        self.assertTrue(all(c.passed for c in report.checks))

        # 同步校验 CLI 退出码与 JSON 输出
        proc = subprocess.run(
            [sys.executable, "-B", str(DOCKER_DIR / "verify_compose_isolation.py"), "--file", str(compose_path), "--json"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr or proc.stdout)

        doc = vci.parse_compose_yaml(compose_path.read_text(encoding="utf-8"))
        services = doc["services"]

        rt = services["rt-gateway"]
        self.assertEqual(rt["cpuset"], "6-7")
        self.assertEqual(rt["mem_limit"], "512m")
        self.assertEqual(rt["memswap_limit"], "512m")
        self.assertEqual(rt["shm_size"], "64m")
        self.assertEqual(rt["cap_add"], ["NET_ADMIN", "SYS_NICE"])
        self.assertEqual(rt["ulimits"]["memlock"], {"soft": 268435456, "hard": 268435456})

        ai = services["ai-perception"]
        self.assertEqual(ai["cpuset"], "2-5")
        self.assertEqual(ai["mem_limit"], "3g")
        self.assertEqual(ai["memswap_limit"], "3g")
        self.assertEqual(ai["shm_size"], "512m")
        self.assertNotIn("ipc", ai)
        self.assertEqual(
            ai["devices"],
            ["/dev/ion:/dev/ion", "/dev/bpu:/dev/bpu", "/dev/bpu_core0:/dev/bpu_core0"],
        )
        self.assertIn("/opt/tros/humble:/opt/tros/humble:ro", ai["volumes"])
        self.assertIn("/userdata/.roslog:/userdata/.roslog", ai["volumes"])

        ops = services["ops-agent"]
        self.assertEqual(ops["cpuset"], "0-1")
        self.assertEqual(ops["cpu_shares"], 256)
        self.assertEqual(ops["mem_limit"], "1g")
        self.assertEqual(ops["memswap_limit"], "1g")
        self.assertEqual(ops["shm_size"], "128m")
        self.assertIn("../blackbox_dumps:/data/blackbox", ops["volumes"])

    def test_negative_overlapping_cpusets_rejected(self) -> None:
        bad_yaml = VALID_COMPOSE_BASE.replace('cpuset: "2-5"', 'cpuset: "2-6"')
        report = vci.audit_compose_dict(vci.parse_compose_yaml(bad_yaml))
        self.assertFalse(report.passed)
        failed = {c.name for c in report.checks if not c.passed}
        self.assertIn("disjoint_cpusets", failed)

    def test_negative_ipc_lock_capability_rejected(self) -> None:
        bad_yaml = VALID_COMPOSE_BASE.replace("      - SYS_NICE", "      - SYS_NICE\n      - IPC_LOCK")
        report = vci.audit_compose_dict(vci.parse_compose_yaml(bad_yaml))
        self.assertFalse(report.passed)
        failed = {c.name for c in report.checks if not c.passed}
        self.assertIn("rt_gateway_memlock", failed)

    def test_negative_ipc_host_rejected(self) -> None:
        bad_yaml = VALID_COMPOSE_BASE.replace('    shm_size: 512m\n', '    shm_size: 512m\n    ipc: host\n')
        report = vci.audit_compose_dict(vci.parse_compose_yaml(bad_yaml))
        self.assertFalse(report.passed)
        failed = {c.name for c in report.checks if not c.passed}
        self.assertIn("no_host_ipc", failed)

    def test_negative_rt_gateway_mounting_blackbox_rejected(self) -> None:
        bad_yaml = VALID_COMPOSE_BASE.replace(
            "    volumes:\n      - ..:/workspace:ro",
            "    volumes:\n      - ..:/workspace:ro\n      - ../blackbox_dumps:/data/blackbox",
        )
        report = vci.audit_compose_dict(vci.parse_compose_yaml(bad_yaml))
        self.assertFalse(report.passed)
        failed = {c.name for c in report.checks if not c.passed}
        self.assertIn("rt_gateway_no_blackbox_mount", failed)

    def test_negative_missing_or_unbounded_memlock_rejected(self) -> None:
        no_ulimits = VALID_COMPOSE_BASE.replace(
            "    ulimits:\n      memlock:\n        soft: 268435456\n        hard: 268435456\n",
            "",
        )
        r1 = vci.audit_compose_dict(vci.parse_compose_yaml(no_ulimits))
        self.assertFalse(r1.passed)
        self.assertIn("rt_gateway_memlock", {c.name for c in r1.checks if not c.passed})

        unbounded = VALID_COMPOSE_BASE.replace("soft: 268435456\n        hard: 268435456", "soft: -1\n        hard: -1")
        r2 = vci.audit_compose_dict(vci.parse_compose_yaml(unbounded))
        self.assertFalse(r2.passed)
        self.assertIn("rt_gateway_memlock", {c.name for c in r2.checks if not c.passed})

        too_large = VALID_COMPOSE_BASE.replace(
            "soft: 268435456\n        hard: 268435456",
            "soft: 536870912\n        hard: 536870912",
        )
        r3 = vci.audit_compose_dict(vci.parse_compose_yaml(too_large))
        self.assertFalse(r3.passed)
        self.assertIn("rt_gateway_memlock", {c.name for c in r3.checks if not c.passed})

    def test_negative_ops_agent_cpu_shares_and_missing_service_rejected(self) -> None:
        high_shares = VALID_COMPOSE_BASE.replace("cpu_shares: 256", "cpu_shares: 512")
        r1 = vci.audit_compose_dict(vci.parse_compose_yaml(high_shares))
        self.assertFalse(r1.passed)
        self.assertIn("ops_agent_cpu_shares", {c.name for c in r1.checks if not c.passed})

        missing_shares = VALID_COMPOSE_BASE.replace("    cpu_shares: 256\n", "")
        r2 = vci.audit_compose_dict(vci.parse_compose_yaml(missing_shares))
        self.assertFalse(r2.passed)
        self.assertIn("ops_agent_cpu_shares", {c.name for c in r2.checks if not c.passed})

        # 验证 CLI 对违规文件返回非零退出码
        with tempfile.TemporaryDirectory() as tmp:
            bad_file = Path(tmp) / "bad-compose.yml"
            bad_file.write_text(high_shares, encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, "-B", str(DOCKER_DIR / "verify_compose_isolation.py"), "--file", str(bad_file)],
                cwd=ROOT,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(proc.returncode, 1)

    def test_verify_script_and_test_use_stdlib_only(self) -> None:
        local_allowed = {"verify_compose_isolation"}
        for py_path in (DOCKER_DIR / "verify_compose_isolation.py", Path(__file__).resolve()):
            tree = ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        root_mod = alias.name.split(".")[0]
                        self.assertIn(root_mod, sys.stdlib_module_names | local_allowed)
                elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                    root_mod = node.module.split(".")[0]
                    self.assertIn(root_mod, sys.stdlib_module_names | local_allowed)

    def test_dockerfile_and_install_script_contracts(self) -> None:
        dockerfile = DOCKER_DIR / "Dockerfile.rdkx5-runtime"
        self.assertTrue(dockerfile.is_file())
        df_text = dockerfile.read_text(encoding="utf-8")
        for required_tok in (
            "ubuntu:22.04",
            "python3",
            "iproute2",
            "can-utils",
            "stress-ng",
            "rt-tests",
            "curl",
            "/workspace",
            "/opt/tros/humble",
        ):
            self.assertIn(required_tok, df_text)

        install_sh = DOCKER_DIR / "install_docker_rdkx5.sh"
        self.assertTrue(install_sh.is_file())
        raw = install_sh.read_bytes()
        self.assertNotIn(b"\r", raw, "install_docker_rdkx5.sh 不允许包含 CRLF")
        sh_text = raw.decode("utf-8")
        for required_tok in (
            "#!/usr/bin/env bash\n",
            "set -euo pipefail",
            "--dry-run",
            "sunrise",
            "docker-compose-plugin",
            "json-file",
            "/sys/fs/cgroup/cgroup.controllers",
        ):
            self.assertIn(required_tok, sh_text)

        if os.name != "nt" and shutil.which("bash"):
            res = subprocess.run(
                ["bash", str(install_sh), "--dry-run"],
                cwd=ROOT,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, res.stderr or res.stdout)
            self.assertIn("[DRY-RUN]", res.stdout)


if __name__ == "__main__":
    unittest.main()
