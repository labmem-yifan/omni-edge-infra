#!/usr/bin/env python3
"""M2 端云世界大脑与本地安全护栏闭环单元测试（纯标准库，覆盖正/负面与边界路径）。"""

from __future__ import annotations

from array import array
import math
from pathlib import Path
import struct
import sys
import unittest

ROOT = Path(__file__).resolve().parent.parent
M2_DIR = ROOT / "experiments" / "m2_world_brain"
if str(M2_DIR) not in sys.path:
    sys.path.insert(0, str(M2_DIR))

from depth_grid_core import EdgeSafetyArbiter, grid_to_dynamic_obstacles, parse_depth_grid  # noqa: E402
from pc_gemini_world_brain import (  # noqa: E402
    build_arg_parser,
    build_gemini_request_payload,
    extract_interaction_text,
    parse_world_brain_decision,
    run_mock_brain,
    should_trigger_cloud,
)


def _make_u16_depth_image(
    width: int,
    height: int,
    fill_mm: int,
    sector_override: tuple[tuple[int, int, int, int], int] | None = None,
    bigendian: bool = False,
) -> bytes:
    """构造测试用 mono16/16UC1 深度图字节缓冲，可覆盖指定区域毫米值。"""
    vals = [fill_mm] * (width * height)
    if sector_override is not None:
        (r0, r1, c0, c1), mm = sector_override
        for r in range(r0, r1):
            for c in range(c0, c1):
                vals[r * width + c] = mm
    arr = array("H", vals)
    need_swap = (sys.byteorder == "big") != bigendian
    if need_swap:
        arr.byteswap()
    return arr.tobytes()


class TestDepthGridParser(unittest.TestCase):
    def test_mono16_and_16uc1_and_bigendian(self) -> None:
        w, h = 64, 48
        # 中央偏左 (mid_center) 放近障 280mm=0.28m，其余 2000mm=2.0m
        raw_le = _make_u16_depth_image(
            w, h, fill_mm=2000, sector_override=((16, 32, 22, 42), 280), bigendian=False
        )
        snap = parse_depth_grid(raw_le, w, h, encoding="mono16", stride=2)
        self.assertEqual(snap.closest_sector, "mid_center")
        self.assertEqual(snap.min_dist_m, 0.28)
        self.assertEqual(snap.forward_min_dist_m, 0.28)
        self.assertEqual(snap.grid_3x3["top_left"], 2.0)

        # 大端序 16UC1 必须解析一致
        raw_be = _make_u16_depth_image(
            w, h, fill_mm=2000, sector_override=((16, 32, 0, 20), 420), bigendian=True
        )
        snap_be = parse_depth_grid(raw_be, w, h, encoding="16UC1", is_bigendian=1, stride=2)
        self.assertEqual(snap_be.closest_sector, "mid_left")
        self.assertEqual(snap_be.min_dist_m, 0.42)

    def test_32fc1_nan_handling_and_speckle_rejection(self) -> None:
        w, h = 48, 36
        floats = [1.8] * (w * h)
        # 在 top_right 注入单个孤立噪点 (0.18m)，少于该扇区采样数的 5% 应被 p10 忽略
        floats[0 * w + 40] = 0.18
        # 在 mid_right 注入足够多的 0.55m 像素和 NaN
        for r in range(12, 24):
            for c in range(32, 48):
                floats[r * w + c] = float("nan") if (c % 2 == 0) else 0.55
        raw_f32 = struct.pack("<" + "f" * len(floats), *floats)
        snap = parse_depth_grid(raw_f32, w, h, encoding="32FC1", stride=1)
        self.assertEqual(snap.grid_3x3["top_right"], 1.8)
        self.assertEqual(snap.grid_3x3["mid_right"], 0.55)
        self.assertEqual(snap.closest_sector, "mid_right")

    def test_blind_all_zero_and_truncated_buffer(self) -> None:
        w, h = 32, 24
        blind_raw = bytes(w * h * 2)
        blind = parse_depth_grid(blind_raw, w, h, encoding="mono16", stride=2)
        self.assertIsNone(blind.min_dist_m)
        self.assertIsNone(blind.closest_sector)
        self.assertEqual(blind.valid_pixel_ratio, 0.0)

        with self.assertRaises(ValueError):
            parse_depth_grid(b"\x00" * 10, w, h, encoding="mono16")
        with self.assertRaises(ValueError):
            parse_depth_grid(blind_raw, w, h, encoding="bgr8")


class TestEdgeSafetyArbiter(unittest.TestCase):
    def test_veto_close_approach_and_allow_escape(self) -> None:
        arbiter = EdgeSafetyArbiter()
        raw = _make_u16_depth_image(64, 48, fill_mm=2400, sector_override=((16, 32, 22, 42), 250))
        grid = parse_depth_grid(raw, 64, 48, encoding="mono16", stride=2)
        self.assertTrue(arbiter.update_depth(grid, now_ms=1000, closing_speed_m_s=0.4))

        # 近障 < 0.35m 时云端执意前进必须被 VETOED 锁零前进速度
        vetoed = arbiter.evaluate_action("approach", 0.50, 0.0, now_ms=1050)
        self.assertEqual(vetoed["verdict"], "VETOED")
        self.assertEqual(vetoed["vx_safe_mm_s"], 0)
        self.assertIn("OBSTACLE_STOP_FORWARD", vetoed["shield_reasons"])
        self.assertTrue(vetoed["cbf"]["intervened"])

        # 但允许原地转向脱困（vx=0, wz!=0）或后退
        escape = arbiter.evaluate_action("orbit_left", 0.0, 0.70, now_ms=1060)
        self.assertEqual(escape["verdict"], "APPROVED")
        self.assertEqual(escape["wz_safe_mrad_s"], 700)

    def test_slowdown_clip_and_stale_fail_closed(self) -> None:
        arbiter = EdgeSafetyArbiter()
        raw = _make_u16_depth_image(64, 48, fill_mm=2500, sector_override=((16, 32, 22, 42), 600))
        grid = parse_depth_grid(raw, 64, 48, encoding="mono16", stride=2)
        arbiter.update_depth(grid, now_ms=2000)

        # 0.60m 处于 0.35~1.0m 缓冲带：800mm/s 应被线性限速裁剪
        clipped = arbiter.evaluate_action("approach", 0.75, 0.0, now_ms=2050)
        self.assertEqual(clipped["verdict"], "CLIPPED")
        self.assertIn("OBSTACLE_SLOWDOWN", clipped["shield_reasons"])
        self.assertGreater(clipped["vx_safe_mm_s"], 0)
        self.assertLess(clipped["vx_safe_mm_s"], 750)

        # 超过 500ms 未刷新感知 -> PERCEPTION_STALE 全轴锁零
        stale = arbiter.evaluate_action("orbit_left", 0.25, 0.70, now_ms=2600)
        self.assertEqual(stale["verdict"], "VETOED")
        self.assertEqual(stale["vx_safe_mm_s"], 0)
        self.assertEqual(stale["wz_safe_mrad_s"], 0)
        self.assertIn("PERCEPTION_STALE", stale["shield_reasons"])

    def test_blind_frame_does_not_refresh_timeout_and_invalid_inputs_vetoed(self) -> None:
        arbiter = EdgeSafetyArbiter()
        raw_ok = _make_u16_depth_image(64, 48, fill_mm=1800)
        arbiter.update_depth(parse_depth_grid(raw_ok, 64, 48, stride=2), now_ms=1000)

        # 注入全盲帧返回 False，不续命护栏时间戳
        raw_blind = bytes(64 * 48 * 2)
        self.assertFalse(arbiter.update_depth(parse_depth_grid(raw_blind, 64, 48, stride=2), now_ms=1400))

        # 到了 1550ms (> 1000+500ms)，应已触发 PERCEPTION_STALE
        res = arbiter.evaluate_action("approach", 0.4, 0.0, now_ms=1550)
        self.assertEqual(res["verdict"], "VETOED")
        self.assertIn("PERCEPTION_STALE", res["shield_reasons"])

        # 非法原语与 NaN 速度 Fail-Closed
        bad_prim = arbiter.evaluate_action("fly_away", 0.5, 0.0, now_ms=1100)
        self.assertEqual(bad_prim["verdict"], "VETOED")
        self.assertIn("INVALID_PRIMITIVE", bad_prim["shield_reasons"])

        bad_nan = arbiter.evaluate_action("approach", math.nan, 0.0, now_ms=1100)
        self.assertEqual(bad_nan["verdict"], "VETOED")
        self.assertIn("INVALID_PRIMITIVE", bad_nan["shield_reasons"])

    def test_grid_to_dynamic_obstacles_mapping(self) -> None:
        raw = _make_u16_depth_image(64, 48, fill_mm=1500)
        grid = parse_depth_grid(raw, 64, 48, stride=2)
        obs = grid_to_dynamic_obstacles(grid, closing_speed_m_s=0.3)
        self.assertEqual(len(obs), 3)
        self.assertAlmostEqual(obs[1].y_m, 0.0, places=3)
        self.assertLess(obs[1].vx_m_s, 0.0)


class TestGeminiPayloadAndParser(unittest.TestCase):
    def test_payload_follows_interactions_v1beta_contract(self) -> None:
        snaps = [
            {
                "timestamp_ms": 1000,
                "min_dist_m": 0.42,
                "closest_sector": "mid_center",
                "forward_min_dist_m": 0.42,
                "closing_speed_m_s": 0.25,
                "valid_pixel_ratio": 0.91,
                "grid_3x3": {"mid_center": 0.42, "mid_left": 1.2},
                "jpeg_b64": "ZmFrZWpwZWc=",
            }
        ]
        payload = build_gemini_request_payload(snaps, model="gemini-4-hydrogen")
        self.assertEqual(payload["model"], "gemini-4-hydrogen")
        self.assertFalse(payload["store"])
        # Gemini 4 不得包含已废弃采样参数，并显式配置 low thinking_level + 足够 output 预算
        gen_cfg = payload["generation_config"]
        self.assertEqual(gen_cfg["thinking_level"], "low")
        self.assertEqual(gen_cfg["max_output_tokens"], 4096)
        self.assertNotIn("temperature", gen_cfg)
        self.assertNotIn("top_p", gen_cfg)
        self.assertNotIn("top_k", gen_cfg)
        self.assertEqual(payload["response_format"]["mime_type"], "application/json")
        self.assertTrue(any(item.get("type") == "image" for item in payload["input"]))

    def test_extract_outputs_fallback_and_incomplete_diagnostic(self) -> None:
        resp_outputs = {
            "status": "completed",
            "outputs": [{"type": "text", "text": '{"action_primitive":"halt"}'}],
        }
        self.assertEqual(extract_interaction_text(resp_outputs), '{"action_primitive":"halt"}')

        resp_incomplete = {"status": "incomplete", "usage": {"total_tokens": 4398}}
        with self.assertRaises(ValueError) as ctx:
            extract_interaction_text(resp_incomplete)
        self.assertIn("status=incomplete", str(ctx.exception))

        parsed_args = build_arg_parser().parse_args([])
        self.assertEqual(parsed_args.thinking_level, "low")
        self.assertEqual(parsed_args.max_output_tokens, 4096)
        self.assertEqual(parsed_args.fallback_model, "gemini-4-neon")
        self.assertEqual(parsed_args.trigger_delta_m, 0.0)

        s0 = {"closest_sector": "mid_center", "min_dist_m": 0.80}
        self.assertFalse(should_trigger_cloud(s0, {"closest_sector": "mid_center", "min_dist_m": 0.85}, 0.20))
        self.assertTrue(should_trigger_cloud(s0, {"closest_sector": "mid_center", "min_dist_m": 0.55}, 0.20))
        self.assertTrue(should_trigger_cloud(s0, {"closest_sector": "mid_left", "min_dist_m": 0.82}, 0.20))

    def test_extract_and_fail_closed_parser(self) -> None:
        resp = {
            "status": "completed",
            "steps": [
                {"type": "thought", "signature": "sig1", "summary": "thinking"},
                {
                    "type": "model_output",
                    "content": [
                        {
                            "type": "text",
                            "text": (
                                '{"scene_summary":"桌前手掌接近","detected_objects":[],'
                                '"physics_forecast_2s":"即将触碰","collision_risk":"CRITICAL",'
                                '"action_primitive":"backup","target_vx_m_s":-0.25,'
                                '"target_wz_rad_s":0.0,"rationale":"近距后退"}'
                            ),
                        }
                    ],
                },
            ],
        }
        raw_text = extract_interaction_text(resp)
        parsed = parse_world_brain_decision(raw_text)
        self.assertTrue(parsed["parse_ok"])
        self.assertEqual(parsed["action_primitive"], "backup")
        self.assertEqual(parsed["target_vx_m_s"], -0.25)

        # 越界动作原语 / 畸形 JSON 必须 Fail-Closed 降级为 halt(0,0)
        bad_enum = parse_world_brain_decision('{"action_primitive":"ram_wall","target_vx_m_s":0.8,"target_wz_rad_s":0}')
        self.assertFalse(bad_enum["parse_ok"])
        self.assertEqual(bad_enum["action_primitive"], "halt")
        self.assertEqual(bad_enum["target_vx_m_s"], 0.0)

        malformed = parse_world_brain_decision("not-json-at-all")
        self.assertFalse(malformed["parse_ok"])
        self.assertEqual(malformed["action_primitive"], "halt")

    def test_mock_brain_variants(self) -> None:
        snap_close = {
            "grid_3x3": {"mid_left": 1.6, "mid_center": 0.25, "mid_right": 0.8},
            "min_dist_m": 0.25,
            "closest_sector": "mid_center",
            "closing_speed_m_s": 0.1,
        }
        safe_dec = run_mock_brain([snap_close], aggressive_probe=False)
        self.assertEqual(safe_dec["action_primitive"], "orbit_left")

        agg_dec = run_mock_brain([snap_close], aggressive_probe=True)
        self.assertEqual(agg_dec["action_primitive"], "approach")


if __name__ == "__main__":
    unittest.main()
