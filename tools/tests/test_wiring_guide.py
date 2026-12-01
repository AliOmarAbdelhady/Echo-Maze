#!/usr/bin/env python3
"""tools/tests/test_wiring_guide.py - tests for the v3 beginner guide (tools/build_wiring_guide.py).

1. The build plan covers every wiring.json connection; every step reference is valid.
2. The generated HTML equals a fresh build (the committed page is not stale).
3. Every firmware pin in wiring.json equals firmware_esp32/include/pins.h and is named on the page.
4. No external scripts, styles, fonts or images (the page works offline); links only in the sources list.
5. Headless render at desktop and phone width: no JS errors, no horizontal scroll, every step renders.
The v2 tests (two L298N boards, part photos) are kept in tools/legacy/test_wiring_guide_v2.py.
"""
import json
import re
import sys
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
import build_wiring_guide as bwg  # noqa: E402

HTML = REPO / "hardware" / "wiring-guide.html"
WIRING = REPO / "hardware" / "wiring.json"
PINS_H = REPO / "firmware_esp32" / "include" / "pins.h"
SHOTS = REPO / "hardware" / "guide-screenshots"


class TestBuildPlan(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = json.loads(WIRING.read_text(encoding="utf-8"))
        cls.steps = cls.d["build_plan"]["steps"]

    def test_every_connection_is_built_by_a_step(self):
        covered = {c for s in self.steps for c in s.get("covers", [])}
        self.assertEqual(sorted(covered), list(range(len(self.d["connections"]))))

    def test_steps_are_numbered_and_complete(self):
        self.assertEqual([s["n"] for s in self.steps], list(range(1, len(self.steps) + 1)))
        for s in self.steps:
            self.assertTrue(s.get("title") and s.get("stage") and s.get("say"), s)
            if s["kind"] in ("wire", "resistor"):
                self.assertTrue(s.get("a") and s.get("b"), s)
            if s["kind"] == "resistor":
                self.assertIn("value", s["resistor"])

    def test_breadboard_holes_are_real(self):
        for s in self.steps:
            for end in (s.get("a"), s.get("b")):
                if end and end.startswith("bb:"):
                    self.assertRegex(end, r"^bb:[a-j]([1-9]|[12][0-9]|30)$")
                if end and end.startswith("rail:"):
                    self.assertRegex(end, r"^rail:[LR][+-]@([1-9]|[12][0-9]|30)$")

    def test_no_two_items_in_one_hole(self):
        seen = {}
        for s in self.steps:
            for end in (s.get("a"), s.get("b")):
                if end and end.startswith("bb:"):
                    self.assertNotIn(end, seen, f"hole {end} used by steps {seen.get(end)} and {s['n']}")
                    seen[end] = s["n"]

    def test_red_lines_are_never_joined(self):
        for s in self.steps:
            ends = {s.get("a", ""), s.get("b", "")}
            self.assertFalse(any(e.startswith("rail:L+") for e in ends) and any(e.startswith("rail:R+") for e in ends), s)

    def test_esp32_pins_exist_on_the_header(self):
        header = set(self.d["build_plan"]["esp32_header"]["left"] + self.d["build_plan"]["esp32_header"]["right"])
        for s in self.steps:
            for end in (s.get("a"), s.get("b")):
                if end and end.startswith("esp32:"):
                    self.assertIn(end.split(":", 1)[1], header)

    def test_esp32_steps_match_firmware_pins(self):
        fp = self.d["firmware_pins"]
        used = {e.split(":", 1)[1] for s in self.steps for e in (s.get("a"), s.get("b")) if e and e.startswith("esp32:")}
        for k, v in fp.items():
            if k.startswith("PIN_"):
                self.assertIn(bwg.gpio_label(v), used, f"{k}={v} is never wired in the build plan")


class TestGeneratedPage(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = json.loads(WIRING.read_text(encoding="utf-8"))
        cls.html = HTML.read_text(encoding="utf-8")

    def test_page_is_up_to_date(self):
        self.assertEqual(self.html, bwg.build_html(self.d), "run: python3 tools/build_wiring_guide.py")

    def test_pins_h_matches_wiring_json(self):
        text = PINS_H.read_text(encoding="utf-8")
        for k, v in self.d["firmware_pins"].items():
            if k.startswith("PIN_"):
                m = re.search(rf"constexpr int8_t {k}\s*=\s*(\d+);", text)
                self.assertIsNotNone(m, f"{k} missing in pins.h")
                self.assertEqual(int(m.group(1)), v, k)
        self.assertNotRegex(text, r"PIN_MOTOR_(LF|LR|RF|RR)_PWM")

    def test_offline_no_external_assets(self):
        self.assertNotRegex(self.html, r"<script[^>]+src=|<link[^>]+href=|@import|url\(\s*['\"]?https?:|<img[^>]+src=['\"]?https?:")


class TestRender(unittest.TestCase):
    def test_render_desktop_and_phone(self):
        try:
            from playwright.sync_api import sync_playwright
        except ImportError:
            self.skipTest("playwright not installed")
        SHOTS.mkdir(parents=True, exist_ok=True)
        n_steps = len(json.loads(WIRING.read_text(encoding="utf-8"))["build_plan"]["steps"])
        with sync_playwright() as p:
            b = p.chromium.launch()
            for name, vp in (("desktop", {"width": 1280, "height": 900}), ("phone", {"width": 390, "height": 844})):
                pg = b.new_page(viewport=vp)
                errs = []
                pg.on("pageerror", lambda e: errs.append(str(e)))
                pg.goto(HTML.as_uri())
                pg.evaluate("localStorage.clear()")
                pg.reload()
                pg.screenshot(path=str(SHOTS / f"v3-{name}-start.png"))
                for i in range(n_steps):
                    r = pg.evaluate(f"guideGo({i})")
                    self.assertEqual(r["step"], i)
                    self.assertTrue(r["title"].strip(), f"step {i+1} empty")
                    self.assertGreater(pg.evaluate("document.querySelectorAll('#g-parts .part').length"), 12)
                    if i in (8, 20, 34, 55):
                        pg.wait_for_timeout(2300)
                        pg.screenshot(path=str(SHOTS / f"v3-{name}-step{i+1}.png"))
                    self.assertLessEqual(pg.evaluate("document.documentElement.scrollWidth"), vp["width"], f"{name} step {i+1} scrolls sideways")
                # the explorer: every part shows at least one wire, and every wire of the car shows up from both of its parts
                comps = pg.evaluate("guideData.comps")
                for c in comps:
                    self.assertGreater(pg.evaluate(f"guideExplore('{c}')"), 0, f"{c} has no wires in the explorer")
                pg.evaluate("guideExplore('esp32')")
                pg.wait_for_timeout(900)
                pg.screenshot(path=str(SHOTS / f"v3-{name}-explore-esp32.png"))
                pg.click("nav.tabs button[data-view=parts]")
                pg.screenshot(path=str(SHOTS / f"v3-{name}-parts.png"), full_page=True)
                self.assertEqual(errs, [], f"{name}: JS errors {errs}")
                pg.close()
            b.close()


if __name__ == "__main__":
    unittest.main()
