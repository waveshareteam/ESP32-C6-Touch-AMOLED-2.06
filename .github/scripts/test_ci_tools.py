from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[2]
AUDIT_CONFIG = Path(os.environ.get("TEMPLATE_DIR", ".ci-template")) / "defaults/markdown-audit.json"


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Unable to load {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


markdown_policy = load_module(
    "markdown_policy", REPO_ROOT / ".github/scripts/check_markdown.py"
)


class MarkdownPolicyTests(unittest.TestCase):
    def test_current_repository_passes_exact_policy_command(self) -> None:
        result = subprocess.run(
            [
                sys.executable,
                str(REPO_ROOT / ".github/scripts/check_markdown.py"),
                "--all",
                "--config",
                str(AUDIT_CONFIG),
                "--format",
                "json",
            ],
            cwd=REPO_ROOT,
            check=False,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        self.assertEqual(result.returncode, 0, result.stderr or result.stdout)
        payload = json.loads(result.stdout)
        self.assertEqual(payload["findings"], 0)

    def test_homepage_contract_is_loaded_from_config(self) -> None:
        config = markdown_policy.load_policy_config(
            REPO_ROOT,
            AUDIT_CONFIG,
        )
        changed = json.loads(json.dumps(config))
        changed["homepage_pairs"][0]["required_h2_icons"] = ["❌"]
        findings = markdown_policy.homepage_findings(REPO_ROOT, changed)
        self.assertIn(
            "HOMEPAGE_H2_SEQUENCE_MISMATCH",
            {finding.code for finding in findings},
        )

    def test_product_homepage_policy_is_explicit(self) -> None:
        config = markdown_policy.load_policy_config(
            REPO_ROOT,
            AUDIT_CONFIG,
        )
        homepage = config["homepage_pairs"][0]
        self.assertEqual(homepage["profile"], "single-product")
        self.assertIn("hero_image", homepage["required_components"])
        self.assertIn("product", homepage["required_quick_links"])
        self.assertEqual(
            config["docs_only_allowed_patterns"],
            ["docs/images/*"],
        )

    def test_link_and_fragment_failures_are_reported(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "README.md"
            target = root / "GUIDE.md"
            source.write_text(
                "[missing](NOPE.md)\n[fragment](GUIDE.md#absent)\n",
                encoding="utf-8",
            )
            target.write_text("# Present\n", encoding="utf-8")
            findings = markdown_policy.link_findings(
                root, source, source.read_text(encoding="utf-8")
            )
            self.assertEqual(
                {finding.code for finding in findings},
                {"RELATIVE_LINK_MISSING", "RELATIVE_LINK_FRAGMENT_MISSING"},
            )

    def test_sensitive_shapes_are_reported_without_echoing_values(self) -> None:
        with tempfile.TemporaryDirectory() as temporary_directory:
            root = Path(temporary_directory)
            source = root / "README.md"
            source.write_text(
                "flash.bat --port COM9\n"
                "local path C:\\Users\\example\\build\n",
                encoding="utf-8",
            )
            findings = markdown_policy.sensitive_findings(root, [source])
            self.assertEqual(
                {finding.code for finding in findings},
                {"ACTUAL_SERIAL_PORT", "LOCAL_WINDOWS_PATH"},
            )
            self.assertTrue(
                all("COM9" not in finding.message for finding in findings)
            )


class RuntimeRegressionTests(unittest.TestCase):
    def test_flasher_queue_matches_shared_build(self) -> None:
        discover = AUDIT_CONFIG.parents[1] / "ci/discover_examples.py"
        expected = []
        for surface, key in (("esp-idf", "idf"), ("arduino", "core")):
            matrix = json.loads(subprocess.check_output(
                [sys.executable, str(discover), "--surface", surface, "--selector", "all"],
                cwd=REPO_ROOT, text=True,
            ))
            self.assertTrue(matrix["include"])
            for item in matrix["include"]:
                expected.append(f"firmware-{surface}-{item['name']}-{item[key]}")
        queue = subprocess.check_output(
            ["pwsh", "-NoProfile", "-File", ".github/scripts/Flash-CI-Firmware.ps1", "-ListOnly"],
            cwd=REPO_ROOT, text=True,
        )
        artifacts = [line.split("artifact=", 1)[1] for line in queue.splitlines() if "artifact=" in line]
        self.assertEqual(artifacts, expected)

    def test_idf_displays_pin_lvgl_9_and_the_power_monitor_is_headless(self) -> None:
        import yaml

        root = REPO_ROOT / "examples/esp-idf"
        for main in root.glob("*/main"):
            with self.subTest(project=main.parent.name):
                deps = yaml.safe_load((main / "idf_component.yml").read_text(encoding="utf-8"))["dependencies"]
                if main.parent.name == "01_AXP2101":
                    self.assertNotIn("lvgl/lvgl", deps)
                    self.assertNotIn("espressif/esp_lvgl_port", deps)
                elif "c6_display.c" in (main / "CMakeLists.txt").read_text(encoding="utf-8"):
                    self.assertIn("espressif/esp_lvgl_port", deps)
                    self.assertRegex(deps["lvgl/lvgl"]["version"], r"^9[.]\d+[.]\d+$")

    def test_analyzer_uses_i2s0_for_both_codec_channels(self) -> None:
        audio = REPO_ROOT / "examples/esp-idf/05_Spec_Analyzer/components/analyzer_audio"
        source = (audio / "src/analyzer_audio.c").read_text(encoding="utf-8")
        self.assertIn("I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER)", source)
        self.assertIn(".port = I2S_NUM_0, .rx_handle = rx, .tx_handle = tx", source)
        self.assertIn("c6_get_i2c(&bus)", source)
        self.assertIn("ES8311_CODEC_DEFAULT_ADDR", source)
        self.assertIn("ES7210_CODEC_DEFAULT_ADDR", source)
        self.assertIn(".din = GPIO_NUM_21", source)
        self.assertIn(".dout = GPIO_NUM_23", source)

    def test_touch_probe_and_reports(self) -> None:
        fixtures = REPO_ROOT / ".github/scripts/touch"
        board = REPO_ROOT / "examples/arduino/libraries/board_config"
        with tempfile.TemporaryDirectory() as temp:
            binary = Path(temp) / "test_touch"
            subprocess.run([
                "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                "-I", str(fixtures), "-I", str(board), str(fixtures / "test_touch.cpp"),
                "-o", str(binary),
            ], check=True)
            subprocess.run([str(binary)], check=True, timeout=10)

    def test_touch_sketches_use_the_shared_controller(self) -> None:
        root = REPO_ROOT / "examples/arduino"
        for number in ("03", "04", "05", "06"):
            with self.subTest(number=number):
                sketch = next((root / "examples").glob(f"{number}_*/*.ino")).read_text(encoding="utf-8")
                self.assertIn('#include "board_touch.h"', sketch)
                self.assertIn("touch.begin()", sketch)
                self.assertIn("touch.readPoint(x, y)", sketch)
                self.assertIn("Touch unavailable", sketch)
                self.assertNotIn("FT3168->begin()", sketch)
                self.assertRegex(sketch, r"if \(touch_ready\)\s*\{\s*lv_indev_t \*indev = lv_indev_create\(\)")

    def test_arduino_runtime_examples_use_small_safe_partial_rendering(self) -> None:
        examples = [
            "03_LVGL_PCF85063_simpleTime/03_LVGL_PCF85063_simpleTime.ino",
            "04_LVGL_QMI8658_ui/04_LVGL_QMI8658_ui.ino",
            "06_LVGL_Arduino_v9/06_LVGL_Arduino_v9.ino",
        ]
        for relative in examples:
            with self.subTest(example=relative):
                sketch = (REPO_ROOT / "examples/arduino/examples" / relative).read_text(encoding="utf-8")
                self.assertIn("LVGL_BUFFER_LINES = 20", sketch)
                self.assertIn("uint8_t *disp_draw_buf", sketch)
                self.assertIn("lv_color_format_get_size(LV_COLOR_FORMAT_RGB565)", sketch)
                self.assertIn("lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565)", sketch)
                self.assertNotIn("sizeof(lv_color_t)", sketch)
                self.assertIn("LV_DISPLAY_RENDER_MODE_PARTIAL", sketch)
                self.assertIn("if (!lvgl_ready)", sketch)
                self.assertIn("area->x1 = 0", sketch)
                self.assertNotIn("screenWidth * screenHeight", sketch)
                self.assertNotIn("while (FT3168->begin()", sketch)
        clock = (REPO_ROOT / "examples/arduino/examples" / examples[0]).read_text(encoding="utf-8")
        self.assertNotIn("DIRECT_RENDER_MODE", clock)
        self.assertIn("RTC unavailable", clock)
        qmi = (REPO_ROOT / "examples/arduino/examples" / examples[1]).read_text(encoding="utf-8")
        self.assertIn("QMI8658 unavailable", qmi)
        self.assertIn("acc.x * 1000.0f", qmi)
        self.assertIn("-4000, 4000", qmi)
        status = (REPO_ROOT / "examples/arduino/examples" / examples[2]).read_text(encoding="utf-8")
        self.assertNotIn("lv_demo_widgets()", status)
        self.assertIn("Uptime:", status)

    def test_qmi_runtime_updates_and_logs_are_throttled_for_c6(self) -> None:
        sketch = (
            REPO_ROOT
            / "examples/arduino/examples/04_LVGL_QMI8658_ui/04_LVGL_QMI8658_ui.ino"
        ).read_text(encoding="utf-8")
        self.assertIn("QMI8658_BOARD_ADDRESS = 0x6B", sketch)
        self.assertIn("qmi.begin(Wire, QMI8658_BOARD_ADDRESS", sketch)
        self.assertIn("ACC_ODR_125Hz", sketch)
        self.assertIn("SENSOR_UPDATE_INTERVAL_MS = 100", sketch)
        self.assertIn("SERIAL_LOG_INTERVAL_MS = 1000", sketch)
        self.assertIn(
            "(uint32_t)(now - last_sensor_update_ms) >= SENSOR_UPDATE_INTERVAL_MS",
            sketch,
        )
        self.assertIn(
            "(uint32_t)(now - last_serial_log_ms) >= SERIAL_LOG_INTERVAL_MS",
            sketch,
        )
        self.assertRegex(
            sketch,
            r"if \(\(uint32_t\)\(now - last_serial_log_ms\) >= "
            r"SERIAL_LOG_INTERVAL_MS\) \{\s*last_serial_log_ms = now;\s*"
            r"USBSerial\.printf\(\"\{ACCEL:",
        )

    def test_flasher_resolves_current_identity_and_rejects_bad_packages(self) -> None:
        flasher = (REPO_ROOT / ".github/scripts/Flash-CI-Firmware.ps1").read_text(encoding="utf-8")
        self.assertIn("state-v3.json", flasher)
        self.assertIn("rev-parse HEAD", flasher)
        self.assertIn("--event workflow_dispatch --commit $FinalSha", flasher)
        self.assertIn("$manifest.name -cne $Item.Package", flasher)
        self.assertIn("$manifest.project -cne $Item.SourceProject", flasher)
        self.assertIn("Test-PackageManifest", flasher)
        self.assertIn("function Get-FileSha256", flasher)
        self.assertIn("[System.IO.File]::OpenRead($Path)", flasher)
        self.assertIn("[System.Security.Cryptography.SHA256]::Create()", flasher)
        self.assertIn("[System.BitConverter]::ToString($algorithm.ComputeHash($stream)).Replace('-', '').ToLowerInvariant()", flasher)
        self.assertIn("$stream.Dispose()", flasher)
        self.assertIn("$algorithm.Dispose()", flasher)
        self.assertIn("$actual = Get-FileSha256 $fullPath", flasher)
        self.assertNotIn("Get-FileHash", flasher)
        self.assertNotIn("Convert.ToHexString", flasher)
        self.assertIn("Test-RelativePackagePath", flasher)
        self.assertIn("SourceProject", flasher)
        self.assertIn("Manifest flash offset is invalid", flasher)
        self.assertIn("overlapping flash ranges", flasher)
        self.assertIn("[int64]$file.size -le 0", flasher)
        self.assertIn("460800", flasher)
        self.assertIn("'esptool'", flasher)
        self.assertIn("finalSHA=resolved-at-runtime", flasher)
        self.assertIn("auto-detect-at-runtime", flasher)
        self.assertNotRegex(flasher, r"(?i)\b[0-9a-f]{40}\b")
        self.assertNotRegex(flasher, r"(?m)\bRun\s*=\s*['\"]?\d{8,}")
        self.assertNotRegex(flasher, r"(?i)[A-Z]:\\Users\\[^\\\r\n]+")
        self.assertNotRegex(flasher, r"idf[0-9.]+_py[0-9.]+_env")
        self.assertNotRegex(flasher, r"['\"]COM\d+['\"]")
        self.assertNotIn("flash.bat", flasher)

    def test_flasher_sha256_helper_uses_powershell_5_compatible_apis(self) -> None:
        flasher = (REPO_ROOT / ".github/scripts/Flash-CI-Firmware.ps1").read_text(encoding="utf-8")
        helper = flasher.split("function Get-FileSha256", 1)[1].split("if ($SelfTest)", 1)[0]
        self.assertIn("[System.IO.File]::OpenRead($Path)", helper)
        self.assertIn("[System.Security.Cryptography.SHA256]::Create()", helper)
        self.assertIn("[System.BitConverter]::ToString", helper)
        self.assertIn("$stream.Dispose()", helper)
        self.assertIn("$algorithm.Dispose()", helper)
        self.assertNotIn("Get-FileHash", helper)
        self.assertNotIn("Convert.ToHexString", helper)

    def test_flasher_python_probe_tolerates_native_stderr_and_tries_later_candidates(self) -> None:
        flasher = (REPO_ROOT / ".github/scripts/Flash-CI-Firmware.ps1").read_text(encoding="utf-8")
        resolver = flasher.split("function Resolve-PythonWithEsptool", 1)[1].split(
            "function Resolve-FinalSha", 1
        )[0]
        self.assertIn("$savedErrorActionPreference = $ErrorActionPreference", resolver)
        self.assertIn("$ErrorActionPreference = 'Continue'", resolver)
        self.assertIn("& $candidate -c 'import esptool' *> $null", resolver)
        self.assertIn("$probeExitCode = $LASTEXITCODE", resolver)
        self.assertIn("catch {", resolver)
        self.assertIn("$probeExitCode = -1", resolver)
        self.assertIn("$ErrorActionPreference = $savedErrorActionPreference", resolver)
        self.assertLess(resolver.index("$probeExitCode = $LASTEXITCODE"), resolver.index("if ($probeExitCode -eq 0) { return $candidate }"))
        self.assertIn("foreach ($candidate", resolver)
        self.assertIn("throw 'No Python interpreter with esptool was found.'", resolver)

    def test_flasher_requires_a_verified_device_and_ready_pr_identity(self) -> None:
        flasher = (REPO_ROOT / ".github/scripts/Flash-CI-Firmware.ps1").read_text(encoding="utf-8")
        port_resolver = flasher.split("function Resolve-DefaultPort", 1)[1].split(
            "function Resolve-Executable", 1
        )[0]
        self.assertIn("VID_303A&PID_1001", port_resolver)
        self.assertIn("$pnpPorts.Count -eq 1", port_resolver)
        self.assertNotIn("SerialPort]::GetPortNames", port_resolver)
        self.assertIn("status --porcelain=v1 --untracked-files=all", flasher)
        self.assertIn("symbolic-ref --quiet --short HEAD", flasher)
        self.assertIn("pr list --repo $Repo --head $Branch --state open", flasher)
        self.assertIn("number,state,isDraft,headRefName,headRefOid", flasher)
        self.assertIn("$pullRequests.Count -ne 1", flasher)
        self.assertIn("[bool]$pullRequest.isDraft", flasher)
        self.assertIn("$headRefOid -notmatch '^[0-9a-fA-F]{40}$'", flasher)
        self.assertLess(flasher.index("if ($SelfTest)"), flasher.index("function Resolve-DefaultPort"))
        self.assertLess(flasher.index("if ($ListOnly)"), flasher.index("function Resolve-DefaultPort"))


if __name__ == "__main__":
    unittest.main()
