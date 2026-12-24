"""Check the native Arduino mapping against the exact ESP-IDF board pack."""

import json
import re
import sys
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[2]


def load(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check(pack):
    product = json.loads((ROOT / ".github/product.json").read_text(encoding="utf-8"))
    name = product["board_manager"]["board"]
    board = pack / "boards" / name
    info = load(board / "board_info.yaml")
    require(info["board"] == name and info["chip"] == product["target"], "Wrong board or chip")
    version = load(pack / "idf_component.yml")["version"]
    for project in (ROOT / "examples/esp-idf").glob("*/main"):
        deps = load(project / "idf_component.yml")["dependencies"]
        require(deps["waveshare/waveshare_boards"]["version"] == version, f"Board pack mismatch in {project.parent.name}")

    devices = {d["name"]: d for d in load(board / "board_devices.yaml")["devices"]}
    buses = {b["name"]: b["config"] for b in load(board / "board_peripherals.yaml")["peripherals"]}
    display, touch = devices["display_lcd"], devices["lcd_touch"]
    require(display["chip"] == "co5300" and display["sub_type"] == "spi", "Review Arduino_CO5300")
    lcd = display["config"]
    spi = buses[display["peripherals"][0]["spi_name"]]["spi_bus_config"]
    i2c = touch["peripherals"][0]
    pins = buses[i2c["i2c_name"]]["pins"]
    tp = touch["config"]["touch_config"]
    factory = (pack / "include/waveshare_amoled_2_06_display.h").read_text(encoding="utf-8")
    gap = re.search(r"esp_lcd_panel_set_gap\(panel,\s*(\d+),\s*0\)", factory)
    require(gap, "Missing panel column offset")
    expected = {
        "LCD_SCLK": spi["sclk_io_num"],
        "LCD_SDIO0": spi["mosi_io_num"],
        "LCD_SDIO1": spi["miso_io_num"],
        "LCD_SDIO2": spi["quadwp_io_num"],
        "LCD_SDIO3": spi["quadhd_io_num"],
        "LCD_CS": lcd["io_spi_config"]["cs_gpio_num"],
        "LCD_RESET": lcd["lcd_panel_config"]["reset_gpio_num"],
        "LCD_WIDTH": lcd["x_max"],
        "LCD_HEIGHT": lcd["y_max"],
        "LCD_COLUMN_OFFSET": int(gap[1]),
        "IIC_SDA": pins["sda"],
        "IIC_SCL": pins["scl"],
        "TP_INT": tp["int_gpio_num"],
        "TP_RESET": tp["rst_gpio_num"],
    }
    libraries = ROOT / "examples/arduino/libraries"
    header = (libraries / "board_config/pin_config.h").read_text(encoding="utf-8")
    values = {key: int(raw, 0) for key, raw in re.findall(r"^#define (\w+) (0x[0-9a-fA-F]+|\d+)$", header, re.M)}
    drivers = libraries / "Arduino_DriveBus/src/touch_chip"
    for key, filename, macro in (
        ("TP_CST_I2C_ADDR", "Arduino_CST816x.h", "CST816D_DEVICE_ADDRESS"),
        ("TP_FT_I2C_ADDR", "Arduino_FT3x68.h", "FT3168_DEVICE_ADDRESS"),
    ):
        driver = (drivers / filename).read_text(encoding="utf-8")
        expected[key] = int(re.search(rf"#define {macro}\s+(0x[0-9a-fA-F]+)", driver)[1], 0)
    # The pack stores shifted addresses in probe order, Wire takes 7-bit addresses.
    addresses = [expected[key] << 1 for key in ("TP_CST_I2C_ADDR", "TP_FT_I2C_ADDR")]
    require(addresses == i2c["i2c_addr"], "Touch address or probe order differs from the board")
    for key, value in expected.items():
        require(values.get(key) == value, f"{key} differs from {name} or its active driver. Review hardware revisions before changing it.")
    print(f"Checked {len(expected)} Arduino settings against {name} in waveshare_boards {version}")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
