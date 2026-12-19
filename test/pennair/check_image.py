"""Check target, payload and compiled feature defaults before packaging."""
import base64
import json
from pathlib import Path
import sys
import zlib

target, board = sys.argv[1:]
folder = Path("build") / target
image = json.loads((folder / (target + ".px4")).read_text())
payload = zlib.decompress(base64.b64decode(image["image"]))
assert image["board_id"] == int(board)
assert 0 < len(payload) == image["image_size"] <= image["image_maxsize"]
config = (folder / "boardconfig").read_text().splitlines()
for module in ("MC_AUTOTUNE_ATTITUDE_CONTROL", "VTOL_ATT_CONTROL", "NAVIGATOR", "FW_RATE_CONTROL", "MC_ATT_CONTROL"):
    assert f"CONFIG_MODULES_{module}=y" in config, module
params = {p["name"]: p for p in json.loads((folder / "parameters.json").read_text())["parameters"]}
for name in ("VT_B_TR_EN", "VT_F_WIND_EN"):
    assert params[name]["default"] == 0, name
for name in ("FW_HOV_Y_P", "SDLOG_PROFILE", "VT_F_YAWR_MAX", "VT_F_YAW_DWELL", "MC_YAWRATE_MAX"):
    assert name in params, name
print(target, board, len(payload), image.get("git_identity"))
