# PlatformIO extra script for env panel_s3_ota (design 7, Liam 29/11): the OTA password comes
# from PANEL_OTA_PASS in src/wifi_secrets.h (not in git), so the upload needs only the IP:
#   pio run -e panel_s3_ota -t upload --upload-port <IP shown on the panel>
import re
from pathlib import Path

Import("env")  # noqa: F821  (PlatformIO SCons global)

secrets = Path(env.subst("$PROJECT_SRC_DIR")) / "wifi_secrets.h"  # noqa: F821
m = re.search(r'#define\s+PANEL_OTA_PASS\s+"([^"]*)"', secrets.read_text(encoding="utf-8")) if secrets.is_file() else None
if m:
    env.Append(UPLOADERFLAGS=["--auth=" + m.group(1)])  # noqa: F821
else:
    print("ota_auth.py: no PANEL_OTA_PASS in src/wifi_secrets.h: the OTA upload will be refused")
