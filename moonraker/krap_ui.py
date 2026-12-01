# KRAP - Klipper Red-zone Aware Purge: Moonraker page
#
# Serves the KRAP page at /server/krap so Mainsail's sidebar (.theme/navi.json)
# can link to it. The page itself only talks to Moonraker's normal printer
# API (objects/query and gcode/script); this component just hands it out.
#
# Install: link this file and krap_ui.html into moonraker/components/ (or
# link only this file and set page_path), then add [krap_ui] to
# moonraker.conf.
#
# Copyright (C) 2026 SeeingREDTonight (Red)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import os
import pathlib


class KrapUI:
    def __init__(self, config) -> None:
        self.server = config.get_server()
        default = pathlib.Path(__file__).resolve().parent / "krap_ui.html"
        self.page = pathlib.Path(
            os.path.expanduser(config.get("page_path", str(default))))
        if not self.page.is_file():
            raise config.error(
                "[krap_ui]: page not found at %s (set page_path)" % self.page)
        self.server.register_endpoint(
            "/server/krap", ["GET"], self._handle_page,
            wrap_result=False, content_type="text/html; charset=UTF-8")

    async def _handle_page(self, web_request) -> str:
        # Read on every request so edits to the page show up on refresh.
        return self.page.read_text(encoding="utf-8")


def load_component(config) -> KrapUI:
    return KrapUI(config)
