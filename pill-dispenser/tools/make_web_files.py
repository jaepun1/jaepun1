#!/usr/bin/env python3
"""สร้าง esp32s3_cam/web_files.h จาก webapp/index.html และ webapp/logo.png
ให้กล้อง ESP32-S3 เปิดหน้าเว็บเองได้ (มือถือเปิด http://<IP กล้อง> ได้เลย ไม่ต้องเปิด cmd)
รันใหม่ทุกครั้งที่แก้ webapp/index.html:  python3 tools/make_web_files.py"""
import gzip, pathlib

root = pathlib.Path(__file__).resolve().parent.parent
out = root / "esp32s3_cam" / "web_files.h"

def arr(name, data):
    rows = [", ".join("0x%02x" % b for b in data[i:i + 24]) for i in range(0, len(data), 24)]
    return ("const uint8_t %s[] PROGMEM = {\n  %s\n};\nconst size_t %s_LEN = %d;\n"
            % (name, ",\n  ".join(rows), name, len(data)))

html = (root / "webapp" / "index.html").read_bytes()
logo = (root / "webapp" / "logo.png").read_bytes()
gz = gzip.compress(html, compresslevel=9, mtime=0)
out.write_text(
    "// สร้างอัตโนมัติจาก webapp/ ด้วย tools/make_web_files.py — อย่าแก้ไฟล์นี้เอง\n"
    "#pragma once\n#include <Arduino.h>\n\n"
    + arr("INDEX_HTML_GZ", gz) + "\n" + arr("LOGO_PNG", logo))
print("เขียน %s (index.html %d -> %d bytes gzip, logo %d bytes)" % (out, len(html), len(gz), len(logo)))
