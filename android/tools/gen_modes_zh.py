#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

"""Builds the Chinese mode catalogs from res/values/modes.xml, the translation cache and the review overrides.

The cache maps the English source text to Simplified Chinese. Missing entries are translated with Google's public
translate endpoint unless --offline is given. Human-reviewed protocol names and descriptions in
tools/modes_zh_overrides.json take precedence over the cache, and untranslated entries fall back to English so the
localized arrays always have the same length and order as the generated default arrays.

Writes res/values-zh/modes.xml (the Simplified fallback), res/values-b+zh+Hans/modes.xml (Simplified) and
res/values-b+zh+Hant/modes.xml (Traditional). The Traditional catalog is converted from the reviewed Simplified
text with the Windows Simplified/Traditional mapping table (or OpenCC on other systems) plus a small set of Taiwan
usage replacements. mode_keys keeps the English search keywords and appends the localized subtitle so that a mode
can still be found by its English protocol name.
"""

import argparse
import ctypes
import html
import json
import re
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path

ANDROID = Path(__file__).resolve().parent.parent
RES = ANDROID / "app/src/main/res"
SOURCE = RES / "values/modes.xml"
TARGETS = {
    "Hans": [RES / "values-zh/modes.xml", RES / "values-b+zh+Hans/modes.xml"],
    "Hant": [RES / "values-b+zh+Hant/modes.xml"],
}
CACHE = ANDROID / "tools/modes_zh.json"
OVERRIDES = ANDROID / "tools/modes_zh_overrides.json"
KINDS = ("mode_groups", "mode_names", "mode_blurbs", "mode_subs")
MAX_BATCH_CHARS = 2600
CJK = re.compile(r"[\u4e00-\u9fff]")

# Taiwan usage that a character-by-character conversion cannot produce. Applied to the Simplified text before the
# character mapping, so the replacement itself is already in the Traditional script.
TAIWAN_TERMS = {
    "软件": "軟體",
    "硬件": "硬體",
    "固件": "韌體",
    "网络": "網路",
    "服务器": "伺服器",
    "默认": "預設",
    "设置": "設定",
    "文件夹": "資料夾",
    "文件": "檔案",
    "数据库": "資料庫",
    "数据": "資料",
    "应用程序": "應用程式",
    "程序": "程式",
    "用户": "使用者",
    "支持": "支援",
    "信息": "資訊",
    "质量": "品質",
    "音频": "音訊",
    "视频": "視訊",
    "界面": "介面",
    "屏幕": "螢幕",
    "内存": "記憶體",
    "缓存": "快取",
    "菜单": "選單",
    "窗口": "視窗",
    "搜索": "搜尋",
    "加载": "載入",
    "保存": "儲存",
    "打开": "開啟",
    "关闭": "關閉",
    "运行": "執行",
    "列表": "清單",
    "链接": "連結",
    "点击": "點擊",
    "鼠标": "滑鼠",
    "硬盘": "硬碟",
    "设备": "裝置",
    "驱动": "驅動",
    "端口": "連接埠",
    "激光": "雷射",
    "打印": "列印",
    "在线": "線上",
    "离线": "離線",
    "实时": "即時",
    "带宽": "頻寬",
    "比特": "位元",
    "字节": "位元組",
    "帧": "訊框",
    "噪声": "雜訊",
    "数字": "數位",
    "调制": "調變",
    "播放列表": "播放清單",
    "收藏夹": "我的最愛",
}


def parse_xml(path):
    """Parses a repository-owned resource file: defusedxml when installed, the stdlib parser otherwise."""
    try:
        from defusedxml import ElementTree
        return ElementTree.parse(path).getroot()
    except ImportError:
        import xml.etree.ElementTree as ET  # nosec B405 - only the repository's own res/values/modes.xml is read
        return ET.parse(path).getroot()  # nosec B314 - only the repository's own res/values/modes.xml is read


def arrays(path):
    root = parse_xml(path)
    return {node.attrib["name"]: ["".join(item.itertext()) for item in node] for node in root if "name" in node.attrib}


def load_cache():
    if not CACHE.exists():
        return {kind: {} for kind in KINDS}
    data = json.loads(CACHE.read_text(encoding="utf-8"))
    return {kind: dict(data.get(kind, {})) for kind in KINDS}


def load_overrides():
    if not OVERRIDES.exists():
        return {kind: {} for kind in KINDS} | {"blurb_replacements": {}}
    data = json.loads(OVERRIDES.read_text(encoding="utf-8"))
    return {kind: dict(data.get(kind, {})) for kind in KINDS} | {
        "blurb_replacements": dict(data.get("blurb_replacements", {}))
    }


def translate(batch):
    query = "\n".join(f"<<<OA{i:04d}>>>\n{text}" for i, text in enumerate(batch))
    url = "https://clients5.google.com/translate_a/t?" + urllib.parse.urlencode(
        {"client": "dict-chrome-ex", "sl": "en", "tl": "zh-CN", "q": query}
    )
    if urllib.parse.urlparse(url).scheme != "https":
        raise ValueError("the translation endpoint must use https")
    request = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"})
    last = None
    for attempt in range(5):
        try:
            with urllib.request.urlopen(request, timeout=40) as response:  # nosec B310 - fixed https endpoint, checked above
                raw = response.read().decode("utf-8")
            parsed = json.loads(raw)
            translated = "".join(parsed) if isinstance(parsed, list) else str(parsed)
            parts = re.split(r"\n?<<<OA(\d{4})>>>\n?", translated)
            if len(parts) == 1:
                if len(batch) == 1:
                    return [translated.strip()]
                raise ValueError("translation response lost its batch markers")
            found = {}
            for pos in range(1, len(parts), 2):
                found[int(parts[pos])] = parts[pos + 1].strip()
            if len(found) != len(batch):
                raise ValueError(f"translation response returned {len(found)} of {len(batch)} entries")
            return [found[i] for i in range(len(batch))]
        except Exception as error:
            last = error
            time.sleep(1.5 * (attempt + 1))
    raise RuntimeError(f"translation failed after five attempts: {last}")


def fill(cache, english, offline):
    for kind in KINDS:
        missing = []
        seen = set()
        for text in english[kind]:
            if text and text not in cache[kind] and text not in seen:
                seen.add(text)
                missing.append(text)
        if offline:
            continue
        batch = []
        size = 0
        for text in missing:
            extra = len(text) + 24
            if batch and size + extra > MAX_BATCH_CHARS:
                result = translate(batch)
                cache[kind].update(zip(batch, result))
                batch, size = [], 0
                time.sleep(0.4)
            batch.append(text)
            size += extra
        if batch:
            result = translate(batch)
            cache[kind].update(zip(batch, result))
            time.sleep(0.4)
        print(f"{kind}: translated {len(missing)} new strings", flush=True)


def xml(text):
    # The generated English arrays already carry Android escapes (for example \' in "drone\'s"). Undo one level before
    # escaping again, otherwise a literal backslash reaches the translated array and aapt2 rejects the apostrophe.
    value = (text or "").replace("\\'", "'").replace('\\"', '"').replace("\\@", "@").replace("\\?", "?")
    return html.escape(value, quote=False).replace("'", "\\'").replace('"', '\\"').replace("@", "\\@").replace("?", "\\?")


def translated(kind, text, cache, overrides):
    if text in overrides[kind]:
        return overrides[kind][text]
    value = cache[kind].get(text, text)
    if kind in ("mode_blurbs", "mode_subs"):
        for source, target in overrides["blurb_replacements"].items():
            value = value.replace(source, target)
    return value


def validate_overrides(english, overrides):
    unknown = [f"{kind}: {text}" for kind in KINDS for text in overrides[kind] if text not in english[kind]]
    if unknown:
        raise ValueError("override keys not found in res/values/modes.xml: " + "; ".join(unknown[:5]))


def lcmap_traditional(text):
    if not text:
        return text
    from ctypes import wintypes

    kernel32 = ctypes.windll.kernel32
    kernel32.LCMapStringW.argtypes = [
        wintypes.DWORD, wintypes.DWORD, wintypes.LPCWSTR, ctypes.c_int, wintypes.LPWSTR, ctypes.c_int,
    ]
    kernel32.LCMapStringW.restype = ctypes.c_int
    source = ctypes.create_unicode_buffer(text)
    size = len(text) * 2 + 16
    target = ctypes.create_unicode_buffer(size)
    written = kernel32.LCMapStringW(0x0804, 0x04000000, source, len(text), target, size)
    if written == 0:
        raise RuntimeError(f"LCMapStringW could not convert {text[:40]!r}")
    return target.value[:written]


def to_traditional(text):
    value = text
    for source, target in TAIWAN_TERMS.items():
        value = value.replace(source, target)
    if sys.platform == "win32":
        return lcmap_traditional(value)
    try:
        import opencc  # type: ignore
    except ImportError as error:
        raise RuntimeError("Traditional Chinese output needs Windows or the opencc Python module") from error
    return opencc.OpenCC("s2t").convert(value)


def keys_for(english_keys, localized_subs):
    result = []
    for source, sub in zip(english_keys, localized_subs):
        result.append((source + " " + sub).strip() if source else sub)
    return result


def write(path, english, cache, overrides, traditional):
    def convert(value):
        return to_traditional(value) if traditional else value

    kinds = [
        [convert(translated(kind, item, cache, overrides)) for item in english[kind]]
        for kind in KINDS
    ]
    keys = keys_for(english["mode_keys"], kinds[3])
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="\n") as out:
        out.write('<?xml version="1.0" encoding="utf-8"?>\n')
        out.write("<!-- Generated by tools/gen_modes_zh.py; do not edit. Sources: tools/modes_zh.json and tools/modes_zh_overrides.json. -->\n")
        out.write("<resources>\n")
        for kind, values in zip(KINDS, kinds):
            out.write(f'    <string-array name="{kind}">\n')
            for value in values:
                out.write(f"        <item>{xml(value)}</item>\n")
            out.write("    </string-array>\n")
        out.write('    <string-array name="mode_keys">\n')
        for value in keys:
            out.write(f"        <item>{xml(value)}</item>\n")
        out.write("    </string-array>\n")
        out.write("</resources>\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--offline", action="store_true", help="use only the existing translation cache")
    parser.add_argument("--check", action="store_true", help="fail when a mode description has no Chinese text")
    args = parser.parse_args()
    english = arrays(SOURCE)
    cache = load_cache()
    overrides = load_overrides()
    validate_overrides(english, overrides)
    fill(cache, english, args.offline)
    CACHE.write_text(json.dumps(cache, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    for script, paths in TARGETS.items():
        for path in paths:
            write(path, english, cache, overrides, script == "Hant")
            print(f"wrote {path.relative_to(ANDROID)}")
    missing = [
        text for text in set(english["mode_blurbs"])
        if text and not CJK.search(translated("mode_blurbs", text, cache, overrides))
    ]
    print(f"mode_blurbs without Chinese text: {len(missing)}")
    if args.check and missing:
        raise SystemExit("untranslated mode descriptions: " + "; ".join(sorted(missing)[:5]))


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"gen_modes_zh: {error}", file=sys.stderr)
        sys.exit(1)
