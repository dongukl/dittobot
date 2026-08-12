"""
text_overlay.py

OpenCV 화면에 한글을 그린다.

왜 필요한가: cv2.putText는 FONT_HERSHEY_* 계열 벡터 폰트만 쓰는데 이 폰트들에는
ASCII 글리프밖에 없다. 그래서 한글을 넘기면 글자마다 '?'가 찍힌다 - 코드가
한글이어도 화면에는 "'hammer' ?????? ???"로 보인다. 문자열을 영어로 바꾸는 게
아니라 렌더러를 바꿔야 해결된다.

방식: 한글이 섞인 프레임만 PIL로 넘겨 Noto Sans CJK KR로 그린 뒤 되돌린다.
순수 ASCII 프레임은 기존 cv2.putText 경로를 그대로 써서 비용을 안 낸다
(카메라 루프는 30Hz라 프레임마다 PIL 왕복을 하면 부담이 된다).

한 프레임에 여러 줄을 그릴 때는 put_texts()로 한 번에 넘길 것 - PIL 변환을
줄당 한 번씩이 아니라 프레임당 한 번만 하게 된다.
"""

import os

import cv2
import numpy as np

# 우분투에 기본 설치되는 CJK 폰트들. NotoSansCJK-Regular.ttc는 여러 지역 폰트가
# 한 파일에 들어 있고 index=1이 KR이다 (index 0은 JP). 한글 글리프 자체는 어느
# index로도 나오지만 KR을 명시해 자형을 맞춘다.
_FONT_CANDIDATES = [
    ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 1),
    ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", 0),
    ("/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc", 1),
    ("/usr/share/fonts/opentype/noto/NotoSansCJKkr-Regular.otf", 0),
]

_font_cache = {}
_warned = False


def _load_font(size):
    """크기별 폰트 캐시. 못 찾으면 None (호출부가 cv2 경로로 되돌아간다)."""
    global _warned
    if size in _font_cache:
        return _font_cache[size]
    try:
        from PIL import ImageFont
    except ImportError:
        font = None
    else:
        font = None
        for path, index in _FONT_CANDIDATES:
            if not os.path.exists(path):
                continue
            try:
                font = ImageFont.truetype(path, size, index=index)
                break
            except OSError:
                continue
    if font is None and not _warned:
        print("[text_overlay] 한글 폰트를 찾지 못해 화면 문자열이 '?'로 보일 수 있습니다. "
              "설치: sudo apt install fonts-noto-cjk")
        _warned = True
    _font_cache[size] = font
    return font


def _is_ascii(text):
    return all(ord(ch) < 128 for ch in text)


def put_texts(frame_bgr, items, font_size=17):
    """여러 줄을 한 번에 그린다. 프레임을 제자리에서 수정하고 그대로 반환한다.

    items: [(text, (x, y), (b, g, r)), ...]
           y는 cv2.putText와 같은 기준(글자 아랫선)이라 기존 좌표를 그대로 쓸 수 있다.
    """
    items = [(str(t), org, color) for t, org, color in items if t]
    if not items:
        return frame_bgr

    if all(_is_ascii(t) for t, _, _ in items):
        for text, org, color in items:
            cv2.putText(frame_bgr, text, org, cv2.FONT_HERSHEY_SIMPLEX,
                        font_size / 26.0, color, 1, cv2.LINE_AA)
        return frame_bgr

    font = _load_font(font_size)
    if font is None:
        for text, org, color in items:
            cv2.putText(frame_bgr, text, org, cv2.FONT_HERSHEY_SIMPLEX,
                        font_size / 26.0, color, 1, cv2.LINE_AA)
        return frame_bgr

    from PIL import Image, ImageDraw

    image = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB))
    draw = ImageDraw.Draw(image)
    for text, org, color in items:
        # PIL은 왼쪽 '위'가 기준이고 cv2는 '아랫선'이 기준이라 글자 높이만큼 올린다.
        x, y = int(org[0]), int(org[1]) - font_size
        rgb = (int(color[2]), int(color[1]), int(color[0]))   # BGR -> RGB
        # 밝은 배경에서도 읽히도록 검은 테두리를 두른다.
        draw.text((x, y), text, font=font, fill=rgb,
                  stroke_width=2, stroke_fill=(0, 0, 0))

    frame_bgr[:] = cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2BGR)
    return frame_bgr


def put_text(frame_bgr, text, org, color=(0, 255, 0), font_size=17):
    """한 줄 편의 함수. 같은 프레임에 여러 줄을 그릴 거면 put_texts를 쓸 것."""
    return put_texts(frame_bgr, [(text, org, color)], font_size=font_size)
