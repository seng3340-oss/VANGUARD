"""가상 층의 벽과 기둥을 기존 맵 파일(map_server 형식 pgm + yaml)로 저장한다. make_map 나갈폴더 [temp|demo]"""
import sys

import numpy as np

from .worlds import WORLDS


def main():
    folder, world = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else 'temp'
    s = WORLDS[world].floor().solid
    if world == 'temp':
        name, res, origin = 'temp_airport_map', .05, 0.
        s = s[:s.shape[0] // 2 * 2, :s.shape[1] // 2 * 2]
        s = s[::2, ::2] | s[1::2, ::2] | s[::2, 1::2] | s[1::2, 1::2]               # 2.5 cm -> 5 cm
        img = np.where(s, 0, 254)
    else:                                               # 얇은 판이라 2.5 cm 그대로 쓰고, 바깥벽 한 칸과 모름 세 칸을 두른다
        name, res, origin = 'demo_site_map', .025, -.1
        img = np.pad(np.pad(np.where(s, 0, 254), 1, constant_values=0), 3, constant_values=205)
    img = img.astype(np.uint8)[::-1]
    with open(f'{folder}/{name}.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % img.shape[::-1] + img.tobytes())
    with open(f'{folder}/{name}.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {res}\norigin: [{origin}, {origin}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: {".25" if world == "temp" else ".1"}\n')


if __name__ == '__main__':
    main()
