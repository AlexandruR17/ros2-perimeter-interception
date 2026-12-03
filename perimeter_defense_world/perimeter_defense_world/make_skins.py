"""Recoloured actor skins: own soldiers in uniform, intruder in dark clothes.

The walk, run and stand animations share one skeleton, so a recoloured copy
of walk.dae can be used as the <skin> of an actor while the animations stay
the original files. Only the diffuse and ambient colours of the clothes
materials change; the geometry is untouched.

    python3 -m perimeter_defense_world.make_skins   (from the package directory)
"""

from __future__ import annotations

import os
import re
from typing import Dict, Tuple

RGB = Tuple[float, float, float]

SKINS: Dict[str, Dict[str, RGB]] = {
    # Olive drab jacket and trousers (field uniform).
    'soldier': {'sweater-green-effect': (0.20, 0.22, 0.10), 'jeans-blue-effect': (0.16, 0.17, 0.09)},
    # Black hooded top and dark grey trousers.
    'intruder': {'sweater-green-effect': (0.03, 0.03, 0.035), 'jeans-blue-effect': (0.09, 0.09, 0.10)},
}


def recolour(dae: str, colours: Dict[str, RGB]) -> str:
    for effect, (r, g, b) in colours.items():
        block = re.search(rf'<effect id="{effect}">.*?</effect>', dae, re.S)
        if block is None:
            raise ValueError(f'no effect {effect} in the mesh')
        new = re.sub(r'(<color sid="(?:diffuse|ambient)">)[^<]+(</color>)',
                     rf'\g<1>{r} {g} {b} 1\g<2>', block.group(0))
        dae = dae.replace(block.group(0), new)
    return dae


def main() -> None:
    meshes = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          'models', 'fob3_human', 'meshes')
    with open(os.path.join(meshes, 'walk.dae'), encoding='utf-8') as f:
        src = f.read()
    for name, colours in SKINS.items():
        path = os.path.join(meshes, f'{name}.dae')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(recolour(src, colours))
        print(path)


if __name__ == '__main__':
    main()
