#!/usr/bin/env python3
"""Import a MuJoCo Menagerie model into `assets/` as an attachable arm or EE piece.

Why this exists: `MjSpec.attach(prefix='', suffix='')` — which scene_builder uses so
config-facing names (joints, actuators, sites, cameras) stay verbatim — makes every
name GLOBAL across the merged spec. Menagerie models all reuse the same generic
names, so combining any two fails at compile:

    xarm7 + robotiq_2f85     -> repeated name 'gray'  in material
    ur5e  + robotiq_2f85     -> repeated name 'black' in material
    ur5e  + xarm7 gripper    -> repeated name 'black' in material

(and behind those, colliding default classes `visual`/`collision` and the body
`base`). So an imported piece gets its *internal* names namespaced with a prefix,
while the names a robot YAML refers to are deliberately left alone:

  namespaced : materials, meshes, textures, default classes, bodies, tendons
  untouched  : joints, actuators, sites, cameras, keyframes

Also rewrites `meshdir` to the in-container absolute path (the workspace location is
fixed; see scene_builder.WORKSPACE_ROOT) and strips per-model lights/keyframes,
which belong to the standalone model, not to a piece of an assembled scene.

    python3 tools/vendor_menagerie.py <menagerie_model_dir> <dest_name> \
        --prefix 2f85 --xml 2f85.xml --out robotiq_2f85.xml

Always import from a pristine Menagerie checkout: re-running the script over an
already-namespaced file would prefix the names a second time.
"""
from __future__ import annotations

import argparse
import os
import shutil
import xml.etree.ElementTree as ET

WORKSPACE_ROOT = os.environ.get('EXTEND_WS', '/robot-arm-simulator')
ASSET_EXT = ('.stl', '.obj', '.png', '.msh')

# tag -> the category its `name` attribute lives in
NAME_TAGS = {'material': 'material', 'mesh': 'mesh', 'texture': 'texture',
             'body': 'body', 'fixed': 'tendon', 'spatial': 'tendon'}
# `<default class="x">` DEFINES class x (everywhere else `class` references one).
# attribute -> the category it references
REF_ATTRS = {'material': 'material', 'mesh': 'mesh', 'texture': 'texture',
             'class': 'class', 'childclass': 'class', 'tendon': 'tendon',
             'body': 'body', 'body1': 'body', 'body2': 'body', 'target': 'body'}


def collect_names(root: ET.Element) -> dict:
    """Map category -> {original name} for everything we namespace."""
    names = {c: set() for c in ('material', 'mesh', 'texture', 'body', 'class', 'tendon')}
    for el in root.iter():
        cat = NAME_TAGS.get(el.tag)
        if cat and el.get('name'):
            names[cat].add(el.get('name'))
        if el.tag == 'default' and el.get('class'):
            names['class'].add(el.get('class'))
    # A <mesh> with no name is named after its file stem by the compiler.
    for el in root.iter('mesh'):
        if not el.get('name') and el.get('file'):
            names['mesh'].add(os.path.splitext(os.path.basename(el.get('file')))[0])
    return names


def namespace(root: ET.Element, prefix: str) -> None:
    names = collect_names(root)
    # A name equal to the prefix (the model's own top-level default class) is
    # already unique — leave it, so `childclass="ur5e"` doesn't become `ur5e_ur5e`.
    ren = {cat: {n: f'{prefix}_{n}' for n in ns if n != prefix}
           for cat, ns in names.items()}

    for el in root.iter():
        cat = NAME_TAGS.get(el.tag)
        if cat and el.get('name') in ren[cat]:
            el.set('name', ren[cat][el.get('name')])
        if el.tag == 'default' and el.get('class') in ren['class']:
            el.set('class', ren['class'][el.get('class')])
            continue   # already handled; don't treat it as a reference below
        # an unnamed <mesh> is named after its file; make that explicit so the
        # rename survives (geoms referencing it are rewritten below).
        if el.tag == 'mesh' and not el.get('name') and el.get('file'):
            stem = os.path.splitext(os.path.basename(el.get('file')))[0]
            el.set('name', ren['mesh'].get(stem, stem))
        for attr, rcat in REF_ATTRS.items():
            v = el.get(attr)
            if v is not None and v in ren[rcat]:
                el.set(attr, ren[rcat][v])


def strip(root: ET.Element) -> None:
    """Drop elements that belong to the standalone model, not to a scene piece."""
    for parent in root.iter():
        for child in list(parent):
            if child.tag in ('light', 'keyframe'):
                parent.remove(child)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('src', help='Menagerie model directory')
    p.add_argument('dest', help='name under assets/ to create')
    p.add_argument('--prefix', required=True, help='namespace prefix for internal names')
    p.add_argument('--xml', required=True, help='model XML inside src')
    p.add_argument('--out', required=True, help='output XML filename under assets/<dest>/')
    p.add_argument('--workspace', default=os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))))
    a = p.parse_args()

    dest_dir = os.path.join(a.workspace, 'assets', a.dest)
    os.makedirs(os.path.join(dest_dir, 'assets'), exist_ok=True)
    src_assets = os.path.join(a.src, 'assets')
    for f in sorted(os.listdir(src_assets)):
        if f.lower().endswith(ASSET_EXT):
            shutil.copy2(os.path.join(src_assets, f), os.path.join(dest_dir, 'assets', f))
    for f in ('LICENSE', 'README.md'):
        if os.path.isfile(os.path.join(a.src, f)):
            shutil.copy2(os.path.join(a.src, f), os.path.join(dest_dir, f))

    tree = ET.parse(os.path.join(a.src, a.xml))
    root = tree.getroot()
    namespace(root, a.prefix)
    strip(root)
    for c in root.iter('compiler'):
        c.set('meshdir', f'{WORKSPACE_ROOT}/assets/{a.dest}/assets')
    ET.indent(tree, space='  ')
    out = os.path.join(dest_dir, a.out)
    tree.write(out, encoding='unicode')
    print(f'wrote {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
