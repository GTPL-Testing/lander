#!/usr/bin/env python3
"""Puts flights into the viewer page: one HTML file that opens in any browser (three.js comes from a CDN).

Usage: python3 build.py <scenes.json> [<scenes.json> ...] -o <page.html>
"""
import argparse
import json
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('scenes', nargs='+', type=Path)
parser.add_argument('-o', '--output', type=Path, required=True)
args = parser.parse_args()

groups = []
for path in args.scenes:
    group = json.loads(path.read_text())
    for scene in group['scenes']:
        flight = json.loads((path.parent / scene.pop('file')).read_text())
        if flight['format'] != 1:
            raise SystemExit(f"{scene['id']}: flight format {flight['format']}, this viewer reads 1")
        scene['flight'] = flight
    groups.append(group)

data = json.dumps(groups, separators=(',', ':')).replace('<', '\\u003c')
page = (Path(__file__).parent / 'viewer.html').read_text()
assert page.count('/*FLIGHTS*/[]') == 1
args.output.write_text(page.replace('/*FLIGHTS*/[]', data))
print(f'{args.output}: {args.output.stat().st_size // 1000} kB, {sum(len(g["scenes"]) for g in groups)} simulations')
