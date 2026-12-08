#!/usr/bin/env python3
"""Bangun (ulang) berkas map sebuah arena dari config/arenas.yaml:

  1. (bila arena punya 'pdf')  PDF -> maps/models/<arena>/meshes/track.png   (pdftoppm, lebar --px piksel)
  2. track.dae                 bidang bertekstur track.png, ukuran width x height dari arenas.yaml
  3. track_black.stl           area HITAM sebagai mesh collision untuk sensor IR reflektif (make_line_mesh.py)

Pakai:  python3 maps/build_arena.py arena_test            # PDF -> png -> dae -> stl
        python3 maps/build_arena.py arena_inspire         # arena ini tanpa PDF: png sudah ada, hanya dae + stl
        opsi: --px 4096 (lebar png)   --no-png (jangan render ulang png)   --threshold 85
Butuh: poppler-utils (pdftoppm), pyyaml, numpy, pillow, opencv-python-headless, mapbox-earcut."""
import argparse
import os
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

DAE = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_images>
    <image id="track_png" name="track_png"><init_from>track.png</init_from></image>
  </library_images>
  <library_effects>
    <effect id="track_fx">
      <profile_COMMON>
        <newparam sid="track_surface"><surface type="2D"><init_from>track_png</init_from></surface></newparam>
        <newparam sid="track_sampler"><sampler2D><source>track_surface</source></sampler2D></newparam>
        <technique sid="common">
          <phong>
            <emission><color>0 0 0 1</color></emission>
            <ambient><color>1 1 1 1</color></ambient>
            <diffuse><texture texture="track_sampler" texcoord="UVMap"/></diffuse>
            <specular><color>0 0 0 1</color></specular>
            <shininess><float>1</float></shininess>
          </phong>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="track_mat" name="track_mat"><instance_effect url="#track_fx"/></material>
  </library_materials>
  <library_geometries>
    <geometry id="track_geo" name="track">
      <mesh>
        <source id="pos"><float_array id="pos_a" count="12">{x0:g} {y0:g} 0.001 {x1:g} {y0:g} 0.001 {x1:g} {y1:g} 0.001 {x0:g} {y1:g} 0.001</float_array>
          <technique_common><accessor source="#pos_a" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
        <source id="nrm"><float_array id="nrm_a" count="3">0 0 1</float_array>
          <technique_common><accessor source="#nrm_a" count="1" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
        <source id="uv"><float_array id="uv_a" count="8">0 0 1 0 1 1 0 1</float_array>
          <technique_common><accessor source="#uv_a" count="4" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
        <vertices id="vtx"><input semantic="POSITION" source="#pos"/></vertices>
        <triangles material="track_mat" count="2">
          <input semantic="VERTEX" source="#vtx" offset="0"/>
          <input semantic="NORMAL" source="#nrm" offset="1"/>
          <input semantic="TEXCOORD" source="#uv" offset="2" set="0"/>
          <p>0 0 0  1 0 1  2 0 2   0 0 0  2 0 2  3 0 3</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene" name="Scene">
      <node id="track" name="track" type="NODE">
        <instance_geometry url="#track_geo">
          <bind_material><technique_common>
            <instance_material symbol="track_mat" target="#track_mat"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material>
          </technique_common></bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>
"""

if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('arena')
    ap.add_argument('--px', type=int, default=4096, help='lebar track.png hasil render PDF (piksel)')
    ap.add_argument('--no-png', action='store_true', help='jangan render ulang track.png')
    ap.add_argument('--threshold', type=int, default=85)
    a = ap.parse_args()

    cfg = yaml.safe_load(open(os.path.join(ROOT, 'config', 'arenas.yaml')))
    if a.arena not in cfg or not isinstance(cfg[a.arena], dict):
        sys.exit(f"arena '{a.arena}' tidak ada di config/arenas.yaml (ada: "
                 f"{', '.join(k for k, v in cfg.items() if isinstance(v, dict))})")
    ar = cfg[a.arena]
    w, h = float(ar['width']), float(ar['height'])
    d = os.path.join(HERE, 'models', a.arena, 'meshes')
    os.makedirs(d, exist_ok=True)
    png = os.path.join(d, 'track.png')

    if ar.get('pdf') and not a.no_png:
        pdf = os.path.join(ROOT, ar['pdf'])
        subprocess.run(['pdftoppm', '-scale-to-x', str(a.px), '-scale-to-y', '-1', '-png', '-singlefile', pdf,
                        png[:-4]], check=True)
        print(f'png : {png}  <- {pdf}')
    if not os.path.exists(png):
        sys.exit(f'{png} tidak ada (arena tanpa pdf harus membawa track.png sendiri)')

    from PIL import Image
    iw, ih = Image.open(png).size
    if abs(iw / ih - w / h) > 0.005:
        print(f'PERINGATAN: rasio gambar {iw}x{ih} ({iw / ih:.4f}) != width/height arenas.yaml ({w / h:.4f}) -> map akan gepeng')

    with open(os.path.join(d, 'track.dae'), 'w') as f:
        f.write(DAE.format(x0=-w / 2, x1=w / 2, y0=-h / 2, y1=h / 2))
    print(f'dae : {os.path.join(d, "track.dae")}  ({w} x {h} m)')

    from make_line_mesh import build, write_stl
    out = os.path.join(d, 'track_black.stl')
    V, T, n, (W, H) = build(png, w, h, 0.001, a.threshold)
    write_stl(out, V, T)
    print(f'stl : {out}: {n} area hitam, {len(T)} segitiga, {os.path.getsize(out) / 1e6:.2f} MB (gambar {W}x{H})')
