#!/usr/bin/env python3
"""Write a stand-in for the Gazebo model 'small_box' used by MAP1/MAP2.

The worlds reference model://small_box/meshes/small_box.dae, which is not in
the public Gazebo model database. This writes a plain 0.4 x 0.23 x 0.18 m box
(the size of the collision geometry in the worlds) as a Collada mesh so that
the box is visible to the camera and the GPU lidar.

Usage: make_small_box.py <models_dir>
"""
import os
import sys

SIZE = (0.4, 0.23, 0.18)

DAE = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_effects>
    <effect id="brown-effect"><profile_COMMON><technique sid="common"><lambert>
      <diffuse><color>0.6 0.45 0.3 1</color></diffuse>
    </lambert></technique></profile_COMMON></effect>
  </library_effects>
  <library_materials>
    <material id="brown" name="brown"><instance_effect url="#brown-effect"/></material>
  </library_materials>
  <library_geometries>
    <geometry id="box-mesh" name="box">
      <mesh>
        <source id="box-pos">
          <float_array id="box-pos-array" count="24">{pos}</float_array>
          <technique_common><accessor source="#box-pos-array" count="8" stride="3">
            <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
          </accessor></technique_common>
        </source>
        <vertices id="box-vtx"><input semantic="POSITION" source="#box-pos"/></vertices>
        <triangles material="brown" count="12">
          <input semantic="VERTEX" source="#box-vtx" offset="0"/>
          <p>{tris}</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="scene">
      <node id="box" name="box">
        <instance_geometry url="#box-mesh"><bind_material><technique_common>
          <instance_material symbol="brown" target="#brown"/>
        </technique_common></bind_material></instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""

CONFIG = """<?xml version="1.0"?>
<model>
  <name>small_box</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <description>Stand-in box mesh for the Star-Searcher worlds.</description>
</model>
"""

SDF = """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="small_box">
    <static>true</static>
    <link name="link">
      <collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
      <visual name="visual"><geometry><mesh><uri>model://small_box/meshes/small_box.dae</uri></mesh></geometry></visual>
    </link>
  </model>
</sdf>
"""


def main():
    root = os.path.join(sys.argv[1], "small_box")
    os.makedirs(os.path.join(root, "meshes"), exist_ok=True)
    hx, hy, hz = (s / 2.0 for s in SIZE)
    corners = [(x, y, z) for z in (-hz, hz) for y in (-hy, hy) for x in (-hx, hx)]
    pos = " ".join("%g %g %g" % c for c in corners)
    faces = [(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4),
             (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]
    tris = " ".join("%d %d %d" % f for f in faces)
    with open(os.path.join(root, "meshes", "small_box.dae"), "w", encoding="utf-8") as f:
        f.write(DAE.format(pos=pos, tris=tris))
    with open(os.path.join(root, "model.config"), "w", encoding="utf-8") as f:
        f.write(CONFIG)
    with open(os.path.join(root, "model.sdf"), "w", encoding="utf-8") as f:
        f.write(SDF.format(sx=SIZE[0], sy=SIZE[1], sz=SIZE[2]))


if __name__ == "__main__":
    main()
