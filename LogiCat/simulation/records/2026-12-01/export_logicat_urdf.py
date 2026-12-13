#!/usr/bin/env python3
"""Expand LogiCat's robot URDF for Isaac's URDF importer (same steps as waffle_mpx tools/export_urdf.py).

LogiCat's xacro has no use_sim argument; the D435 optical frames that the Isaac cameras attach to are
only generated with nominal extrinsics, which LogiCat enables through use_fake_hardware.
"""
import sys
from pathlib import Path
import xml.etree.ElementTree as ET
import xacro
from ament_index_python.packages import get_package_share_directory as share

out = Path(sys.argv[1])
pkg_dir = Path(share('turtlebot3_manipulation_description'))
model = pkg_dir / 'urdf/turtlebot3_manipulation.urdf.xacro'
root = ET.fromstring(xacro.process_file(str(model), mappings={'use_fake_hardware': 'true'}).toxml())
for control in root.findall('ros2_control'):
    root.remove(control)
for mesh in root.findall('.//mesh'):
    pkg, path = mesh.get('filename').removeprefix('package://').split('/', 1)
    mesh.set('filename', str((Path(share(pkg)) / path).resolve(strict=True)))
ET.ElementTree(root).write(out, encoding='utf-8', xml_declaration=True)
print('description package:', pkg_dir.resolve())
print('links:', len(root.findall('link')), 'joints:', len(root.findall('joint')))
