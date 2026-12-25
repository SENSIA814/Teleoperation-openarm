"""Filter the temporary RViz model only. Never use this output for dynamics."""
import sys
import xml.etree.ElementTree as ET

import numpy as np


FINGERS = {f"openarm_{arm}_{side}_finger"
           for arm in ("left", "right") for side in ("left", "right")}


def prepare_view(root):
    if root.find(".//ros2_control") is not None:
        raise ValueError("Expected a visualization-only URDF")
    for link in root.findall("link"):
        if link.get("name") not in FINGERS:
            continue
        tensor = link.find("inertial/inertia")
        if tensor is None:
            continue
        xx, yy, zz, xy, xz, yz = (float(tensor.attrib[key])
                                  for key in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
        a, b, c = np.linalg.eigvalsh([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        # The original parallel-link fingers violate the principal-moment triangle
        # inequality. Omit their optional inertial block instead of inventing CAD
        # values. Corrected upstream tensors will pass through unchanged.
        if a + b < c:
            link.remove(link.find("inertial"))
    return root


if __name__ == "__main__":
    model = ET.parse(sys.stdin.buffer)
    prepare_view(model.getroot())
    model.write(sys.stdout.buffer, encoding="utf-8", xml_declaration=True)
