from pathlib import Path
import xml.etree.ElementTree as ET
root = Path(__file__).resolve().parents[1] / 'outputs'
from ament_index_python.packages import get_package_share_path
from training_sim.field import prepare_field
sim = get_package_share_path('training_sim')
prepare_field(sim/'config/field.yaml',sim/'assets/labels',root/'world',7,1.)
world = ET.parse(root / 'world/training_room.sdf')
model = ET.parse(root / 'robot.sdf').find('model')
pose = ET.SubElement(model,'pose')
world.find('world').append(model)
for name, xyz in [('pickup', '.855 .5 .004'), ('start', '-.4 0 .004')]:
    pose.text = xyz+' 0 0 0'
    world.write(root/(name+'.sdf'),encoding='utf-8')
