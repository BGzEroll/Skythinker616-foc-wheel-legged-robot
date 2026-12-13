import FreeCAD as App
import Mesh,Part,json
from pathlib import Path
root=Path(__file__).parent
for n in ['GB4310CP-10','2804','robot']:
    sh=Part.read(str(root/(n+'.step')))
    print(n,len(sh.Solids),sh.isValid(),sh.optimalBoundingBox(),flush=True)
doc=App.openDocument(str((root/'轮腿车-精细总装.FCStd')))
print('loaded',doc.Label,len(doc.Objects))
for deg in [15,45,65,33]:
    doc.Pose.Flex=deg
    doc.recompute()
    print(deg,doc.Pose.HipZ.Value,doc.MainBoardMetal.getGlobalPlacement().Base, [o.Name for o in doc.Objects if 'Invalid' in o.State])
print('mass',sum(o.Mass_g for o in doc.Objects if 'Mass_g' in o.PropertiesList))
for o in doc.Objects:
    if o.TypeId=='Mesh::Feature' and not o.Name[-1].isdigit() and not o.Name.startswith('Wheel'):
        print(o.Name,o.Mesh.CountFacets,o.Mesh.BoundBox)

