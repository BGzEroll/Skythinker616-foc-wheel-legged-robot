"""独立组件副本，保留原生网格、形状和质量属性。"""
import FreeCAD as App,FreeCADGui as Gui
def export(doc,root,log):
    out=root/'零部件'
    out.mkdir(exist_ok=True)
    parts=[o for o in doc.Assembly.Group if o.TypeId=='App::Part']
    for comp in parts:
        d=App.newDocument('Component')
        d.Label=comp.Label
        obj=d.copyObject(comp,True)
        obj.Placement=App.Placement()
        d.recompute()
        assert not [o.Name for o in d.Objects if not o.isValid()]
        assert abs(comp.Mass_g-obj.Mass_g)<1e-7
        v=Gui.activeDocument().activeView()
        v.setCameraOrientation(App.Rotation(App.Vector(),App.Vector(0,0,1),App.Vector(.6,1,.48),'ZYX'))
        v.fitAll()
        d.saveAs(str(out/(comp.Label+'.FCStd')))
        log('component',comp.Label,len(d.Objects),obj.Mass_g)
        App.closeDocument(d.Name)
    App.setActiveDocument(doc.Name)
