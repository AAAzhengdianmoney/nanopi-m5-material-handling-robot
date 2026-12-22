from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_enclosure import (ROOT, NULL, base, circle, dynamic, feature, mm,
                             polygon, reopen_and_review, save_as, value)

# name, X, Z, bounding width and height, clipped-corner leg (millimetres).
# The rear panel's inner and outer faces are at Y=65.4 and 67.2.
PORTS = (
    ('USB-C PD', 7.0, 10.3, 10.6, 5.2, 1.2),
    ('RJ45 1', 22.02, 15.6, 16.8, 15.0, .6),
    ('RJ45 2', 40.11, 15.6, 16.8, 15.0, .6),
    ('Stacked USB-A', 57.81, 16.8, 16.0, 17.6, .6),
    ('Vertical HDMI', 72.34, 17.6, 8.4, 18.2, .8),
)
AUDIO = (83.72, 11, 8.2)


def cut_ports(model):
    sm = model.SketchManager
    model.ClearSelection2(True)
    assert any(model.Extension.SelectByID2(p, 'PLANE', 0., 0., 0., False, 0, NULL, 0)
               for p in ('Top Plane', '上视基准面'))
    sm.InsertSketch(True)
    sketch = value(sm, 'ActiveSketch')
    sm.AddToDB = True
    try:
        for _, x, z, w, h, c in PORTS:
            l, r, b, t = x-w/2, x+w/2, z-h/2, z+h/2
            contour = [(l+c,b),(r-c,b),(r,b+c),(r,t-c),(r-c,t),(l+c,t),(l,t-c),(l,b+c)]
            polygon(sm, [(u,-v) for u,v in contour])  # top-plane local Y = -world Z
        x, z, d = AUDIO
        circle(sm, x, -z, d)
    finally:
        sm.AddToDB = False
    name = value(sketch, 'Name')
    sm.InsertSketch(True)
    profile = model.FeatureByName(name)
    profile.Name = 'Six I-O openings - profile'
    model.ClearSelection2(True)
    assert profile.Select2(False, 0)
    cut = model.FeatureManager.FeatureCut4(
        True,False,True,0,0,mm(4),0.,False,False,False,False,0.,0.,False,False,
        False,False,False,True,True,False,False,False,3,mm(64),False,False)
    assert cut is not None, 'Six port cut failed'
    cut.Name = 'Six I-O openings'


def main():
    sw = dynamic.Dispatch('SldWorks.Application')
    path = ROOT/'NanoPi_M5_2411_Base_v2.SLDPRT'
    assert not path.exists() and not path.with_suffix('.stl').exists()
    model = sw.NewDocument(sw.GetUserPreferenceStringValue(8),0,0.,0.)
    assert model is not None
    try:
        base(model)
        feature(model,'Recessed connector panel 1.8 mm',29,
                lambda sm: polygon(sm,[(-1.5,65.4),(91.5,65.4),(91.5,67.2),(-1.5,67.2)]))
        cut_ports(model)
        assert model.ForceRebuild3(False)
        model.ClearSelection2(True)
        model.ShowNamedView2('',5)  # view straight onto the connector side (+Y)
        model.ViewZoomtofit2()
        save_as(model,path)
        save_as(model,path.with_suffix('.stl'))
    finally:
        sw.CloseDoc(value(model,'GetTitle'))
    reopen_and_review(sw,path,29)


if __name__ == '__main__':
    main()
