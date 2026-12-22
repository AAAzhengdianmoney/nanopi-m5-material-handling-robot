from PIL import Image

from build_enclosure import (ROOT, NULL, base, circle, dynamic, feature, mm,
                             out_integer, polygon, reopen_and_review, save_as, value)
from build_io_v2 import cut_ports


def rectangle(sm, x0, y0, x1, y1):
    polygon(sm, [(x0,y0),(x1,y0),(x1,y1),(x0,y1)])


def cut_buttons(model):
    sm = model.SketchManager
    model.ClearSelection2(True)
    assert any(model.Extension.SelectByID2(p, 'PLANE', 0., 0., 0., False, 0, NULL, 0)
               for p in ('Top Plane', '上视基准面'))
    sm.InsertSketch(True)
    sketch = value(sm, 'ActiveSketch')
    sm.AddToDB = True
    try:
        for x in (70.39, 80.39):
            circle(sm, x, -10.45, 3.2)
    finally:
        sm.AddToDB = False
    name = value(sketch, 'Name')
    sm.InsertSketch(True)
    profile = model.FeatureByName(name)
    profile.Name = 'USER and POWER access - profile'
    model.ClearSelection2(True)
    assert profile.Select2(False, 0)
    # Same Top Plane as v2, but cut towards -Y from Y=0 (no offset).
    cut = model.FeatureManager.FeatureCut4(
        True,False,False,0,0,mm(8),0.,False,False,False,False,0.,0.,False,False,
        False,False,False,True,True,False,False,False,0,0.,False,False)
    assert cut is not None, 'Button cut failed'
    cut.Name = 'USER and POWER access DIA 3.2'


def build(model):
    base(model)
    feature(model, 'Recessed connector panel 1.8 mm', 29,
            lambda sm: rectangle(sm, -1.5, 65.4, 91.5, 67.2))
    cut_ports(model)

    def close_sides(sm):
        rectangle(sm, -9, 4.8, -5, 43.2)
        rectangle(sm, 95, 4.8, 99, 43.2)
        rectangle(sm, 61.8, -7, 91.2, -4.4)

    def cut_ribbons(sm):
        for x in (15.52, 51.23):
            rectangle(sm, x-8.4, -7.5, x+8.4, -4.)

    feature(model, 'Close three grouped side reliefs', 29, close_sides)
    feature(model, 'DSI and CSI1 slots 16.8 x 2.1', 2.1, cut_ribbons, cut=True, offset=5.1)
    cut_buttons(model)
    feature(model, 'microSD recessed throat stock', 9.6,
            lambda sm: rectangle(sm, 90.7, 9.75, 96, 27.25), offset=5.6)
    feature(model, 'microSD slot 13.5 x 2.8', 2.8,
            lambda sm: rectangle(sm, 90.4, 11.75, 99.5, 25.25), cut=True, offset=9.)
    feature(model, 'microSD outer access recess', 7.6,
            lambda sm: rectangle(sm, 92.1, 10.75, 99.5, 26.25), cut=True, offset=6.6)


def main():
    path = ROOT/'NanoPi_M5_2411_Base_v3.SLDPRT'
    assert not path.exists() and not path.with_suffix('.stl').exists()
    sw = dynamic.Dispatch('SldWorks.Application')
    print('SolidWorks:', value(sw, 'RevisionNumber'), flush=True)
    model = sw.NewDocument(sw.GetUserPreferenceStringValue(8),0,0.,0.)
    assert model is not None
    try:
        build(model)
        assert model.ForceRebuild3(False)
        assert len(model.GetBodies2(0,False) or ()) == 1
        model.ClearSelection2(True)
        model.ShowNamedView2('',7)
        model.ViewZoomtofit2()
        save_as(model,path)
        save_as(model,path.with_suffix('.stl'))
    finally:
        sw.CloseDoc(value(model,'GetTitle'))
    reopen_and_review(sw,path,29)

    err, warn = out_integer(), out_integer()
    model = sw.OpenDoc6(str(path),1,3,'',err,warn)
    assert model is not None and err.value == 0 and warn.value == 0
    try:
        for name, view in [('connector-face',5),('ribbon-face',6),('card-face',4)]:
            model.ShowNamedView2('',view)
            model.ViewZoomtofit2()
            bmp = ROOT/'review'/f'{path.stem}-{name}.bmp'
            assert model.SaveBMP(str(bmp),1200,900), bmp
            with Image.open(bmp) as image:
                image.save(bmp.with_suffix('.png'))
            bmp.unlink()
    finally:
        sw.CloseDoc(value(model,'GetTitle'))


if __name__ == '__main__':
    main()
