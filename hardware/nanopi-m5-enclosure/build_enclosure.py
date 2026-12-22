from pathlib import Path
from types import MethodType
import json
from math import isclose
import sys

from PIL import Image
import pythoncom
from win32com.client import VARIANT, dynamic

ROOT = Path(__file__).parent
NULL = VARIANT(pythoncom.VT_DISPATCH, None)
OUTLINE = [(-5,-7),(95,-7),(99,-3),(99,65),(95,69),(-5,69),(-9,65),(-9,-3)]
PCB = [(3,3),(87,3),(87,47),(3,47)]
COVER = [(-4.6,-2),(94.6,-2),(94.6,64),(-4.6,64)]


def value(obj, name):
    member = getattr(obj, name)
    return member() if isinstance(member, MethodType) else member


def mm(n):
    return n/1000


def out_integer():
    return VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


def polygon(sm, points):
    for (x,y),(u,v) in zip(points,points[1:]+points[:1]):
        assert sm.CreateLine(mm(x),mm(y),0.,mm(u),mm(v),0.), (x,y,u,v)


def circle(sm, x, y, diameter):
    assert sm.CreateCircleByRadius(mm(x),mm(y),0.,mm(diameter/2)), (x,y,diameter)


def slot(x1, x2, y):
    d = 1.6
    return [(x1+d,y-d),(x2-d,y-d),(x2,y),(x2-d,y+d),(x1+d,y+d),(x1,y)]


def feature(model, title, depth, draw, *, cut=False, offset=0.):
    print('Building', title, flush=True)
    sm = model.SketchManager
    model.ClearSelection2(True)
    assert any(model.Extension.SelectByID2(plane,'PLANE',0.,0.,0.,False,0,NULL,0)
               for plane in ('Front Plane','前视基准面')), 'Front plane not found'
    sm.InsertSketch(True)
    sk = value(sm,'ActiveSketch')
    sm.AddToDB = True
    sm.DisplayWhenAdded = False
    try:
        draw(sm)
    finally:
        sm.DisplayWhenAdded = True
        sm.AddToDB = False
    name = value(sk,'Name')
    sm.InsertSketch(True)
    sketch_feature = model.FeatureByName(name)
    sketch_feature.Name = title + ' - profile'
    model.ClearSelection2(True)
    assert sketch_feature.Select2(False,0), title
    fm = model.FeatureManager
    common = (0,0,mm(depth),0.,False,False,False,False,0.,0.,False,False,False,False)
    start = (3 if offset else 0,mm(offset),False)
    if cut:
        result = fm.FeatureCut4(True,False,True,*common,
                                False,True,True,False,False,False,*start,False)
    else:
        result = fm.FeatureExtrusion3(True,False,False,*common,True,False,True,*start)
    assert result is not None, title
    result.Name = title


def base(model):
    feature(model,'Floor 2.5 mm',2.5,lambda sm: polygon(sm,OUTLINE))
    rear = [(-9,43),(-5,43),(-5,60.3),(-1,60.3),(-1,69),(-5,69),(-9,65)]
    mouth = [(-5,-7),(-1,-7),(-1,5),(-9,5),(-9,-3)]
    front = [(-5,-7),(62,-7),(62,-4.4),(-1,-4.4),(-1,5),(-9,5),(-9,-3)]

    def walls(sm):
        for points in (rear,front,[(90-x,y) for x,y in rear],[(90-x,y) for x,y in mouth]):
            polygon(sm,points)

    def standoffs(sm):
        for x,y in PCB:
            circle(sm,x,y,5.8)
            circle(sm,x,y,2.65)

    def pilots(sm):
        for x,y in COVER:
            circle(sm,x,y,2.65)

    feature(model,'Corner towers and I-O reliefs',29,walls)
    feature(model,'PCB supports 84 x 44 mm',7.5,standoffs)
    feature(model,'Lid screw pilots DIA 2.65',9,pilots,cut=True,offset=21)


def lid(model):
    feature(model,'Vented lid plate 2.4 mm',2.4,lambda sm: polygon(sm,OUTLINE))

    def screws(sm):
        for x,y in COVER:
            circle(sm,x,y,3.4)

    def vents(sm):
        for y in range(13,50,6):
            polygon(sm,slot(15,42,y))
            polygon(sm,slot(48,75,y))

    feature(model,'Cover screw clearance DIA 3.4',3,screws,cut=True)
    feature(model,'Fourteen ventilation slots',3,vents,cut=True)


def save_as(model, path):
    assert not path.exists(), f'Refusing overwrite: {path}'
    e,w = out_integer(),out_integer()
    assert model.Extension.SaveAs(str(path),0,1,NULL,e,w), (path,e.value,w.value)
    assert path.stat().st_size > 84 and e.value == 0, (path,e.value)
    print('Saved',path.name,'warnings:',w.value, flush=True)


def reopen_and_review(sw, path, expected_height):
    errors,warnings = out_integer(),out_integer()
    model = sw.OpenDoc6(str(path),1,3,'',errors,warnings)
    assert model is not None and errors.value == 0, (path,errors.value,warnings.value)
    try:
        assert model.ForceRebuild3(False), f'Reopen rebuild failed: {path.name}'
        bodies = model.GetBodies2(0,False) or ()
        assert len(bodies) == 1, (path.name,len(bodies))
        box = [round(v*1000,4) for v in model.GetPartBox(True)]
        assert all(isclose(a,b,abs_tol=.05) for a,b in zip(box,(-9,-7,0,99,69,expected_height))), box
        data = {'file':path.name,'bbox_mm':box,'solid_bodies':len(bodies),'open_warnings':warnings.value,
                'features':[],'previews':[]}
        f = value(model,'FirstFeature')
        while f is not None:
            type_name = value(f,'GetTypeName2')
            if type_name in {'Boss','BossThin','Cut','CutThin','Extrusion'}:
                data['features'].append({'name':value(f,'Name'),'type':type_name})
            f = value(f,'GetNextFeature')
        for view,id_ in [('isometric',7),('board-plan',1),('port-side',3)]:
            model.ClearSelection2(True)
            model.ShowNamedView2('',id_)
            model.ViewZoomtofit2()
            bmp = ROOT/'review'/f'{path.stem}-{view}.bmp'
            assert model.SaveBMP(str(bmp),1200,900) and bmp.is_file(), bmp
            png = bmp.with_suffix('.png')
            with Image.open(bmp) as image:
                image.save(png)
            bmp.unlink()
            data['previews'].append(png.name)
        (ROOT/'review'/f'{path.stem}-review.json').write_text(json.dumps(data,indent=2),encoding='utf-8')
        print(data, flush=True)
    finally:
        sw.CloseDoc(value(model,'GetTitle'))


def main():
    sw = dynamic.Dispatch('SldWorks.Application')
    sw.Visible = True
    print('SolidWorks',value(sw,'RevisionNumber'),flush=True)
    template = sw.GetUserPreferenceStringValue(8)
    assert Path(template).is_file(), template
    parts = {'Base':(base,29),'Lid':(lid,2.4)}
    for key,(build,height) in parts.items():
        if len(sys.argv)>1 and key not in sys.argv[1:]:
            continue
        path = ROOT/f'NanoPi_M5_2411_{key}.SLDPRT'
        assert not path.exists() and not path.with_suffix('.stl').exists(), path
        model = sw.NewDocument(template,0,0.,0.)
        assert model is not None, 'NewDocument failed'
        try:
            build(model)
            assert model.ForceRebuild3(False), f'Rebuild failed: {key}'
            model.ClearSelection2(True)
            model.ShowNamedView2('',7)
            model.ViewZoomtofit2()
            save_as(model,path)
            save_as(model,path.with_suffix('.stl'))
        finally:
            sw.CloseDoc(value(model,'GetTitle'))
        reopen_and_review(sw,path,height)


if __name__ == '__main__':
    main()
