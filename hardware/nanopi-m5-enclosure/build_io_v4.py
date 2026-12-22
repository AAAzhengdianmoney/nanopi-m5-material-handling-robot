import json
from PIL import Image
from build_enclosure import ROOT, dynamic, feature, out_integer, save_as, value
from build_io_v3 import build, rectangle


def main():
    path = ROOT/'NanoPi_M5_2411_Base_v4.SLDPRT'
    stl = path.with_suffix('.STL')
    assert not path.exists() and not stl.exists()
    sw = dynamic.Dispatch('SldWorks.Application')
    model = sw.NewDocument(sw.GetUserPreferenceStringValue(8),0,0.,0.)
    assert model is not None
    cut_name = 'CSI0 slot 16.8 x 2.1'
    try:
        build(model)
        feature(model, cut_name, 2.1,
                lambda sm: rectangle(sm, 33.376-8.4, -7.5, 33.376+8.4, -4.),
                cut=True, offset=5.1)
        assert model.ForceRebuild3(False)
        model.ClearSelection2(True)
        model.ShowNamedView2('',7)
        model.ViewZoomtofit2()
        save_as(model,path)
        save_as(model,stl)
    finally:
        sw.CloseDoc(value(model,'GetTitle'))

    err, warn = out_integer(), out_integer()
    assert not sw.GetOpenDocumentByName(str(path))
    model = sw.OpenDoc6(str(path),1,3,'',err,warn)
    assert model is not None
    try:
        assert err.value == warn.value == 0 and model.ForceRebuild3(False)
        assert len(model.GetBodies2(0,False) or ()) == 1
        box = [round(v*1000,3) for v in model.GetPartBox(True)]
        assert box == [-9,-7,0,99,69,29], box
        cut = model.FeatureByName(cut_name)
        profile = value(cut,'GetFirstSubFeature')
        assert value(profile,'GetTypeName2') == 'ProfileFeature'
        review = ROOT/'review'
        report = {'file':path.name,'bbox_mm':box,'solid_bodies':1,'open_warnings':warn.value,
                  'cut':cut_name,'profile':value(profile,'Name'),
                  'constrained_status':value(value(profile,'GetSpecificFeature2'),'GetConstrainedStatus'),
                  'previews':[]}
        for suffix, view in [('isometric',7),('ribbon-face',6),('board-plan',1),('card-face',4)]:
            model.ClearSelection2(True)
            model.ShowNamedView2('',view)
            model.ViewZoomtofit2()
            bmp = review/f'{path.stem}-{suffix}.bmp'
            assert model.SaveBMP(str(bmp),1600,1000) and bmp.is_file()
            with Image.open(bmp) as image:
                if suffix == 'card-face':
                    image = image.rotate(-90,expand=True)
                image.save(bmp.with_suffix('.png'))
            bmp.unlink()
            report['previews'].append(bmp.with_suffix('.png').name)
        (review/f'{path.stem}-review.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        print(report)
    finally:
        sw.CloseDoc(value(model,'GetTitle'))


if __name__ == '__main__':
    main()
