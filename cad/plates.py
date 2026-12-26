"""Generate standard geometry-only 3MF build plates from oriented STL files."""
import struct,glob,zipfile,os
from pathlib import Path
from xml.etree import ElementTree as ET
def plate(fname,items):
    root=ET.Element('model',{'unit':'millimeter','xml:lang':'en-US','xmlns':'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'})
    res=ET.SubElement(root,'resources');build=ET.SubElement(root,'build')
    boxes=[]
    for idx,(key,x,y) in enumerate(items,1):
        file=glob.glob(('Test/' if key.startswith('T') else 'Print/')+key+'_*.stl')[0]
        data=Path(file).read_bytes()
        ob=ET.SubElement(res,'object',{'id':str(idx),'type':'model','name':Path(file).stem})
        mesh=ET.SubElement(ob,'mesh');vs=ET.SubElement(mesh,'vertices');ts=ET.SubElement(mesh,'triangles')
        pts={}
        for i in range(84,len(data),50):
            ids=[]
            for j in range(3):
                p=struct.unpack_from('<3f',data,i+12+j*12)
                if p not in pts:
                    pts[p]=str(len(pts));ET.SubElement(vs,'vertex',dict(zip('xyz',map(lambda v:'%.7f'%v,p))))
                ids.append(pts[p])
            ET.SubElement(ts,'triangle',dict(zip(('v1','v2','v3'),ids)))
        X=x+max(p[0] for p in pts);Y=y+max(p[1] for p in pts)
        assert x>=4 and y>=4 and X<=252 and Y<=252 and all(X<=i-3 or x>=k+3 or Y<=j-3 or y>=l+3 for i,j,k,l in boxes)
        boxes.append((x,y,X,Y))
        ET.SubElement(build,'item',{'objectid':str(idx),'transform':'1 0 0 0 1 0 0 0 1 %s %s 0'%(x,y)})
    with zipfile.ZipFile('Plates/'+fname+'.3mf','w',compression=zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml','<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr('_rels/.rels','<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr('3D/3dmodel.model',ET.tostring(root,encoding='utf-8',xml_declaration=True))
Path('Plates').mkdir(exist_ok=True)
