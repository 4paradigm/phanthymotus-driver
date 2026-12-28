"""Convert a T800 XYZ PCD into a conservative Nav2 2-D occupancy map."""
from __future__ import annotations
import argparse, math, struct
from pathlib import Path
import numpy as np

def read_pcd(path):
    with open(path, 'rb') as f:
        header, raw = {}, []
        while True:
            line=f.readline()
            if not line: raise ValueError('PCD header ended before DATA')
            text=line.decode('ascii').strip()
            if text:
                parts=text.split(); header[parts[0]]=parts[1:]
            if text.startswith('DATA '): break
        count=int(header['POINTS'][0]); fields=header.get('FIELDS', [])
        if fields[:3] != ['x','y','z']: raise ValueError('PCD must contain x y z first')
        if header['DATA']==['ascii']:
            points=np.loadtxt(f,dtype=np.float32,ndmin=2,max_rows=count)
        elif header['DATA']==['binary']:
            points=np.frombuffer(f.read(),dtype='<f4',count=count*len(fields)).reshape(count,len(fields))[:,:3]
        else: raise ValueError('only ASCII and binary PCD are supported')
    if points.shape != (count,3) or not np.isfinite(points).all(): raise ValueError('invalid PCD points')
    return points

def convert(points, resolution=.05, z_min=-2., z_max=1.5, margin=.5):
    if resolution <= 0 or z_min >= z_max: raise ValueError('invalid map parameters')
    points=points[(points[:,2]>=z_min)&(points[:,2]<=z_max)]
    if len(points)<10: raise ValueError('too few points after height filter')
    lo=points[:,:2].min(axis=0)-margin; hi=points[:,:2].max(axis=0)+margin
    width,height=np.ceil((hi-lo)/resolution).astype(int)+1
    grid=np.full((height,width),-1,dtype=np.int8)
    cells=np.floor((points[:,:2]-lo)/resolution).astype(int)
    valid=(cells[:,0]>=0)&(cells[:,0]<width)&(cells[:,1]>=0)&(cells[:,1]<height)
    grid[cells[valid,1],cells[valid,0]]=100
    return grid, (float(lo[0]),float(lo[1])), float(resolution)

def write_map(grid, origin, resolution, prefix):
    prefix=Path(prefix); prefix.parent.mkdir(parents=True,exist_ok=True)
    pgm=prefix.with_suffix('.pgm'); yaml=prefix.with_suffix('.yaml')
    image=np.where(grid==100,0,np.where(grid<0,205,254)).astype(np.uint8)
    with pgm.open('wb') as f:
        f.write(f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode()); f.write(np.flipud(image).tobytes())
    yaml.write_text('image: '+pgm.name+'\nresolution: '+str(resolution)+'\norigin: ['+str(origin[0])+', '+str(origin[1])+', 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return pgm,yaml

def main():
    p=argparse.ArgumentParser(); p.add_argument('pcd',type=Path); p.add_argument('output',type=Path)
    p.add_argument('--resolution',type=float,default=.05); p.add_argument('--z-min',type=float,default=-2.); p.add_argument('--z-max',type=float,default=1.5); p.add_argument('--margin',type=float,default=.5)
    a=p.parse_args(); grid,origin,res=convert(read_pcd(a.pcd),a.resolution,a.z_min,a.z_max,a.margin); pgm,yaml=write_map(grid,origin,res,a.output)
    print({'pgm':str(pgm),'yaml':str(yaml),'width':grid.shape[1],'height':grid.shape[0],'occupied':int((grid==100).sum()),'unknown':int((grid<0).sum())})
if __name__=='__main__': main()
