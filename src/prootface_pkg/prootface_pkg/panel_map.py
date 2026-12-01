"""Convert explicitly ordered physical grid coordinates to an atlas wiring map."""
import argparse
import json
import math
from pathlib import Path
import statistics

from prootface.demo import validate_panel_layout
from .atlas_mapping import AtlasMap


def convert(coordinates, layout, width, height, leds_per_strip, strips, right_grid=None, left_grid='canonical'):
    layout=validate_panel_layout(layout)
    if any(type(v) is not int or v<=0 for v in (width,height,leds_per_strip,strips)):
        raise ValueError('Dimensions and driver counts must be positive integers')
    if left_grid not in ('canonical','mirrored'):
        raise ValueError('left_grid must be canonical or mirrored')
    if right_grid not in (None,'canonical','mirrored'):
        raise ValueError('right_grid must be canonical or mirrored')
    if not isinstance(coordinates,list) or len(coordinates)!=leds_per_strip*strips:
        raise ValueError('Ordered coordinates must match LEDs per strip times actual driver strips')
    points=layout['positions']
    axes=[sorted({p[k] for p in points}) for k in (0,1)]
    if any(len(a)<2 for a in axes):
        raise ValueError('Visual layout must contain a two-dimensional LED lattice')
    pitch=[statistics.median(b-a for a,b in zip(axis,axis[1:]) if b-a>1e-3) for axis in axes]
    lookup={}
    for point in points:
        raw=[(point[k]-axes[k][0])/pitch[k] for k in (0,1)]
        cell=tuple(round(v) for v in raw)
        if any(abs(raw[k]-cell[k])>1e-3 for k in (0,1)) or cell in lookup:
            raise ValueError('Layout is not a uniform lattice; supply a measured atlas map directly')
        lookup[cell]=point
    last_column=max(c[0] for c in lookup)
    source_width,source_height=layout['frame_size']
    scale=layout['fit']['mm_per_pixel'];offset=layout['fit']['offset_mm']
    pixels=[]
    for entry in coordinates:
        if entry is None:
            pixels.append(None);continue
        if (not isinstance(entry,(list,tuple)) or len(entry)!=3 or entry[0] not in ('left','right')
                or any(type(v) is not int for v in entry[1:])):
            raise ValueError('Entries must be [left|right, grid_column, grid_row] or null')
        side,x,y=entry
        if side=='right' and right_grid is None:
            raise ValueError('Choose right_grid explicitly: canonical or mirrored')
        orientation=left_grid if side=='left' else right_grid
        if orientation=='mirrored':
            x=last_column-x
        if (x,y) not in lookup:
            raise ValueError('Coordinate is not a populated site in the supplied layout: '+str(entry))
        mm=lookup[x,y]
        u=(mm[0]-offset[0])/scale*width/source_width
        v=(mm[1]-offset[1])/scale*height/source_height
        if side=='right':
            u=width-1-u
        u,v=math.floor(u+.5),math.floor(v+.5)
        pixels.append([side,u,v] if 0<=u<width and 0<=v<height else None)
    result=dict(schema=1,side_width=width,side_height=height,leds_per_strip=leds_per_strip,
                num_strips=strips,pixels=pixels)
    AtlasMap(result)
    return result


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    inputs=p.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--panel',action='append',help='SIDE:id.txt; files concatenated in exactly this driver order')
    inputs.add_argument('--wiring',type=Path,help='JSON array of [side,column,row] or null in actual strip-major order')
    p.add_argument('--layout',type=Path,required=True)
    p.add_argument('--left-grid',choices=['canonical','mirrored'],default='canonical')
    p.add_argument('--right-grid',choices=['canonical','mirrored'])
    p.add_argument('--side-width',type=int,default=256)
    p.add_argument('--side-height',type=int,default=144)
    p.add_argument('--leds-per-strip',type=int,required=True)
    p.add_argument('--strips',type=int,required=True)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args(argv)
    try:
        coordinates=json.loads(args.wiring.read_text()) if args.wiring else []
        for item in args.panel or []:
            side,name=item.split(':',1)
            for line in Path(name).expanduser().read_text().splitlines():
                if not line.strip():continue
                x,y=map(int,line.split())
                coordinates.append([side,x,y])
        result=convert(coordinates,json.loads(args.layout.read_text()),args.side_width,args.side_height,
                       args.leds_per_strip,args.strips,args.right_grid,args.left_grid)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(result,separators=(',',':'))+'\n')
    except (OSError,ValueError,TypeError,KeyError) as exc:
        p.exit(2,'Cannot build wiring map: '+str(exc)+'\n')
    print(f'Wrote {len(result["pixels"])} driver slots to {args.output}; wiring order was supplied, not inferred.')


if __name__=='__main__':
    main()
