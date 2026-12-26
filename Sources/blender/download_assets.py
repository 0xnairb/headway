import json,os,urllib.request as u,concurrent.futures as cf
def get(url,to):
    if os.path.exists(to): return
    os.makedirs(os.path.dirname(to),exist_ok=True)
    r=u.Request(url,headers={'User-Agent':'asset-fetch/1.0'}); open(to,'wb').write(u.urlopen(r,timeout=40).read())
J=[]
for t in "gravel_stones concrete_wall_006 concrete_slab_wall brick_wall_10 brick_wall_003 long_white_tiles concrete_floor_worn_001 gravel_concrete_03 rusty_metal_02 rust_coarse_01 metal_plate corrugated_iron".split():
    for m in('diff','nor_gl','arm'): J.append((f'https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/{t}/{t}_{m}_2k.jpg',f'tex/{t}_{m}.jpg'))
J+=[('https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/4k/industrial_sunset_puresky_4k.hdr','hdr/sky4k.hdr')]
def model(m):
    d=json.loads(u.urlopen(u.Request(f'https://api.polyhaven.com/files/{m}',headers={'User-Agent':'asset-fetch/1.0'}),timeout=30).read())['gltf']['1k']['gltf']
    return [(d['url'],f'mod/{m}/{m}.gltf')]+[(v['url'],f'mod/{m}/{k}') for k,v in d['include'].items()]
with cf.ThreadPoolExecutor(20) as ex:
    for r in ex.map(model,"concrete_road_barrier utility_box_01 utility_box_02 shrub_04 mounted_fluorescent_lights barrel_03 modular_street_seating weed_plant_02".split()): J+=r
    def g(j):
        try: get(*j)
        except Exception as e: return f'{j[1]} {e}'
    print([r for r in ex.map(g,J) if r])
