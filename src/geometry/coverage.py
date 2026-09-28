from math import radians ,cos ,sin ,pi ,atan2 ,degrees 
from typing import List ,Tuple 

from shapely .geometry import (
LineString ,Polygon ,MultiPolygon ,GeometryCollection ,
shape ,mapping ,box 
)
from shapely .affinity import rotate ,translate 
from shapely .ops import split ,unary_union 

class SurveyArea :
    def __init__ (self ,polygon :Polygon ):
        self .polygon =polygon 

    def bounding_box (self ):
        return self .polygon .bounds 

def rotate_polygon (polygon :Polygon ,angle_deg :float ,origin :Tuple [float ,float ]=None )->Polygon :
    """Повернуть полигон на угол (против часовой стрелки), вернуть новый."""
    if origin is None :
        origin =polygon .centroid .coords [0 ]
    return rotate (polygon ,angle_deg ,origin =origin ,use_radians =False )

def line_angle_from_wind (wind_dir_deg :float ,perpendicular :bool =True )->float :
    """
    Возвращает направление галсов в градусах (0 — восток, 90 — север).
    По умолчанию перпендикулярно ветру для устойчивости.
    """
    base =wind_dir_deg +90.0 if perpendicular else wind_dir_deg 
    return base %180.0 

def preferred_line_angle (polygon :Polygon ,wind_dir_deg :float )->float :
    """Выбирает направление галсов: перпендикулярно ветру.
    Отступаем от ветра только если полигон сильно вытянут (>= 2:1)
    и его длинная ось почти совпадает с направлением ветра —
    тогда галсы вдоль длинной оси дают меньше разворотов."""
    perp_to_wind =line_angle_from_wind (wind_dir_deg )
    if polygon .is_empty or polygon .area <1e-9 :
        return perp_to_wind 
    try :
        bbox =polygon .minimum_rotated_rectangle 
    except Exception :
        bbox =polygon .envelope 
    coords =list (bbox .exterior .coords )[:-1 ]
    if len (coords )<2 :
        return perp_to_wind 

    side_lens =[]
    long_axis =0.0 
    for i in range (len (coords )):
        x0 ,y0 =coords [i ]
        x1 ,y1 =coords [(i +1 )%len (coords )]
        dx ,dy =x1 -x0 ,y1 -y0 
        length =(dx *dx +dy *dy )**0.5 
        side_lens .append (length )
    long_len =max (side_lens )if side_lens else 0.0 
    short_len =min (side_lens )if side_lens else 0.0 
    if not side_lens or short_len <=0 or long_len /short_len <2.0 :
        return perp_to_wind 
    i_long =side_lens .index (long_len )
    x0 ,y0 =coords [i_long ]
    x1 ,y1 =coords [(i_long +1 )%len (coords )]
    long_axis =(degrees (atan2 (y1 -y0 ,x1 -x0 ))+360 )%180 
    diff =abs (((long_axis -perp_to_wind +90 )%180 )-90 )
    if diff <=45 :
        return perp_to_wind 
    return (perp_to_wind +90 )%180 

def build_flight_lines (
polygon :Polygon ,
spacing_m :float ,
angle_deg :float ,
offset_m :float =0.0 ,
)->List [LineString ]:
    """
    Строит параллельные галсы через полигон.
    Возвращает отрезки в метрической СК.
    """
    if polygon .is_empty or polygon .area ==0 or spacing_m <=0 :
        return []

    origin =polygon .centroid .coords [0 ]
    rotated_poly =rotate_polygon (polygon ,-angle_deg ,origin =origin )
    minx ,miny ,maxx ,maxy =rotated_poly .bounds 

    lines :List [LineString ]=[]
    y =miny +offset_m 
    while y <=maxy :
        raw =LineString ([(minx -1 ,y ),(maxx +1 ,y )])
        inter =rotated_poly .intersection (raw )
        if not inter .is_empty :
            if inter .geom_type =="MultiLineString":
                for seg in inter .geoms :
                    if seg .length >0 :
                        lines .append (seg )
            elif inter .geom_type =="LineString":
                if inter .length >0 :
                    lines .append (inter )
        y +=spacing_m 

    result =[rotate (line ,angle_deg ,origin =origin ,use_radians =False )for line in lines ]
    return result 

def split_area_for_uavs (
polygon :Polygon ,
n_uavs :int ,
angle_deg :float ,
)->List [Polygon ]:
    """
    Разбивает зону на n_uavs полос перпендикулярно направлению галсов.
    Возвращает список подполигонов.
    """
    if n_uavs <=1 :
        return [polygon ]
    origin =polygon .centroid .coords [0 ]
    rotated =rotate_polygon (polygon ,-angle_deg ,origin =origin )
    minx ,miny ,maxx ,maxy =rotated .bounds 
    width =maxx -minx 
    if width <=0 :
        return [polygon ]
    step =width /n_uavs 

    pieces :List [Polygon ]=[]
    for i in range (n_uavs ):
        x0 =minx +i *step 
        x1 =minx +(i +1 )*step if i <n_uavs -1 else maxx 
        band =box (x0 ,miny -1 ,x1 ,maxy +1 )
        piece =rotated .intersection (band )

        if not piece .is_empty and piece .area >1e-3 :
            pieces .append (rotate (piece ,angle_deg ,origin =origin ,use_radians =False ))
    return pieces if pieces else [polygon ]

def _sweep_normal (lines :List [LineString ])->Tuple [float ,float ]:
    """Единичная нормаль к направлению галсов (ось развёртки змейки)."""
    longest =max (lines ,key =lambda l :l .length )
    (x0 ,y0 ),(x1 ,y1 )=longest .coords [0 ],longest .coords [-1 ]
    dx ,dy =x1 -x0 ,y1 -y0 
    norm =(dx *dx +dy *dy )**0.5 or 1.0 
    return -dy /norm ,dx /norm 

def _sweep_key (line :LineString ,nx :float ,ny :float )->float :
    cx =(line .bounds [0 ]+line .bounds [2 ])/2 
    cy =(line .bounds [1 ]+line .bounds [3 ])/2 
    return cx *nx +cy *ny 

def orient_lines_chain (lines :List [LineString ])->List [LineString ]:
    """Ориентирует уже упорядоченные отрезки так, чтобы перелёт
    от конца предыдущего к началу следующего был минимальным."""
    result :List [LineString ]=[]
    prev_end =None 
    for line in lines :
        coords =list (line .coords )
        if prev_end is not None :
            d_fwd =(coords [0 ][0 ]-prev_end [0 ])**2 +(coords [0 ][1 ]-prev_end [1 ])**2 
            d_rev =(coords [-1 ][0 ]-prev_end [0 ])**2 +(coords [-1 ][1 ]-prev_end [1 ])**2 
            if d_rev <d_fwd :
                coords =coords [::-1 ]
        oriented =LineString (coords )
        result .append (oriented )
        prev_end =oriented .coords [-1 ]
    return result 

def sort_lines_for_boustrophedon (lines :List [LineString ])->List [LineString ]:
    """Сортирует отрезки змейкой вдоль оси, перпендикулярной галсам,
    и ориентирует каждый отрезок так, чтобы перелёт от предыдущего был минимальным."""
    if not lines :
        return lines 
    nx ,ny =_sweep_normal (lines )
    return orient_lines_chain (sorted (lines ,key =lambda l :_sweep_key (l ,nx ,ny )))

def sort_lines_avoiding (
lines :List [LineString ],
forbidden :List [Polygon ],
)->List [LineString ]:
    """Змейка, при которой соседние в маршруте галсы соединены переходом,
    не пересекающим запретные полигоны. Куски одного ряда, разрезанные
    запретной зоной, обрабатываются разными группами — по одному заходу
    на каждую связную сторону."""
    if not lines :
        return lines 
    if not forbidden :
        return sort_lines_for_boustrophedon (lines )

    nx ,ny =_sweep_normal (lines )
    ordered =sorted (lines ,key =lambda l :_sweep_key (l ,nx ,ny ))
    keys =[_sweep_key (l ,nx ,ny )for l in ordered ]

    diffs =sorted (d for d in (keys [i +1 ]-keys [i ]for i in range (len (keys )-1 ))if d >1e-6 )
    thresh =diffs [len (diffs )//2 ]*0.5 if diffs else 1.0 
    rows :List [List [int ]]=[[0 ]]
    for i in range (1 ,len (ordered )):
        if keys [i ]-keys [i -1 ]<thresh :
            rows [-1 ].append (i )
        else :
            rows .append ([i ])

    def connector_clear (a :LineString ,b :LineString )->bool :

        best =None 
        best_d =float ("inf")
        for pa in (a .coords [0 ],a .coords [-1 ]):
            for pb in (b .coords [0 ],b .coords [-1 ]):
                d =(pa [0 ]-pb [0 ])**2 +(pa [1 ]-pb [1 ])**2 
                if d <best_d :
                    best_d =d 
                    best =(pa ,pb )
        link =LineString (best )
        for poly in forbidden :
            if link .intersection (poly ).length >1e-3 :
                return False 
        return True 

    parent =list (range (len (ordered )))

    def find (i ):
        while parent [i ]!=i :
            parent [i ]=parent [parent [i ]]
            i =parent [i ]
        return i 

    def union (i ,j ):
        parent [find (i )]=find (j )

    for r in range (len (rows )-1 ):
        for ia in rows [r ]:
            for ib in rows [r +1 ]:
                if connector_clear (ordered [ia ],ordered [ib ]):
                    union (ia ,ib )

    groups ={}
    for i ,line in enumerate (ordered ):
        groups .setdefault (find (i ),[]).append (line )

    def group_key (group ):
        return min (_sweep_key (l ,nx ,ny )for l in group )

    result :List [LineString ]=[]
    for group in sorted (groups .values (),key =group_key ):
        result .extend (sort_lines_for_boustrophedon (group ))
    return orient_lines_chain (result )
