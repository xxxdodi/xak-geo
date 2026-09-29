from __future__ import annotations 

from datetime import datetime ,timedelta 
from math import pi 
from typing import List ,Tuple ,Optional ,Dict 

from shapely .geometry import Polygon ,LineString ,Point ,shape ,box 
from shapely .ops import unary_union ,split 
from shapely .affinity import rotate 

from src .models import (
Camera ,
UavModel ,
UavInstance ,
MissionConfig ,
NoFlyZone ,
Obstacle ,
LandingSite ,
Flight ,
FlightSegment ,
SegmentKind ,
Point3D ,
Plan ,
PlanAnalytics ,
)
from src .geometry .projections import Projector 
from src .geometry .coverage import (
build_flight_lines ,
preferred_line_angle ,
sort_lines_avoiding ,
)
from src .io .dem import DEM 
from src .planner .energy import available_flight_time ,flight_energy_model ,line_ground_speed_mps 
from src .planner .scheduler import schedule_flights 

TAKEOFF_TIME_S =60.0 
LANDING_TIME_S =60.0 
MIN_SEGMENT_M =5.0 
EPOCH =datetime (1970 ,1 ,1 )
MAX_WINDOW_REPLANS =3 

def _filter_feasible_uavs (
uavs :List [UavModel ],
camera :Camera ,
config :MissionConfig ,
)->Tuple [List [UavModel ],List [str ]]:
    """Отбрасывает БВС, которые не подходят под ветер или высоту съёмки.
    Возвращает (подходящие_БВС, предупреждения).
    """
    altitude_m =camera .gsd_to_altitude (config .gsd_m )
    feasible =[]
    warnings =[]
    for u in uavs :
        if not u .is_feasible_wind (config .wind_speed_mps ):
            warnings .append (
            f"БВС {u .name } исключён: ветер {config .wind_speed_mps } м/с превышает "
            f"предельный {u .max_wind_mps } м/с"
            )
            continue 
        if not u .is_feasible_altitude (altitude_m ):
            warnings .append (
            f"БВС {u .name } исключён: высота съёмки {altitude_m :.1f} м вне диапазона "
            f"[{u .min_altitude_m }, {u .max_altitude_m }] м"
            )
            continue 
        feasible .append (u )
    return feasible ,warnings 

def _sanitize_zone (zone )->Polygon :
    """Чинит невалидную геометрию зоны (самопересечения, петли, 'восьмёрки').
    Возвращает валидный полигон/мультиполигон или бросает понятную ошибку."""
    if zone .is_valid :
        return zone 
    try :
        fixed =zone .buffer (0 )
    except Exception :
        fixed =None 
    if fixed is None or fixed .is_empty or not fixed .is_valid :
        raise ValueError (
        "Геометрия зоны невалидна и не может быть исправлена автоматически "
        "(самопересечения, петли). Проверьте контур зоны."
        )
    return fixed 

def _validate_inputs (
zone :Polygon ,
landing_sites :List [LandingSite ],
uavs :List [UavModel ],
)->None :
    if not uavs :
        raise ValueError ("Не заданы модели БВС")
    if not landing_sites :
        raise ValueError ("Не заданы точки взлёта/посадки")
    if zone .is_empty or zone .area ==0 :
        raise ValueError ("Зона съёмки пуста")

def _active_no_fly_zone_footprints (
zones :List [NoFlyZone ],
altitude_m :float ,
mission_start :datetime ,
mission_end :datetime ,
buffer_deg :float =2e-4 ,
)->List [Polygon ]:
    """Возвращает 2D-полигоны запретных зон, действующих во время миссии на высоте съёмки.
    Делает небольшой буфер, чтобы маршруты не прижимались к границе.
    """
    geoms :List [Polygon ]=[]
    for z in zones :

        active =True 
        if z .time_start and z .time_end :
            active =not (mission_end <z .time_start or mission_start >z .time_end )
        elif z .time_start :
            active =mission_end >=z .time_start 
        elif z .time_end :
            active =mission_start <=z .time_end 
        if not active :
            continue 

        if z .altitude_min_m is not None and altitude_m <z .altitude_min_m :
            continue 
        if z .altitude_max_m is not None and altitude_m >z .altitude_max_m :
            continue 

        try :
            g =shape (z .geometry )
            if not g .is_valid or g .is_empty :
                continue 

            buffered =g .buffer (buffer_deg )
            if buffered .is_valid and not buffered .is_empty :
                geoms .append (buffered )

        except Exception :
            continue 
    return geoms 

def _apply_obstacle_buffers (
lines :List [LineString ],
obstacles :List [Obstacle ],
altitude_m :float ,
projector :Projector ,
)->List [LineString ]:
    """Обрезает линии съёмки по буферу препятствий, если высота полёта ниже опасной.
    Препятствия проецируются в метрическую СК перед буферизацией.
    """
    if not obstacles :
        return lines 
    result =[]
    for line in lines :
        remaining =line 
        for ob in obstacles :
            if altitude_m >ob .height_m +ob .buffer_m :
                continue 
            try :
                geom_m =projector .project_shape (shape (ob .geometry ))

                buffered =geom_m .buffer (ob .buffer_m +15.0 )
                if buffered .is_valid and not buffered .is_empty :
                    remaining =remaining .difference (buffered )
            except Exception :
                continue 
        if remaining .is_empty :
            continue 
        if remaining .geom_type =="MultiLineString":
            for seg in remaining .geoms :
                if seg .length >=MIN_SEGMENT_M :
                    result .append (seg )
        elif remaining .geom_type =="LineString"and remaining .length >=MIN_SEGMENT_M :
            result .append (remaining )
    return result 

def _clip_lines_by_polygons (
lines :List [LineString ],
polys :List [Polygon ],
)->List [LineString ]:
    """Обрезает галсы по полигонам (уже в метрической СК)."""
    if not polys :
        return lines 
    result :List [LineString ]=[]
    for line in lines :
        remaining =line 
        for poly in polys :
            if remaining .is_empty :
                break 
            try :
                remaining =remaining .difference (poly )
            except Exception :
                continue 
        if remaining .is_empty :
            continue 
        if remaining .geom_type =="MultiLineString":
            result .extend (s for s in remaining .geoms if s .length >=MIN_SEGMENT_M )
        elif remaining .geom_type =="LineString"and remaining .length >=MIN_SEGMENT_M :
            result .append (remaining )
    return result 

def _choose_landing_site (
lon :float ,
lat :float ,
sites :List [LandingSite ],
projector :Projector ,
)->Tuple [str ,Point ]:
    x0 ,y0 =projector .project_point (lon ,lat )
    best_name =sites [0 ].name 
    best_point =shape (sites [0 ].geometry )
    best_dist =float ("inf")
    for s in sites :
        p =shape (s .geometry )
        sx ,sy =projector .project_point (p .x ,p .y )
        d =(sx -x0 )**2 +(sy -y0 )**2 
        if d <best_dist :
            best_dist =d 
            best_name =s .name 
            best_point =p 
    return best_name ,best_point 

def _line_to_3d (
line :LineString ,
altitude_m :float ,
elapsed_s :float ,
uav :UavModel ,
config :MissionConfig ,
)->Tuple [List [Point3D ],float ,float ]:
    points =[]
    length =line .length 
    ground_speed =line_ground_speed_mps (uav ,line ,config .wind_speed_mps ,config .wind_direction_deg )
    if ground_speed is None :
        raise ValueError ("БВС не может выдержать направление участка при заданном ветре")
    duration =length /ground_speed 
    coords =list (line .coords )
    n =max (1 ,len (coords )-1 )
    for i ,_ in enumerate (coords ):
        points .append (Point3D (
        lon =0.0 ,lat =0.0 ,alt =altitude_m ,
        time =EPOCH +timedelta (seconds =elapsed_s +duration *(i /n )),
        ))
    return points ,duration ,length 

def _set_wgs (
points :List [Point3D ],
projector :Projector ,
metric_coords :List [Tuple [float ,float ]],
dem :DEM ,
):
    for pt ,(x ,y )in zip (points ,metric_coords ):
        lon ,lat =projector .unproject_point (x ,y )
        pt .lon =lon 
        pt .lat =lat 
        if dem :
            pt .alt +=dem .elevation_m_cached (lon ,lat )

def _estimate_transit_time (
from_m :Tuple [float ,float ],
to_m :Tuple [float ,float ],
uav :UavModel ,
)->float :
    line =LineString ([from_m ,to_m ])
    return line .length /uav .speed_mps if uav .speed_mps >0 else 0.0 

def _forbidden_for_transit (
no_fly_zones :List [NoFlyZone ],
obstacles :List [Obstacle ],
altitude_m :float ,
transit_altitude_m :float ,
projector :Projector ,
mission_start :datetime ,
mission_end :datetime ,
)->List [Polygon ]:
    """Возвращает запретные полигоны в метрической СК, которые нужно избегать на перелётах."""
    forbidden :List [Polygon ]=[]

    for z in no_fly_zones :
        active =True 
        if z .time_start and z .time_end :
            active =not (mission_end <z .time_start or mission_start >z .time_end )
        elif z .time_start :
            active =mission_end >=z .time_start 
        elif z .time_end :
            active =mission_start <=z .time_end 
        if not active :
            continue 
        if z .altitude_min_m is not None and transit_altitude_m <z .altitude_min_m :
            continue 
        if z .altitude_max_m is not None and transit_altitude_m >z .altitude_max_m :
            continue 
        try :
            g =projector .project_shape (shape (z .geometry ))
            if g .is_valid and not g .is_empty :

                forbidden .append (g )
        except Exception :
            continue 

    for ob in obstacles :
        if transit_altitude_m >ob .height_m +ob .buffer_m :
            continue 
        try :
            g =projector .project_shape (shape (ob .geometry ))
            if g .is_valid and not g .is_empty :
                forbidden .append (g .buffer (ob .buffer_m +10.0 ))
        except Exception :
            continue 
    return forbidden 

def _line_hits_forbidden (line :LineString ,forbidden :List [Polygon ])->bool :
    if line .is_empty or line .length ==0 :
        return False 
    for poly in forbidden :
        if not poly .is_valid or poly .is_empty :
            continue 
        inter =line .intersection (poly )
        if not inter .is_empty and inter .length >1e-3 :
            return True 
    return False 

def _shortest_detour (
a :Tuple [float ,float ],
b :Tuple [float ,float ],
forbidden :List [Polygon ],
)->Optional [List [Tuple [float ,float ]]]:
    """Находит кратчайший путь из a в b, избегая forbidden, через углы bbox пересекающих полигонов.
    Быстрый эвристический вариант без рекурсии; подходит для простых препятствий.
    """
    line =LineString ([a ,b ])
    if not _line_hits_forbidden (line ,forbidden ):
        return [a ,b ]

    margin =30.0 
    candidates :List [Tuple [float ,float ]]=[]
    seen =set ()
    for poly in forbidden :
        if not line .intersects (poly ):
            continue 
        minx ,miny ,maxx ,maxy =poly .bounds 
        for corner in [
        (minx -margin ,miny -margin ),(minx -margin ,maxy +margin ),
        (maxx +margin ,miny -margin ),(maxx +margin ,maxy +margin ),
        ]:
            key =(round (corner [0 ],1 ),round (corner [1 ],1 ))
            if key not in seen :
                seen .add (key )
                candidates .append (corner )

        try :
            for vx ,vy in list (poly .exterior .coords )[:-1 ]:
                key =(round (vx ,1 ),round (vy ,1 ))
                if key not in seen :
                    seen .add (key )
                    candidates .append ((vx ,vy ))
        except Exception :
            pass 

    def path_ok (path ):
        return all (
        not _line_hits_forbidden (LineString ([p ,q ]),forbidden )
        for p ,q in zip (path ,path [1 :])
        )

    def path_len (path ):
        return sum (LineString ([p ,q ]).length for p ,q in zip (path ,path [1 :]))

    best_path =None 
    best_len =float ("inf")
    for c in candidates :
        path =[a ,c ,b ]
        if path_ok (path )and path_len (path )<best_len :
            best_len =path_len (path )
            best_path =path 

    if best_path is None :

        for c1 in candidates :
            for c2 in candidates :
                if c1 is c2 :
                    continue 
                path =[a ,c1 ,c2 ,b ]
                if path_ok (path )and path_len (path )<best_len :
                    best_len =path_len (path )
                    best_path =path 

    return best_path 

def _build_flight_segments (
lines :List [LineString ],
site :Point ,
site_name :str ,
altitude_m :float ,
transit_altitude_m :float ,
uav :UavModel ,
config :MissionConfig ,
projector :Projector ,
dem :DEM ,
forbidden_for_transit :List [Polygon ]=None ,
turnaround_buffer_m :float =0.0 ,
return_altitude_m :float =None ,
forbidden_for_return :List [Polygon ]=None ,
)->Tuple [List [FlightSegment ],float ,float ,List [str ]]:
    """Строит сегменты одного вылета: takeoff, transits, surveys, return, landing."""
    segments :List [FlightSegment ]=[]
    elapsed =0.0 
    total_length =0.0 
    total_duration =TAKEOFF_TIME_S +LANDING_TIME_S 
    warnings :List [str ]=[]

    site_elev =dem .elevation_m_cached (site .x ,site .y )if dem else 0.0 
    takeoff_pt =Point3D (lon =site .x ,lat =site .y ,alt =site_elev ,time =EPOCH )
    segments .append (FlightSegment (
    kind =SegmentKind .TAKEOFF ,
    waypoints =[takeoff_pt ],
    duration_s =TAKEOFF_TIME_S ,
    length_m =0.0 ,
    ))
    elapsed +=TAKEOFF_TIME_S 

    sx ,sy =projector .project_point (site .x ,site .y )
    current_m =(sx ,sy )
    forbidden_for_transit =forbidden_for_transit or []
    forbidden_for_return =forbidden_for_return if forbidden_for_return is not None else forbidden_for_transit 

    if return_altitude_m is None :
        return_altitude_m =max (uav .min_altitude_m ,min (altitude_m ,transit_altitude_m )-100.0 )

    def _add_transit_segment (from_m :Tuple [float ,float ],to_m :Tuple [float ,float ],kind :SegmentKind ):
        nonlocal elapsed ,total_length ,total_duration 
        if LineString ([from_m ,to_m ]).length <=MIN_SEGMENT_M :
            return 
        seg_alt =return_altitude_m if kind ==SegmentKind .RETURN else transit_altitude_m 
        forbidden =forbidden_for_return if kind ==SegmentKind .RETURN else forbidden_for_transit 
        path =[from_m ,to_m ]
        if forbidden :
            detour =_shortest_detour (from_m ,to_m ,forbidden )
            if detour is not None :
                path =detour 
            else :
                raise ValueError (
                "Не удалось построить безопасный перелёт в обход запретных зон. "
                "Добавьте площадку ближе к зоне, измените высоту/время или геометрию ограничений."
                )
        transit_line =LineString (path )
        transit_pts ,transit_time ,_ =_line_to_3d (transit_line ,seg_alt ,elapsed ,uav ,config )
        _set_wgs (transit_pts ,projector ,list (transit_line .coords ),dem )
        segments .append (FlightSegment (
        kind =kind ,
        waypoints =transit_pts ,
        duration_s =transit_time ,
        length_m =transit_line .length ,
        ))
        total_length +=transit_line .length 
        total_duration +=transit_time 
        elapsed +=transit_time 

    for li ,line in enumerate (lines ):
        if line .length <MIN_SEGMENT_M :
            continue 
        coords =list (line .coords )
        start_m =coords [0 ]
        end_m =coords [-1 ]

        _add_transit_segment (current_m ,start_m ,SegmentKind .TRANSIT )

        survey_pts ,survey_dur ,survey_len =_line_to_3d (line ,altitude_m ,elapsed ,uav ,config )
        _set_wgs (survey_pts ,projector ,coords ,dem )
        segments .append (FlightSegment (
        kind =SegmentKind .SURVEY ,
        waypoints =survey_pts ,
        duration_s =survey_dur ,
        length_m =survey_len ,
        ))
        total_length +=survey_len 
        total_duration +=survey_dur 
        elapsed +=survey_dur 
        current_m =end_m 

        turn_r =uav .turn_radius_m 
        if turn_r <=0 and not uav .hover ():
            turn_r =turnaround_buffer_m 
        if turn_r >0 and uav .speed_mps >0 :
            next_line =next ((l for l in lines [li +1 :]if l .length >=MIN_SEGMENT_M ),None )
            if next_line is not None :
                r =turn_r 
                ldx =end_m [0 ]-start_m [0 ]
                ldy =end_m [1 ]-start_m [1 ]
                norm =(ldx *ldx +ldy *ldy )**0.5 or 1.0 
                nx ,ny =-ldy /norm ,ldx /norm 
                nxt =next_line .coords [0 ]
                side =1.0 if ((nxt [0 ]-end_m [0 ])*nx +(nxt [1 ]-end_m [1 ])*ny )>=0 else -1.0 

                center =None 
                for s in (side ,-side ):
                    cand =(end_m [0 ]+nx *r *s ,end_m [1 ]+ny *r *s )
                    circle =Point (cand ).buffer (r *0.9 )
                    if not any (
                    p .is_valid and not p .is_empty and circle .intersects (p )
                    for p in forbidden_for_transit 
                    ):
                        center =cand 
                        break 
                if center is None :
                    warnings .append (
                    "INFO: зона разворота опущена — обе стороны галса "
                    "упираются в запретную зону; перелёт идёт с обходом"
                    )
                    continue 
                turn_s =pi *r /uav .speed_mps 
                lon_c ,lat_c =projector .unproject_point (*center )
                turn_pt =Point3D (
                lon =lon_c ,lat =lat_c ,alt =altitude_m ,
                time =EPOCH +timedelta (seconds =elapsed ),
                )
                if dem :
                    turn_pt .alt +=dem .elevation_m_cached (lon_c ,lat_c )
                segments .append (FlightSegment (
                kind =SegmentKind .TURN ,
                waypoints =[turn_pt ],
                duration_s =turn_s ,
                length_m =0.0 ,
                turn_radius_m =r ,
                ))
                total_duration +=turn_s 
                elapsed +=turn_s 

    _add_transit_segment (current_m ,(sx ,sy ),SegmentKind .RETURN )

    landing_pt =Point3D (lon =site .x ,lat =site .y ,alt =site_elev ,time =EPOCH +timedelta (seconds =elapsed ))
    segments .append (FlightSegment (
    kind =SegmentKind .LANDING ,
    waypoints =[landing_pt ],
    duration_s =LANDING_TIME_S ,
    length_m =0.0 ,
    ))

    return segments ,total_duration ,total_length ,warnings 

def _flight_from_lines (
lines :List [LineString ],
uav :UavModel ,
uav_id :str ,
camera :Camera ,
config :MissionConfig ,
landing_sites :List [LandingSite ],
projector :Projector ,
dem :DEM ,
flight_index :int ,
forbidden_for_transit :List [Polygon ]=None ,
forbidden_for_return :List [Polygon ]=None ,
corridor_offset_m :float =0.0 ,
)->Optional [Flight ]:
    if not lines :
        return None 

    altitude_m =camera .gsd_to_altitude (config .gsd_m )

    transit_alt =(config .transit_altitude_m or min (altitude_m +200.0 ,700.0 ))+corridor_offset_m 
    if not uav .is_feasible_altitude (transit_alt ):
        raise ValueError (
            f"Эшелон {transit_alt :.0f} м AGL для {uav_id } вне диапазона "
            f"[{uav .min_altitude_m :.0f}, {uav .max_altitude_m :.0f}] м AGL"
        )

    return_alt =max (uav .min_altitude_m ,min (altitude_m ,transit_alt )-100.0 )

    first_lon ,first_lat =projector .unproject_point (*lines [0 ].coords [0 ])
    site_name ,site_point =_choose_landing_site (first_lon ,first_lat ,landing_sites ,projector )

    segments ,duration ,length ,warnings =_build_flight_segments (
    lines ,site_point ,site_name ,altitude_m ,transit_alt ,uav ,config ,projector ,dem ,
    forbidden_for_transit =forbidden_for_transit ,
    turnaround_buffer_m =config .turnaround_buffer_m or 0.0 ,
    return_altitude_m =return_alt ,
    forbidden_for_return =forbidden_for_return ,
    )

    energy_used =flight_energy_model (uav ,duration )
    is_valid =duration <=available_flight_time (uav ,config .reserve_energy_ratio )
    if not is_valid :
        warnings .append (
        f"Продолжительность {duration /60 :.1f} мин превышает запас "
        f"{available_flight_time (uav ,config .reserve_energy_ratio )/60 :.1f} мин "
        f"(с резервом {config .reserve_energy_ratio *100 :.0f}%)"
        )

    if uav .energy_wh >0 and uav .power_w >0 :
        reserve_ratio =max (0.0 ,1.0 -energy_used /uav .energy_wh )
    elif uav .max_flight_time_s >0 :
        reserve_ratio =max (0.0 ,1.0 -(duration /uav .max_flight_time_s ))
    else :
        reserve_ratio =0.0 
    return Flight (
    uav_name =f"{uav_id }-flight-{flight_index +1 }",
    uav_id =uav_id ,
    uav_model =uav .name ,
    uav_type =uav .uav_type ,
    start_time =EPOCH ,
    segments =segments ,
    landing_site =site_name ,
    energy_used_wh =energy_used ,
    energy_reserve_ratio =reserve_ratio ,
    duration_s =duration ,
    length_m =length ,
    is_valid =is_valid ,
    warnings =warnings ,
    )

def _split_lines_for_uav (
lines :List [LineString ],
uav :UavModel ,
config :MissionConfig ,
landing_sites :List [LandingSite ],
projector :Projector ,
)->List [List [LineString ]]:
    """Разбивает список линий на партии, каждая из которых укладывается в энергозапас БВС.
    Использует жадное накопление с оценкой полного времени вылета.
    """
    if not lines :
        return []

    available =available_flight_time (uav ,config .reserve_energy_ratio )
    chunks :List [List [LineString ]]=[]
    current :List [LineString ]=[]

    turn_r =uav .turn_radius_m or (0.0 if uav .hover ()else (config .turnaround_buffer_m or 0.0 ))
    detour_factor =1.15 

    def _duration (line :LineString )->float :
        speed =line_ground_speed_mps (uav ,line ,config .wind_speed_mps ,config .wind_direction_deg )
        if speed is None :
            return float ("inf")
        return line .length /speed 

    def _estimate_chunk_time (chunk :List [LineString ],site :Point )->float :
        if not chunk :
            return 0.0 
        sx ,sy =projector .project_point (site .x ,site .y )

        t =TAKEOFF_TIME_S +LANDING_TIME_S 
        t +=_duration (LineString ([Point (sx ,sy ),chunk [0 ].coords [0 ]]))*detour_factor 
        for i ,line in enumerate (chunk ):
            t +=_duration (line )
            if i +1 <len (chunk ):
                t +=_duration (LineString ([line .coords [-1 ],chunk [i +1 ].coords [0 ]]))*detour_factor 
                if turn_r >0 :
                    t +=pi *turn_r /uav .speed_mps 
        t +=_duration (LineString ([chunk [-1 ].coords [-1 ],Point (sx ,sy )]))*detour_factor 
        return t 

    first_lon ,first_lat =projector .unproject_point (*lines [0 ].coords [0 ])
    _ ,ref_site =_choose_landing_site (first_lon ,first_lat ,landing_sites ,projector )

    chunk_budget =available *0.95 

    for line in lines :
        candidate =current +[line ]
        est =_estimate_chunk_time (candidate ,ref_site )
        if est <=chunk_budget or not current :
            current =candidate 
        else :
            if current :
                chunks .append (current )
            current =[line ]
    if current :
        chunks .append (current )

    refined :List [List [LineString ]]=[]
    for chunk in chunks :
        est =_estimate_chunk_time (chunk ,ref_site )
        if est <=chunk_budget :
            refined .append (chunk )
            continue 

        for line in chunk :
            max_len =max (MIN_SEGMENT_M ,(chunk_budget -TAKEOFF_TIME_S -LANDING_TIME_S )*uav .speed_mps *0.4 )
            if line .length <=max_len :
                refined .append ([line ])
            else :
                n =max (2 ,int (line .length /max_len )+1 )
                coords =[line .interpolate (i /n ,normalized =True )for i in range (n +1 )]
                for i in range (n ):
                    seg =LineString ([coords [i ],coords [i +1 ]])
                    if seg .length >=MIN_SEGMENT_M :
                        refined .append ([seg ])
    return refined 

def _split_work_zone_for_uavs (
zone :Polygon ,
n_uavs :int ,
angle_deg :float ,
)->List [Polygon ]:
    """Разбивает зону на n_uavs полос перпендикулярно направлению галсов."""
    from src .geometry .coverage import rotate_polygon 
    if n_uavs <=1 :
        return [zone ]
    origin =zone .centroid .coords [0 ]
    rotated =rotate_polygon (zone ,-angle_deg ,origin =origin )
    minx ,miny ,maxx ,maxy =rotated .bounds 
    width =maxx -minx 
    if width <=0 :
        return [zone ]
    step =width /n_uavs 
    pieces =[]
    for i in range (n_uavs ):
        x0 =minx +i *step 
        x1 =minx +(i +1 )*step if i <n_uavs -1 else maxx 
        from shapely .geometry import box 
        band =box (x0 ,miny -1 ,x1 ,maxy +1 )
        piece =rotated .intersection (band )
        if not piece .is_empty and piece .area >1e-3 :
            pieces .append (rotate (piece ,angle_deg ,origin =origin ,use_radians =False ))
    return pieces if pieces else [zone ]

def _build_plan_single (
zone :Polygon ,
no_fly_zones :List [NoFlyZone ],
obstacles :List [Obstacle ],
landing_sites :List [LandingSite ],
uavs :List [UavModel ],
camera :Camera ,
config :MissionConfig ,
dem :DEM ,
start_time :datetime ,
_planning_window_end :Optional [datetime ]=None ,
_replan_count :int =0 ,
)->Plan :
    if start_time .tzinfo is not None :
        start_time =start_time .replace (tzinfo =None )

    zone =_sanitize_zone (zone )
    _validate_inputs (zone ,landing_sites ,uavs )
    feasible_uavs ,infeasible_warnings =_filter_feasible_uavs (uavs ,camera ,config )
    if not feasible_uavs :
        details =" ".join (infeasible_warnings )
        raise ValueError (
        "Ни один БВС не подходит для заданных высоты/ветра. "
        f"{details } "
        "Измените GSD, камеру, модели БВС или погодные параметры."
        )
    uavs =feasible_uavs 
    warnings :List [str ]=[]
    warnings .extend (infeasible_warnings )

    altitude_m =camera .gsd_to_altitude (config .gsd_m )

    mission_end_est =_planning_window_end or start_time +timedelta (hours =12 )

    active_no_fly =_active_no_fly_zone_footprints (
    no_fly_zones ,altitude_m ,start_time ,mission_end_est 
    )
    if active_no_fly and zone .difference (unary_union (active_no_fly )).is_empty :
        raise ValueError (
        "Зона полностью перекрыта активными запретными зонами. "
        "Измените время, высоту или зону."
        )

    work_zones_list =[zone ]

    centroid =unary_union (work_zones_list ).centroid 
    projector =Projector (centroid .x ,centroid .y )
    work_zones_m =[projector .project_shape (p )for p in work_zones_list ]

    zone_union_m =unary_union ([p for p in work_zones_m if not p .is_empty ])
    if zone_union_m .is_empty :
        zone_union_m =work_zones_m [0 ]
    hull_pts =list (zone_union_m .convex_hull .exterior .coords )
    site_xy =[
    projector .project_point (shape (s .geometry ).x ,shape (s .geometry ).y )
    for s in landing_sites 
    ]

    worst_dist_m =min (
    max (((px -sx )**2 +(py -sy )**2 )**0.5 for px ,py in hull_pts )
    for sx ,sy in site_xy 
    )
    ranged =[]
    for u in uavs :
        avail =available_flight_time (u ,config .reserve_energy_ratio )
        need_s =2.0 *worst_dist_m /max (u .speed_mps ,1.0 )*1.2 
        if need_s >avail :
            warnings .append (
            f"БВС {u .name } исключён: не долетает до дальней точки зоны и обратно "
            f"за один заряд ({need_s /60 :.0f} мин при запасе {avail /60 :.0f} мин)"
            )
        else :
            ranged .append (u )
    if not ranged :
        raise ValueError (
        "Ни один БВС не долетает до дальней точки зоны и обратно за один заряд. "
        "Добавьте промежуточную точку посадки ближе к зоне, "
        "выберите БВС с большей дальностью или уменьшите резерв."
        )
    uavs =ranged 
    instances =UavInstance .expand_models (uavs )

    nf_survey_m :List [Polygon ]=[]
    for g in active_no_fly :
        try :
            gm =projector .project_shape (g )
            if gm .is_valid and not gm .is_empty :
                nf_survey_m .append (gm )
        except Exception :
            continue 

    transit_alt =config .transit_altitude_m or min (altitude_m +200.0 ,700.0 )
    forbidden_for_transit =_forbidden_for_transit (
    no_fly_zones ,obstacles ,altitude_m ,transit_alt ,projector ,start_time ,mission_end_est 
    )

    return_alt =max (30.0 ,min (altitude_m ,transit_alt )-100.0 )
    forbidden_for_return =_forbidden_for_transit (
    no_fly_zones ,obstacles ,altitude_m ,return_alt ,projector ,start_time ,mission_end_est 
    )

    angle =preferred_line_angle (unary_union (work_zones_m ),config .wind_direction_deg )

    n_uavs =len (instances )
    sub_areas_m :List [Polygon ]=[]
    for wzm in work_zones_m :
        if wzm .is_empty or wzm .area <MIN_SEGMENT_M **2 :
            continue 
        if config .mode =="min_flight_time":

            sub_areas_m .append (wzm )
        else :

            try :
                sub_areas_m .extend (_split_work_zone_for_uavs (wzm ,n_uavs ,angle ))
            except Exception :
                sub_areas_m .append (wzm )

    uav_order =sorted (
    instances ,
    key =lambda instance :available_flight_time (instance .model ,config .reserve_energy_ratio )*instance .model .speed_mps ,
    reverse =True ,
    )

    sub_areas_m .sort (key =lambda p :p .area ,reverse =True )
    assignments :List [Tuple [int ,Polygon ,UavInstance ]]=[]
    for i ,sub_area in enumerate (sub_areas_m ):
        if sub_area .is_empty or sub_area .area <MIN_SEGMENT_M **2 :
            continue 
        instance =uav_order [0 ]if config .mode =="min_flight_time"else uav_order [i %len (uav_order )]
        assignments .append ((i ,sub_area ,instance ))

    uav_corridor ={}
    assigned_instances ={instance .uav_id :instance for _ ,_ ,instance in assignments }
    for k ,uav_id in enumerate (sorted (assigned_instances )):
        model =assigned_instances [uav_id ].model 
        base_transit =config .transit_altitude_m or min (altitude_m +200.0 ,700.0 )
        available_levels =int ((model .max_altitude_m -base_transit )//config .planning_vertical_m ())+1 
        if available_levels <=0 :
            raise ValueError (
                f"БВС {uav_id } не может использовать базовый транзитный эшелон "
                f"{base_transit :.0f} м AGL при максимуме {model .max_altitude_m :.0f} м AGL"
            )
        uav_corridor [uav_id ]=(k %available_levels )*config .planning_vertical_m ()

    flights :List [Flight ]=[]
    flight_index =0 

    for i ,sub_area ,instance in assignments :
        uav =instance .model 
        uav_id =instance .uav_id 

        swath =camera .footprint_width (altitude_m )
        spacing =swath *(1.0 -config .effective_across_overlap ())

        lines =build_flight_lines (sub_area ,spacing ,angle )
        if not lines :
            continue 

        lines =_apply_obstacle_buffers (lines ,obstacles ,altitude_m ,projector )
        lines =_clip_lines_by_polygons (lines ,nf_survey_m )
        if not lines :
            warnings .append (f"Подзона {i +1 }: не осталось линий после обрезки препятствий")
            continue 

        lines =sort_lines_avoiding (lines ,nf_survey_m )

        chunks =_split_lines_for_uav (lines ,uav ,config ,landing_sites ,projector )
        if not chunks :
            warnings .append (f"Подзона {i +1 }: не удалось разбить линии на вылеты")
            continue 

        def _emit_chunk (chunk :List [LineString ])->None :
            """Строит вылет; если фактическая длительность превышает запас —
            делит чанк пополам и пробует снова (детуры длиннее оценки)."""
            nonlocal flight_index 
            flight =_flight_from_lines (
            chunk ,uav ,uav_id ,camera ,config ,landing_sites ,projector ,dem ,flight_index ,
            forbidden_for_transit =forbidden_for_transit ,
            forbidden_for_return =forbidden_for_return ,
            corridor_offset_m =uav_corridor .get (uav_id ,0.0 ),
            )
            if flight is None :
                return 
            if flight .is_valid :
                flights .append (flight )
                flight_index +=1 
                return 
            if len (chunk )>1 :
                mid =max (1 ,len (chunk )//2 )
                _emit_chunk (chunk [:mid ])
                _emit_chunk (chunk [mid :])
            elif chunk [0 ].length >MIN_SEGMENT_M *2 :

                c0 ,c1 =chunk [0 ].coords [0 ],chunk [0 ].coords [-1 ]
                midp =chunk [0 ].interpolate (0.5 ,normalized =True )
                _emit_chunk ([LineString ([c0 ,midp ])])
                _emit_chunk ([LineString ([midp ,c1 ])])
            else :
                flights .append (flight )
                flight_index +=1 

        for chunk in chunks :
            _emit_chunk (chunk )

    if not flights :
        raise ValueError (
        "Не удалось построить ни одного вылета. "
        "Проверьте зону, запретные зоны, препятствия и параметры БВС."
        )

    flights =schedule_flights (flights ,config .mode ,start_time )
    real_end =max (f .start_time +timedelta (seconds =f .duration_s )for f in flights )
    if real_end >mission_end_est :
        if _replan_count >=MAX_WINDOW_REPLANS :
            raise ValueError (
                "Не удалось стабилизировать временное окно миссии после изменения расписания. "
                "Уменьшите объём работ, число конфликтующих вылетов или задайте другое время старта."
            )
        return _build_plan_single (
            zone ,no_fly_zones ,obstacles ,landing_sites ,uavs ,camera ,config ,dem ,start_time ,
            _planning_window_end =real_end ,_replan_count =_replan_count +1 ,
        )
    active_no_fly_v2 =_active_no_fly_zone_footprints (
    no_fly_zones ,altitude_m ,start_time ,real_end 
    )
    if active_no_fly_v2 and len (active_no_fly_v2 )!=len (active_no_fly ):
        warnings .append (
        "Время миссии изменилось; пересчитайте план, если активны временные запретные зоны."
        )

    total_time_s =max (
    (f .start_time +timedelta (seconds =f .duration_s )-start_time ).total_seconds ()
    for f in flights 
    )
    total_flight_time_s =sum (f .duration_s for f in flights )
    total_length_m =sum (f .length_m for f in flights )
    energy_used_wh =sum (f .energy_used_wh for f in flights )

    invalid =[f for f in flights if not f .is_valid ]
    if invalid :
        warnings .append (
        f"{len (invalid )} вылет(ов) превышают энергетический запас. "
        "Добавьте точки посадки, увеличьте число БВС или выберите модели с большей дальностью."
        )

    coverage_pct =None 
    try :
        swath =camera .footprint_width (altitude_m )
        covered =[]
        for f in flights :
            for seg in f .segments :
                if seg .kind !=SegmentKind .SURVEY or len (seg .waypoints )<2 :
                    continue 
                covered .append (LineString (
                [projector .project_point (w .lon ,w .lat )for w in seg .waypoints ]
                ))
        if covered and zone_union_m .area >0 :
            union =unary_union ([ln .buffer (swath /2.0 )for ln in covered ])
            coverage_pct =round (
            100.0 *union .intersection (zone_union_m ).area /zone_union_m .area ,1 
            )
            if coverage_pct <99.0 :
                warnings .append (
                f"Покрытие зоны ~{coverage_pct }%: часть площади потеряна на обрезке "
                "по запретным зонам и препятствиям"
                )
    except Exception :
        coverage_pct =None 

    analytics =PlanAnalytics (
    total_time_s =total_time_s ,
    total_flight_time_s =total_flight_time_s ,
    num_flights =len (flights ),
    num_uavs =len (set (f .uav_id for f in flights )), 
    total_length_m =total_length_m ,
    energy_used_wh =energy_used_wh ,
    mode =config .mode ,
    coverage_pct =coverage_pct ,
    )
    return Plan (flights =flights ,analytics =analytics ,warnings =warnings )

def _fleet_for_k (uavs :List [UavModel ],k :int ,reserve_ratio :float )->List [UavModel ]:
    ranked =[]
    for model_index ,uav in enumerate (uavs ):
        score =available_flight_time (uav ,reserve_ratio )*uav .speed_mps 
        ranked .extend ((score ,model_index )for _ in range (uav .count ))
    ranked .sort (reverse =True )
    selected :Dict [int ,int ]={}
    for _ ,model_index in ranked [:k ]:
        selected [model_index ]=selected .get (model_index ,0 )+1 
    return [uav .model_copy (update ={"count":selected [i ]})for i ,uav in enumerate (uavs )if i in selected ]

def build_plan (
zone :Polygon ,
no_fly_zones :List [NoFlyZone ],
obstacles :List [Obstacle ],
landing_sites :List [LandingSite ],
uavs :List [UavModel ],
camera :Camera ,
config :MissionConfig ,
dem :DEM ,
start_time :datetime ,
)->Plan :
    if config .mode !="min_time":
        return _build_plan_single (zone ,no_fly_zones ,obstacles ,landing_sites ,uavs ,camera ,config ,dem ,start_time )

    from src .validation .constraints import validate_plan 

    total_instances =sum (uav .count for uav in uavs )
    candidates :List [Tuple [float ,str ,Plan ]]=[]
    failures =[]
    for k in range (1 ,total_instances +1 ):
        candidate_fleet =_fleet_for_k (uavs ,k ,config .reserve_energy_ratio )
        try :
            plan =_build_plan_single (
                zone ,no_fly_zones ,obstacles ,landing_sites ,candidate_fleet ,camera ,config ,dem ,start_time 
            )
            ok ,errors =validate_plan (
                plan ,no_fly_zones ,obstacles ,landing_sites ,candidate_fleet ,config .reserve_energy_ratio ,dem ,config .planning_vertical_m () 
            )
            if ok :
                candidates .append ((plan .analytics .total_time_s ,f"parallel_k={k }",plan ))
            else :
                failures .append (f"k={k }: {errors [0 ]}")
        except ValueError as exc :
            failures .append (f"k={k }: {exc }")

    sequential_config =config .model_copy (update ={"mode":"min_flight_time"})
    try :
        sequential =_build_plan_single (
            zone ,no_fly_zones ,obstacles ,landing_sites ,uavs ,camera ,sequential_config ,dem ,start_time 
        )
        ok ,errors =validate_plan (
            sequential ,no_fly_zones ,obstacles ,landing_sites ,uavs ,config .reserve_energy_ratio ,dem ,config .planning_vertical_m () 
        )
        if ok :
            candidates .append ((sequential .analytics .total_time_s ,"sequential",sequential ))
        else :
            failures .append (f"sequential: {errors [0 ]}")
    except ValueError as exc :
        failures .append (f"sequential: {exc }")

    if not candidates :
        details =" ".join (failures [:3 ])
        raise ValueError (f"Не найден валидный кандидат min_time. {details }")
    _ ,strategy ,best =min (candidates ,key =lambda item :item [0 ])
    best .analytics .mode ="min_time"
    best .warnings .append (
        f"min_time: выбран кандидат {strategy } из {len (candidates )} валидных; "
        f"время проекта {best .analytics .total_time_s /60 :.1f} мин"
    )
    return best 
