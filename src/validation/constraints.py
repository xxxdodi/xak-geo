from datetime import datetime ,timedelta 
from typing import List ,Tuple 

from shapely .geometry import LineString ,Point ,Polygon ,shape 

from src .models import (
Flight ,
FlightSegment ,
SegmentKind ,
Plan ,
NoFlyZone ,
Obstacle ,
LandingSite ,
UavModel ,
)

SAMPLE_STEP_M =25.0 
ALTITUDE_TOLERANCE_M =5.0 
INTER_UAV_VERT_TOLERANCE_M =100.0 

def _segment_to_4d_samples (segment :FlightSegment ,flight_start :datetime ,step_m :float =SAMPLE_STEP_M )->List [Tuple [float ,float ,float ,datetime ]]:
    """Дискретизирует сегмент отрезками ~step_m, возвращая (lon, lat, alt, datetime)."""
    samples =[]
    if not segment .waypoints :
        return samples 

    base =flight_start 
    if segment .waypoints [0 ].time :
        base =segment .waypoints [0 ].time .replace (tzinfo =None )

    if len (segment .waypoints )==1 :
        wp =segment .waypoints [0 ]
        t =wp .time .replace (tzinfo =None )if wp .time else base 
        return [(wp .lon ,wp .lat ,wp .alt ,t )]

    total_len =max (segment .length_m ,SAMPLE_STEP_M )
    for i in range (len (segment .waypoints )-1 ):
        wp0 =segment .waypoints [i ]
        wp1 =segment .waypoints [i +1 ]
        t0 =wp0 .time .replace (tzinfo =None )if wp0 .time else base 
        t1 =wp1 .time .replace (tzinfo =None )if wp1 .time else base 
        seg_len =_haversine_m (wp0 .lon ,wp0 .lat ,wp1 .lon ,wp1 .lat )
        if seg_len <1e-6 :
            samples .append ((wp0 .lon ,wp0 .lat ,wp0 .alt ,t0 ))
            continue 
        n =max (1 ,int (seg_len /step_m ))
        for k in range (n +1 ):
            ratio =k /n 
            lon =wp0 .lon +ratio *(wp1 .lon -wp0 .lon )
            lat =wp0 .lat +ratio *(wp1 .lat -wp0 .lat )
            alt =wp0 .alt +ratio *(wp1 .alt -wp0 .alt )
            t =t0 +(t1 -t0 )*ratio if t0 and t1 else t0 
            samples .append ((lon ,lat ,alt ,t ))
    return samples 

def _all_samples (flight :Flight ,step_m :float =SAMPLE_STEP_M )->List [Tuple [float ,float ,float ,datetime ]]:
    result =[]
    for seg in flight .segments :
        result .extend (_segment_to_4d_samples (seg ,flight .start_time ,step_m ))
    return result 

def _haversine_m (lon1 :float ,lat1 :float ,lon2 :float ,lat2 :float )->float :
    from math import radians ,sin ,cos ,sqrt ,atan2 
    R =6371000.0 
    phi1 ,phi2 =radians (lat1 ),radians (lat2 )
    dphi =radians (lat2 -lat1 )
    dlambda =radians (lon2 -lon1 )
    a =sin (dphi /2 )**2 +cos (phi1 )*cos (phi2 )*sin (dlambda /2 )**2 
    c =2 *atan2 (sqrt (a ),sqrt (1 -a ))
    return R *c 

def _positions_at_time (samples :List [Tuple [float ,float ,float ,datetime ]],t :datetime ,window_s :float )->List [Tuple [str ,float ,float ,float ]]:
    out =[]
    for lon ,lat ,alt ,pt in samples :
        if pt and abs ((pt -t ).total_seconds ())<=window_s :
            out .append ((lon ,lat ,alt ))
    return out 

def _uav_buffer_by_type (uav_type :str ,default :float )->float :
    if uav_type =="plane":
        return 300.0 
    return 50.0 

def check_inter_uav_separation (plan :Plan ,uavs :List [UavModel ]=None )->List [str ]:
    """Проверка опасных сближений — аналитический минимум расстояния между
    4D-треками (не теряет проходы между дискретными выборками).
    Буфер включает радиус разворота борта."""
    from src .planner .scheduler import _flight_track ,_conflict_info 
    from src .geometry .projections import Projector 

    violations =[]
    flights =plan .flights 
    if len (flights )<2 :
        return violations 

    for i in range (len (flights )):
        for j in range (i +1 ,len (flights )):
            f1 ,f2 =flights [i ],flights [j ]
            lons ,lats =[],[]
            for f in (f1 ,f2 ):
                for seg in f .segments :
                    for wp in seg .waypoints :
                        lons .append (wp .lon )
                        lats .append (wp .lat )
            if not lons :
                continue 
            projector =Projector (sum (lons )/len (lons ),sum (lats )/len (lats ))
            tr1 =_flight_track (f1 ,projector )
            tr2 =_flight_track (f2 ,projector )
            if len (tr1 )<2 or len (tr2 )<2 :
                continue 
            limit_h =max (
            _uav_buffer_by_type (f1 .uav_type .value ,50.0 ),
            _uav_buffer_by_type (f2 .uav_type .value ,50.0 ),
            )
            info =_conflict_info (tr1 ,tr2 ,limit_h ,INTER_UAV_VERT_TOLERANCE_M )
            if info :
                hor_m ,vert_m ,t_s =info 
                t =datetime .fromtimestamp (t_s ).isoformat ()
                violations .append (
                f"Сближение {f1 .uav_name } и {f2 .uav_name } в {t }: "
                f"H={hor_m :.0f}м (лимит {limit_h :.0f}м + зоны разворота), dH={vert_m :.0f}м"
                )
    return violations 

def _in_time_window (t :datetime ,t0 :datetime ,t1 :datetime )->bool :
    if t0 is None and t1 is None :
        return True 
    t =t .replace (tzinfo =None )if t else None 
    if t0 and t and t <t0 .replace (tzinfo =None ):
        return False 
    if t1 and t and t >t1 .replace (tzinfo =None ):
        return False 
    return True 

def _point_in_3d_zone (lon :float ,lat :float ,alt :float ,zone :NoFlyZone )->bool :
    try :
        poly =shape (zone .geometry )
        if not poly .contains (Point (lon ,lat )):
            return False 
        if zone .altitude_min_m is not None and alt <zone .altitude_min_m -ALTITUDE_TOLERANCE_M :
            return False 
        if zone .altitude_max_m is not None and alt >zone .altitude_max_m +ALTITUDE_TOLERANCE_M :
            return False 
        return True 
    except Exception :
        return False 

def check_inter_uav_planning_margin (plan :Plan ,planning_vertical_m :float )->List [str ]:
    from src .planner .scheduler import _flight_track ,_conflict_info ,_uav_buffer 
    from src .geometry .projections import Projector 

    warnings =[]
    for i in range (len (plan .flights )):
        for j in range (i +1 ,len (plan .flights )):
            f1 ,f2 =plan .flights [i ],plan .flights [j ]
            points =[wp for flight in (f1 ,f2 )for seg in flight .segments for wp in seg .waypoints ]
            if not points :
                continue 
            projector =Projector (
                sum (p .lon for p in points )/len (points ),sum (p .lat for p in points )/len (points )
            )
            tr1 ,tr2 =_flight_track (f1 ,projector ),_flight_track (f2 ,projector )
            if len (tr1 )<2 or len (tr2 )<2 :
                continue 
            limit_h =max (_uav_buffer (f1 .uav_type ),_uav_buffer (f2 .uav_type ))
            planning =_conflict_info (tr1 ,tr2 ,limit_h ,planning_vertical_m )
            regulatory =_conflict_info (tr1 ,tr2 ,limit_h ,INTER_UAV_VERT_TOLERANCE_M )
            if planning and not regulatory :
                warnings .append (
                    f"Планировочный вертикальный запас между {f1 .uav_id } и {f2 .uav_id } "
                    f"меньше {planning_vertical_m :.0f} м, нормативный минимум соблюдён"
                )
    return warnings 

def check_no_fly_zones (plan :Plan ,zones :List [NoFlyZone ])->List [str ]:
    violations =[]
    if not zones :
        return violations 
    for f in plan .flights :
        for seg in f .segments :
            for lon ,lat ,alt ,t in _segment_to_4d_samples (seg ,f .start_time ):
                for z in zones :
                    if not _in_time_window (t ,z .time_start ,z .time_end ):
                        continue 
                    if _point_in_3d_zone (lon ,lat ,alt ,z ):
                        violations .append (
                        f"{f .uav_name } заходит в запретную зону {z .name } "
                        f"в точке ({lon :.6f},{lat :.6f},{alt :.0f}м) в {t .isoformat ()}"
                        )
    return violations 

def check_obstacles (plan :Plan ,obstacles :List [Obstacle ])->List [str ]:
    violations =[]
    if not obstacles :
        return violations 
    for f in plan .flights :
        for seg in f .segments :
            for lon ,lat ,alt ,t in _segment_to_4d_samples (seg ,f .start_time ):
                for ob in obstacles :
                    try :
                        poly =shape (ob .geometry ).buffer (0 )
                        if poly .contains (Point (lon ,lat )):
                            if alt <=ob .height_m +ob .buffer_m +ALTITUDE_TOLERANCE_M :
                                violations .append (
                                f"{f .uav_name } близко к препятствию {ob .name }: "
                                f"{alt :.0f}м <= {ob .height_m +ob .buffer_m :.0f}м "
                                f"в ({lon :.6f},{lat :.6f})"
                                )
                    except Exception :
                        continue 
    return violations 

def check_altitude_limits (plan :Plan ,uavs :List [UavModel ],dem =None )->List [str ]:
    violations =[]
    uav_by_name ={u .name :u for u in uavs }
    for flight in plan .flights :
        uav =uav_by_name .get (flight .uav_model )
        if uav is None :
            continue 
        for segment in flight .segments :
            if segment .kind in (SegmentKind .TAKEOFF ,SegmentKind .LANDING ):
                continue 
            for lon ,lat ,alt ,_ in _segment_to_4d_samples (segment ,flight .start_time ,step_m =50.0 ):
                terrain =dem .elevation_m_cached (lon ,lat )if dem else 0.0 
                agl =alt -terrain 
                if agl <uav .min_altitude_m -ALTITUDE_TOLERANCE_M or agl >uav .max_altitude_m +ALTITUDE_TOLERANCE_M :
                    violations .append (
                        f"{flight .uav_name }: высота {agl :.0f} м AGL вне диапазона "
                        f"[{uav .min_altitude_m :.0f}, {uav .max_altitude_m :.0f}] м"
                    )
                    break 
            if violations and violations [-1 ].startswith (flight .uav_name ):
                break 
    return violations 

def check_energy_reserve (plan :Plan ,reserve_ratio :float =0.2 )->List [str ]:
    violations =[]
    for f in plan .flights :
        if f .energy_reserve_ratio <reserve_ratio :
            violations .append (
            f"{f .uav_name }: остаток энергии {f .energy_reserve_ratio *100 :.1f}% "
            f"меньше запаса {reserve_ratio *100 :.0f}%"
            )
    return violations 

def check_landing_reachability (
plan :Plan ,
sites :List [LandingSite ],
uavs :List [UavModel ],
reserve_ratio :float =0.2 ,
no_fly_zones :List [NoFlyZone ]=None ,
obstacles :List [Obstacle ]=None ,
)->List [str ]:
    """Проверяет, что из любой точки маршрута можно долететь до хотя бы одной площадки
    с остатком энергии >= reserve_ratio.
    """
    from src .planner .energy import available_flight_time 
    from src .geometry .projections import Projector 

    violations =[]
    if not sites :
        return ["Не заданы точки посадки"]
    if not uavs :
        return ["Не заданы модели БВС для проверки посадки"]

    uav_by_name ={u .name :u for u in uavs }

    for f in plan .flights :
        uav =uav_by_name .get (f .uav_model )
        if uav is None :

            continue 

        max_time_s =available_flight_time (uav ,reserve_ratio )

        lons ,lats =[],[]
        for seg in f .segments :
            for wp in seg .waypoints :
                lons .append (wp .lon )
                lats .append (wp .lat )
        if not lons :
            continue 
        projector =Projector (sum (lons )/len (lons ),sum (lats )/len (lats ))
        site_points_m =[
        (s .name ,projector .project_point (shape (s .geometry ).x ,shape (s .geometry ).y ))
        for s in sites 
        ]

        from src .planner .mission_builder import _shortest_detour 
        forbidden_m :List [Polygon ]=[]
        flight_end =f .start_time +timedelta (seconds =f .duration_s )
        route_altitudes =[
            wp .alt for seg in f .segments 
            if seg .kind not in (SegmentKind .TAKEOFF ,SegmentKind .LANDING )
            for wp in seg .waypoints 
        ]
        min_route_alt =min (route_altitudes ,default =0.0 )
        max_route_alt =max (route_altitudes ,default =0.0 )
        for z in (no_fly_zones or []):
            if z .time_start and flight_end <z .time_start .replace (tzinfo =None ):
                continue 
            if z .time_end and f .start_time >z .time_end .replace (tzinfo =None ):
                continue 
            if z .altitude_min_m is not None and max_route_alt <z .altitude_min_m :
                continue 
            if z .altitude_max_m is not None and min_route_alt >z .altitude_max_m :
                continue 
            try :
                g =projector .project_shape (shape (z .geometry ))
                if g .is_valid and not g .is_empty :
                    forbidden_m .append (g )
            except Exception :
                continue 
        for ob in (obstacles or []):
            if min_route_alt >ob .height_m +ob .buffer_m +ALTITUDE_TOLERANCE_M :
                continue 
            try :
                g =projector .project_shape (shape (ob .geometry ))
                if g .is_valid and not g .is_empty :
                    forbidden_m .append (g .buffer (ob .buffer_m +10.0 ))
            except Exception :
                continue 
        from shapely .ops import unary_union as _unary_union 
        from shapely .prepared import prep as _prep 
        forbidden_union =_prep (_unary_union (forbidden_m ))if forbidden_m else None 

        elapsed =0.0 
        for seg in f .segments :
            seg_samples =_segment_to_4d_samples (seg ,f .start_time )
            step_s =seg .duration_s /max (len (seg_samples )-1 ,1 )

            stride =max (1 ,len (seg_samples )//3 )
            indices =sorted ({0 ,len (seg_samples )//2 ,len (seg_samples )-1 })if seg_samples else []
            for idx in indices :
                lon ,lat ,alt ,t =seg_samples [idx ]
                remaining_time =max_time_s -elapsed -idx *step_s 
                if remaining_time <=0 :
                    continue 
                x ,y =projector .project_point (lon ,lat )
                reachable =False 
                for name ,(sx ,sy )in site_points_m :
                    dist_m =((x -sx )**2 +(y -sy )**2 )**0.5 

                    if forbidden_m and forbidden_union is not None :
                        direct =LineString ([(x ,y ),(sx ,sy )])
                        if forbidden_union .intersects (direct ):
                            detour =_shortest_detour ((x ,y ),(sx ,sy ),forbidden_m )
                            if detour is None :
                                continue 
                            dist_m =LineString (detour ).length 

                    est_time_s =dist_m /max (uav .speed_mps ,1.0 )*1.2 
                    if est_time_s <=remaining_time :
                        reachable =True 
                        break 
                if not reachable :
                    violations .append (
                    f"{f .uav_name }: из точки ({lon :.6f},{lat :.6f},{alt :.0f}м) "
                    f"не достижима ни одна площадка с запасом {reserve_ratio *100 :.0f}%"
                    )
                    break 
            if violations and violations [-1 ].startswith (f .uav_name ):
                break 
            elapsed +=seg .duration_s 
    return violations 

def validate_plan (
plan :Plan ,
no_fly_zones :List [NoFlyZone ],
obstacles :List [Obstacle ],
landing_sites :List [LandingSite ],
uavs :List [UavModel ],
reserve_ratio :float =0.2 ,
dem =None ,
planning_vertical_m :float =INTER_UAV_VERT_TOLERANCE_M ,
)->Tuple [bool ,List [str ]]:
    errors =[]
    errors .extend (check_inter_uav_separation (plan ,uavs ))
    for warning in check_inter_uav_planning_margin (plan ,planning_vertical_m ):
        if warning not in plan .warnings :
            plan .warnings .append (warning )
    errors .extend (check_no_fly_zones (plan ,no_fly_zones ))
    errors .extend (check_obstacles (plan ,obstacles ))
    errors .extend (check_landing_reachability (
    plan ,landing_sites ,uavs ,reserve_ratio ,
    no_fly_zones =no_fly_zones ,obstacles =obstacles ,
    ))
    errors .extend (check_energy_reserve (plan ,reserve_ratio ))
    errors .extend (check_altitude_limits (plan ,uavs ,dem ))
    for f in plan .flights :
        for w in f .warnings :
            if w .startswith ("INFO:"):
                continue 
            errors .append (f"{f .uav_name }: {w }")
    return len (errors )==0 ,errors 
