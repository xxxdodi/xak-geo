from datetime import datetime ,timedelta 
from typing import Dict ,List ,Optional ,Tuple 
from math import radians ,sin ,cos ,sqrt ,atan2 

from src .models import Flight ,FlightSegment ,SegmentKind ,UavType 
from src .geometry .projections import Projector 

def _shift_flight_times (flight :Flight ,delta :timedelta ):
    """Сдвигает абсолютное время всех точек маршрута на delta."""
    for seg in flight .segments :
        for wp in seg .waypoints :
            if wp .time :
                wp .time =wp .time +delta 
            else :
                wp .time =flight .start_time +timedelta (seconds =seg .duration_s )

def _haversine_m (lon1 :float ,lat1 :float ,lon2 :float ,lat2 :float )->float :
    R =6371000.0 
    phi1 ,phi2 =radians (lat1 ),radians (lat2 )
    dphi =radians (lat2 -lat1 )
    dlambda =radians (lon2 -lon1 )
    a =sin (dphi /2 )**2 +cos (phi1 )*cos (phi2 )*sin (dlambda /2 )**2 
    c =2 *atan2 (sqrt (a ),sqrt (1 -a ))
    return R *c 

def _flight_track (flight :Flight ,projector )->List [Tuple [float ,float ,float ,float ,float ]]:
    """Трек полёта в метрах и секундах Unix-времени: [(x, y, alt, t, r)].
    r — радиус защитной зоны сегмента (для разворотов самолёта)."""
    pts =[]
    for seg in flight .segments :
        if not seg .waypoints :
            continue 
        r =getattr (seg ,"turn_radius_m",0.0 )or 0.0 
        for wp in seg .waypoints :
            x ,y =projector .project_point (wp .lon ,wp .lat )
            t =wp .time .timestamp ()if wp .time else flight .start_time .timestamp ()
            pts .append ((x ,y ,wp .alt ,t ,r ))

        if len (seg .waypoints )==1 and seg .duration_s >0 :
            w =seg .waypoints [0 ]
            x ,y =projector .project_point (w .lon ,w .lat )
            t0 =w .time .timestamp ()if w .time else flight .start_time .timestamp ()
            pts .append ((x ,y ,w .alt ,t0 +seg .duration_s ,r ))
    return pts 

def _conflict_info (
tr_a :List [Tuple [float ,float ,float ,float ,float ]],
tr_b :List [Tuple [float ,float ,float ,float ,float ]],
limit_h :float ,
vert_limit :float ,
)->Optional [Tuple [float ,float ,float ]]:
    """Аналитическая проверка сближения двух 4D-треков.
    Для каждой пары отрезков с пересекающимся временем решаем
    min |C + V t|^2 в замкнутой форме. Радиус защитной зоны (разворот)
    добавляется к горизонтальному лимиту.
    Возвращает (h, v, t) худшего нарушения или None."""
    worst =None 
    worst_margin =0.0 
    for i in range (len (tr_a )-1 ):
        a0 ,a1 =tr_a [i ],tr_a [i +1 ]
        dt_a =a1 [3 ]-a0 [3 ]
        if dt_a <=0 :
            continue 
        va =[(a1 [k ]-a0 [k ])/dt_a for k in range (3 )]
        for j in range (len (tr_b )-1 ):
            b0 ,b1 =tr_b [j ],tr_b [j +1 ]
            t0 =max (a0 [3 ],b0 [3 ])
            t1 =min (a1 [3 ],b1 [3 ])
            if t1 <=t0 :
                continue 
            dt_b =b1 [3 ]-b0 [3 ]
            if dt_b <=0 :
                continue 
            vb =[(b1 [k ]-b0 [k ])/dt_b for k in range (3 )]
            cx =(a0 [0 ]-va [0 ]*a0 [3 ])-(b0 [0 ]-vb [0 ]*b0 [3 ])
            cy =(a0 [1 ]-va [1 ]*a0 [3 ])-(b0 [1 ]-vb [1 ]*b0 [3 ])
            vx ,vy =va [0 ]-vb [0 ],va [1 ]-vb [1 ]
            vv =vx *vx +vy *vy 
            t_star =-(cx *vx +cy *vy )/vv if vv >1e-12 else t0 
            t_star =min (max (t_star ,t0 ),t1 )
            dx =cx +vx *t_star 
            dy =cy +vy *t_star 
            h =(dx *dx +dy *dy )**0.5 
            za =a0 [2 ]+va [2 ]*(t_star -a0 [3 ])
            zb =b0 [2 ]+vb [2 ]*(t_star -b0 [3 ])
            v =abs (za -zb )
            limit =limit_h +a0 [4 ]+b0 [4 ]
            margin =h -limit 
            if margin <0 and v <vert_limit and (worst is None or margin <worst_margin ):
                worst_margin =margin 
                worst =(h ,v ,t_star )
    return worst 

def _uav_buffer (uav_type :UavType )->float :
    return 300.0 if uav_type ==UavType .PLANE else 50.0 

def _conflict_between (flight_a :Flight ,flight_b :Flight )->bool :
    """Проверяет опасное сближение аналитически — по минимуму расстояния
    между 4D-треками, а не по дискретным выборкам."""
    lons ,lats =[],[]
    for f in (flight_a ,flight_b ):
        for seg in f .segments :
            for wp in seg .waypoints :
                lons .append (wp .lon )
                lats .append (wp .lat )
    if not lons :
        return False 
    projector =Projector (sum (lons )/len (lons ),sum (lats )/len (lats ))
    tr_a =_flight_track (flight_a ,projector )
    tr_b =_flight_track (flight_b ,projector )
    if len (tr_a )<2 or len (tr_b )<2 :
        return False 
    limit_h =max (_uav_buffer (flight_a .uav_type ),_uav_buffer (flight_b .uav_type ))
    return _conflict_info (tr_a ,tr_b ,limit_h ,100.0 )is not None 

def schedule_flights (
flights :List [Flight ],
mode :str ,
start_time :datetime ,
interval_between_flights_s :float =60.0 ,
uav_turnaround_s :float =300.0 ,
conflict_search_step_s :float =30.0 ,
)->List [Flight ]:
    """Назначает время старта каждому вылету с гарантией безопасного разведения.
    min_time — пытается запускать параллельно, но сдвигает при конфликтах.
    min_flight_time — последовательный запуск.
    """
    if not flights :
        return flights 

    if start_time .tzinfo is not None :
        start_time =start_time .replace (tzinfo =None )
    for f in flights :
        if f .start_time .tzinfo is not None :
            f .start_time =f .start_time .replace (tzinfo =None )
        for seg in f .segments :
            for wp in seg .waypoints :
                if wp .time and wp .time .tzinfo is not None :
                    wp .time =wp .time .replace (tzinfo =None )

    ordered =sorted (enumerate (flights ),key =lambda x :x [1 ].duration_s ,reverse =True )

    scheduled :List [Tuple [int ,Flight ]]=[]
    end_times :dict ={}

    uav_free_at :Dict [str ,datetime ]={}

    for idx ,flight in ordered :
        earliest_for_uav =uav_free_at .get (flight .uav_id ,start_time )

        if mode =="min_flight_time":
            candidates =[max (end_times .values (),default =start_time )]
        else :
            last_end =max (
                (other .start_time +timedelta (seconds =other .duration_s )for _ ,other in scheduled ),
                default =start_time ,
            )
            horizon_s =max (0.0 ,(last_end -start_time ).total_seconds ()+interval_between_flights_s )
            steps =int (horizon_s //conflict_search_step_s )+1 
            candidates =[
                start_time +timedelta (seconds =step *conflict_search_step_s )
                for step in range (steps +1 )
            ]
        candidates =sorted ({max (c ,earliest_for_uav )for c in candidates })

        placed =False 
        for candidate in candidates :
            old_start =flight .start_time 
            flight .start_time =candidate 
            _shift_flight_times (flight ,flight .start_time -old_start )

            conflict =False 
            for _ ,other in scheduled :
                if _conflict_between (flight ,other ):
                    conflict =True 
                    break 
            if not conflict :
                placed =True 
                break 

        if not placed :

            last =max (
            (other .start_time +timedelta (seconds =other .duration_s )for _ ,other in scheduled ),
            default =start_time ,
            )
            old_start =flight .start_time 
            flight .start_time =last +timedelta (seconds =interval_between_flights_s )
            _shift_flight_times (flight ,flight .start_time -old_start )

        end_times [idx ]=flight .start_time +timedelta (seconds =flight .duration_s )

        uav_free_at [flight .uav_id ]=(
        flight .start_time 
        +timedelta (seconds =flight .duration_s +uav_turnaround_s )
        )
        scheduled .append ((idx ,flight ))

    scheduled .sort (key =lambda x :x [0 ])
    return [f for _ ,f in scheduled ]
